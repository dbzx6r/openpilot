"""Read local full rlogs from one route. Pass segments in chronological order.

python -m openpilot.tools.wrx_delivery.analyze [--details] PATH [PATH ...]

Host camera/command/SPI times are BOOTTIME nanoseconds. H7 stamps wrap at
2**32 microseconds. decisionUs is a host offset copied by Panda. Only an
explicit MONOTONIC carState identity links a vote to control and MADS.
Monitoring counts are independent. TX echoes do not prove EPS acceptance.
"""
import argparse
import bz2
import json
from bisect import bisect_left
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path
from statistics import median

import capnp
import zstandard

from openpilot.cereal import log

# Keep in board/wrx_command.h bit order.
FLAGS = ("factory_request", "decision_fresh", "confirm_fresh", "sensors_current", "available", "timely", "dispatch",
         "submitted", "factory_queued", "short", "withdrawn", "reset", "invalid", "sensor_veto", "rx_gap")
MASK = (1 << 32) - 1
STATE_KEYS = ("cruiseAvailable", "cruiseEnabled", "brakePressed", "steeringPressed", "steeringAngleDeg", "steeringTorque", "gearShifter")


def read_rlogs(paths):
  for path in paths:
    if "qlog" in path.name.lower() or str(path).startswith(("//", "\\\\")) or not path.is_file():
      raise ValueError(f"Expected a local full rlog file: {path}")
    data = path.read_bytes()
    if data.startswith(b"\x28\xb5\x2f\xfd"):
      parts = []
      while data:
        frame = zstandard.ZstdDecompressor().decompressobj()
        parts.append(frame.decompress(data))
        if not frame.eof:
          raise ValueError(f"Incomplete zstd frame: {path}")
        data = frame.unused_data
      data = b"".join(parts)
      del parts
    elif data.startswith(b"BZh"):
      data = bz2.decompress(data)
    if not data:
      raise ValueError(f"Empty rlog: {path}")
    yield from log.Event.read_multiple_bytes(data)


def frame_ok(data):
  return len(data) == 8 and data[0] == (0x25 + sum(data[1:])) & 255


def phase(cmd):
  if cmd.skipMonoTime:
    return "skip"
  if not frame_ok(cmd.data):
    return "invalid"
  if not cmd.data[1] & 16:
    return "withdraw"
  return "commit" if cmd.commitMonoTime else "confirm" if cmd.confirmMonoTime else "stage"


@dataclass
class Index:
  cameras: dict = field(default_factory=dict)
  next_camera: dict = field(default_factory=dict)
  serials: dict = field(default_factory=dict)
  host: dict = field(default_factory=lambda: defaultdict(dict))
  traces: dict = field(default_factory=dict)
  echoes: list = field(default_factory=list)
  counts: Counter = field(default_factory=Counter)
  context: Counter = field(default_factory=Counter)
  issues: Counter = field(default_factory=Counter)
  previous: int | None = None
  car: dict = field(default_factory=dict)
  controls: dict = field(default_factory=dict)
  mads: dict = field(default_factory=dict)
  sources: dict = field(default_factory=dict)
  owners: dict = field(default_factory=dict)
  boot: str = ""

  def control_context(self, origin):
    stamp = self.sources.get(origin)
    if not stamp:
      return {"status": "conflict" if stamp == 0 else "unavailable"}
    cs, cc, sp = self.car.get(stamp), self.controls.get(stamp), self.mads.get(stamp)
    # An empty tuple marks a duplicate, None a missing or invalid sample.
    if self.owners[stamp] != origin or () in (cs, cc, sp) or (cc and sp and not stamp <= sp[0] <= cc[0]):
      return {"status": "conflict", "stateNs": stamp}
    if not (cs and cc and sp):
      return {"status": "unavailable", "stateNs": stamp}
    state = dict(zip(STATE_KEYS, cs, strict=True))
    mode = "other"
    if state["cruiseAvailable"] and cc[1]:
      if state["cruiseEnabled"] and cc[2]:
        mode = "acc"
      elif not state["cruiseEnabled"] and not cc[2] and sp[1] and sp[2]:
        mode = "standby"
    return {"status": "paired", "mode": mode, "stateNs": stamp, "carState": state,
            "carControl": {"latActive": cc[1], "enabled": cc[2]}, "mads": {"enabled": sp[1], "active": sp[2]}}

  @staticmethod
  def sample(table, source, valid, values):
    # Retain primitives only. A capnp reader would pin the entire rlog segment.
    if source:
      table[source] = () if source in table else values if valid else None

  def put(self, origin, name, event, value):
    self.counts[name] += 1
    if not origin:
      self.issues["no_origin_" + name] += 1
      return
    entries = self.host[origin]
    if name in entries:
      entries["duplicate"] = True
      self.issues["duplicate_" + name] += 1
    if not event.valid:
      self.issues["invalid_" + name] += 1
      entries["invalid_event"] = True
    entries[name] = (event.logMonoTime, value)

  def add(self, event):
    kind, stamp = event.which(), event.logMonoTime
    if kind == "can":
      self.counts["can_batches"] += 1
      frames = []
      for msg in event.can:
        if msg.address == 0x124:
          if msg.src == 2:
            frames.append(msg.dat)
          elif msg.src == 128 and event.valid:
            self.echoes.append((stamp, msg.dat))
      serial = event.wrxCameraSerial
      if frames or serial:
        self.counts["camera_frames"] += len(frames)
        valid = event.valid and len(frames) == 1 and frame_ok(frames[0]) and stamp not in self.cameras
        if not valid:
          self.issues["invalid_or_ambiguous_camera_batch"] += 1
        self.cameras[stamp] = (serial, frames[0] if valid else None)
        if serial:
          self.counts["tagged"] += 1
          if serial in self.serials:
            self.issues["duplicate_serial"] += 1
            stamp = 0
          self.serials[serial] = stamp
      if event._has("wrxDelivery"):
        t = event.wrxDelivery
        self.counts["traces"] += 1
        if not t.sequence or (self.previous is not None and t.sequence != self.previous % MASK + 1):
          self.issues["trace_sequence_discontinuities"] += 1
        self.previous = t.sequence
        if not event.valid or not t.sourceSerial or not t.sequence or t.sourceSerial in self.traces:
          self.issues["invalid_or_duplicate_trace"] += 1
          self.traces[t.sourceSerial] = None
        else:
          self.traces[t.sourceSerial] = dict(t.to_dict(), carrierNs=event.logMonoTime)
      for name, origin in (("selected", event.wrxSelectedCameraMonoTime), ("skipped", event.wrxSkippedCameraMonoTime)):
        if origin:
          self.put(origin, name, event, None)
    elif kind == "wrxStageReceipt":
      r = event.wrxStageReceipt
      self.put(r.cameraMonoTime, "confirm_ack" if r.confirmMonoTime else "stage_ack", event, r.to_dict())
    elif kind == "sendcan" and event._has("wrxCommand"):
      cmd = event.wrxCommand
      self.put(cmd.cameraMonoTime, "invalid" if event.sendcan else phase(cmd), event, cmd.to_dict())
      source, origin = event.wrxControlStateMonoTime, cmd.cameraMonoTime
      if source and origin and event.valid and not event.sendcan:
        if self.sources.setdefault(origin, source) != source:
          self.sources[origin] = 0
        if self.owners.setdefault(source, origin) != origin:
          self.owners[source] = 0
    elif kind == "pandaStates" and event.valid and event.pandaStates:
      ps = event.pandaStates[0]
      self.context["command_" + str(ps.wrxCommandState)] += 1
      self.context["lateral_grant_without_base"] += ps.controlsAllowedLateral and not ps.controlsAllowed
    elif kind in ("carState", "carControl", "driverMonitoringState", "selfdriveStateSP"):
      c = self.context
      if kind == "carState":
        cs = event.carState
        self.sample(self.car, stamp, event.valid and cs._has("cruiseState"),
                    (cs.cruiseState.available, cs.cruiseState.enabled, cs.brakePressed, cs.steeringPressed,
                     cs.steeringAngleDeg, cs.steeringTorque, str(cs.gearShifter)))
      elif kind == "carControl":
        cc = event.carControl
        self.sample(self.controls, event.wrxControlStateMonoTime, event.valid, (stamp, cc.latActive, cc.enabled))
      elif kind == "selfdriveStateSP":
        sp = event.selfdriveStateSP
        self.sample(self.mads, sp.wrxCarStateMonoTime, event.valid and sp._has("mads"), (stamp, sp.mads.enabled, sp.mads.active))
      if not event.valid:
        c[kind + "_invalid"] += 1
        return
      c[kind] += 1
      if kind == "carState":
        c["steering_pressed"] += event.carState.steeringPressed
        c["brake_pressed"] += event.carState.brakePressed
      elif kind == "driverMonitoringState":
        dm = event.driverMonitoringState
        c["dm_veto"] += dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel
      elif kind == "carControl":
        cc = event.carControl
        c["dm_escalation"] += cc.driverMonitoringEscalation
        c["lateral_without_base"] += cc.latActive and not cc.enabled
      else:
        c["mads_active"] += event.selfdriveStateSP.mads.active
    elif kind == "initData" and event.initData.bootlogId:
      if self.boot and self.boot != event.initData.bootlogId:
        raise ValueError("Mixed boots cannot share carState identities")
      self.boot = event.initData.bootlogId
    elif kind == "sentinel" and event.sentinel.type == "startOfRoute":
      self.counts["route_starts"] += 1
      if self.counts["route_starts"] > 1 or self.host or self.car or self.cameras:
        raise ValueError("Analyze one route at a time")


def unsubmitted(t, gap, flags):
  # Multiple observations can apply to one slot. Missing evidence isn't a causal diagnosis.
  if "submitted" in flags:
    return []
  seen = flags & {"factory_request", "short", "withdrawn", "reset", "invalid", "sensor_veto", "rx_gap"}
  if "decision_fresh" not in flags:
    seen.add("decision_expired")
  if t["confirmUs"] and "confirm_fresh" not in flags:
    seen.add("confirmation_expired")
  if gap > 20_000 and "sensors_current" not in flags:
    seen.add("late_without_current_pair_and_grants")
  for key in ("confirmUs", "commitUs", "commitDoneUs"):
    if not t[key]:
      seen.add("no_" + key[:-2])
      break
  for flag in ("available", "timely", "dispatch", "submitted"):
    if flag not in flags:
      seen.add("no_" + flag)
      break
  return sorted(seen)


def describe(index, origin, target, t):
  h = index.host[origin]
  serial, source = index.cameras.get(origin, (0, None))
  successor, camera = index.cameras.get(target, (0, None))
  flags = {name for bit, name in enumerate(FLAGS) if t["flags"] >> bit & 1}
  gap = (t["cameraStampUs"] - t["sourceStampUs"]) & MASK
  errors, missing = [], []
  times = {"h7_camera": gap}
  if not source or not serial:
    missing.append("tagged_source")
  if not camera:
    missing.append("successor")
  if t["flags"] >> len(FLAGS) or any(key in h for key in ("invalid_event", "duplicate", "invalid")):
    errors.append("ambiguous_input")
  if not 10_000 <= t["decisionUs"] <= t["stageUs"] < 20_000 or t["stageUs"] > gap:
    errors.append("stage_timing")
  if ((t["confirmUs"] and not max(19_000, t["stageUs"]) <= t["confirmUs"] < 20_000) or
      (t["commitUs"] and not 0 < t["confirmUs"] <= t["commitUs"] < 20_000) or
      (t["commitDoneUs"] and not 0 < t["commitUs"] <= t["commitDoneUs"]) or bool(t["submitUs"]) != ("submitted" in flags)):
    errors.append("board_timing")
  if (("decision_fresh" in flags) != (0 <= gap - t["decisionUs"] <= 10_000) or
      ("confirm_fresh" in flags) != bool(t["confirmUs"] and 0 <= gap - t["confirmUs"] <= 1000)):
    errors.append("freshness_flags")
  if source and (source[1] & 16 or (source[1] + 1) & 15 != t["counter"]):
    errors.append("source_counter_or_request")
  if camera and source:
    times["host_camera"] = (target - origin) / 1000
    if ((successor and successor != serial + 1) or camera[1] & 15 != t["counter"] or
        bool(camera[1] & 16) != ("factory_request" in flags)):
      errors.append("successor_identity")
  for name in ("selected", "skipped"):
    if name in h and h[name][0] != target:
      errors.append(name + "_target")
  if ("selected" in h and "submitted" not in flags) or ("skipped" in h and "short" not in flags):
    errors.append("host_board_outcome")
  if "submitted" in flags:
    if "selected" not in h:
      missing.append("selection_notice")
    if not successor:
      missing.append("tagged_successor")
    if (not {"dispatch", "timely", "available", "decision_fresh", "confirm_fresh"} <= flags or
        flags & {"factory_queued", "factory_request", "short", "withdrawn", "invalid"} or
        (gap > 20_000 and "sensors_current" not in flags) or not 0 < t["commitDoneUs"] <= gap <= t["submitUs"]):
      errors.append("submission")
  if "short" in flags and "skipped" not in h:
    missing.append("skip_notice")
  if "withdrawn" in flags and "withdraw" not in h:
    missing.append("withdraw")
  if "skip" in h and ("short" not in flags or h["skip"][1]["skipMonoTime"] != target):
    errors.append("skip_identity")

  for name, key in (("stage", "stageUs"), ("confirm", "confirmUs"), ("commit", "commitUs")):
    ack = name + "_ack"
    if t[key]:
      times["h7_" + name] = t[key]
      if name not in h:
        missing.append(name)
      if name != "commit" and ack not in h:
        missing.append(ack)
    if name in h:
      published, cmd = h[name]
      times["host_" + name] = (published - origin) / 1000
      vote = cmd["commitMonoTime"] or cmd["confirmMonoTime"] or cmd["decisionMonoTime"]
      if (not origin < cmd["decisionMonoTime"] <= vote <= published or
          (cmd["decisionMonoTime"] - origin) // 1000 != t["decisionUs"] or cmd["data"][1] & 15 != t["counter"] or
          ("stage" in h and cmd["data"] != h["stage"][1]["data"])):
        errors.append(name + "_identity")
      if ack in h:
        received, r = h[ack]
        times[name + "_spi"] = (r["spiEndNs"] - r["spiStartNs"]) / 1000
        if (any(cmd[key] != r[key] for key in ("decisionMonoTime", "confirmMonoTime")) or r["ageUs"] != t[key] or
            not published <= r["spiStartNs"] < r["spiEndNs"] <= received or times[name + "_spi"] >= 1000):
          errors.append(ack + "_identity")
  for name, preceding in (("confirm", "stage_ack"), ("commit", "confirm_ack")):
    if name in h and preceding in h and h[name][1]["receiptEndNs"] != h[preceding][1]["spiEndNs"]:
      errors.append(name + "_receipt")
  if "confirm" in h and "commit" in h and h["confirm"][1]["confirmMonoTime"] != h["commit"][1]["confirmMonoTime"]:
    errors.append("commit_confirmation")
  if "stage" in h:
    proposed = h["stage"][1]["data"]
    raw = int.from_bytes(proposed[5:], "little")
    t_angle = ((raw & 0x10000) - (raw & 0xffff)) / 100
  else:
    t_angle = None
  for key in ("confirmUs", "decisionUs", "commitDoneUs"):
    if t[key]:
      times[key[:-2] + "_to_camera"] = gap - t[key]
  if t["submitUs"]:
    times["camera_to_submit"] = t["submitUs"] - gap

  echoes = []
  if camera and "stage" in h and "successor_identity" not in errors:
    # Limit matching to one camera interval. Never use a later counter wrap.
    end = min(target + 30_000_000, index.next_camera.get(target, target + 30_000_000))
    for _, data in index.echoes[bisect_left(index.echoes, (target,)):bisect_left(index.echoes, (end,))]:
      if data == camera == h["stage"][1]["data"]:
        echoes.append("indistinguishable")
      elif data == h["stage"][1]["data"]:
        echoes.append("proposal")
      elif data == camera:
        echoes.append("factory")
    if len(echoes) > 1 or ("proposal" in echoes and "submitted" not in flags) or ("factory" in echoes and "submitted" in flags):
      errors.append("tx_echo")
  return {"originNs": origin, "targetNs": target, "delivery": t, "flags": sorted(flags), "host": list(h), "timingUs": times,
          "unsubmitted": unsubmitted(t, gap, flags), "proposedAngleDeg": t_angle, "controlContext": index.control_context(origin),
          "txEchoes": echoes, "missing": missing, "conflicts": errors}


@dataclass
class Continuity:
  """Only join complete slots that share a camera on both clocks and the same control mode."""
  summary: dict = field(default_factory=lambda: defaultdict(Counter))
  expected: tuple = ()
  outcome: str = ""
  length: int = 0
  elapsed: int = 0

  def add(self, row, mode, outcome):
    t = row["delivery"]
    s = self.summary[mode]
    adjacent = self.expected == (mode, row["originNs"], t["sourceSerial"], t["sourceStampUs"], t["sequence"])
    if adjacent:
      s["adjacent_pairs"] += 1
      if self.outcome != outcome:
        s[f"{self.outcome}_to_{outcome}"] += 1
    if not adjacent or self.outcome != outcome:
      self.length = self.elapsed = 0
      s[f"{outcome}_runs"] += 1
    self.length += 1
    self.elapsed += row["timingUs"]["h7_camera"]
    key = f"longest_{outcome}"
    if (self.length, self.elapsed) > (s[key], s[key + "_window_us"]):
      s[key], s[key + "_window_us"] = self.length, self.elapsed
    self.outcome = outcome
    self.expected = mode, row["targetNs"], t["sourceSerial"] + 1, t["cameraStampUs"], t["sequence"] % MASK + 1


def analyze(events, details=False):
  idx = Index()
  for event in events:
    idx.add(event)
  idx.echoes.sort()
  idx.next_camera = dict(pairwise(sorted(idx.cameras)))
  gaps, conflicts, evidence, observations = Counter(), Counter(), Counter(), Counter()
  coverage, modes = Counter(), defaultdict(Counter)
  continuity = Continuity()
  timing = defaultdict(list)
  rows = []
  for serial, trace in idx.traces.items():
    if not trace:
      continue
    origin = idx.serials.get(serial, 0)
    row = describe(idx, origin, idx.next_camera.get(origin, 0), trace)
    if details:
      rows.append(row)
    gaps.update(row["missing"])
    conflicts.update(row["conflicts"])
    if not row["conflicts"]:
      observations.update(row["unsubmitted"])
    if row["missing"] or row["conflicts"]:
      continue
    context = row["controlContext"]
    coverage[context["status"]] += 1
    if context["status"] == "paired":
      outcome = "submitted" if "submitted" in row["flags"] else "factory_queued" if "factory_queued" in row["flags"] else "neither"
      modes[context["mode"]][outcome] += 1
      continuity.add(row, context["mode"], outcome)
    evidence.update(row["flags"])
    evidence.update("echo_" + name for name in row["txEchoes"])
    evidence["paired"] += 1
    for name, value in row["timingUs"].items():
      timing[name].append(value)
  for origin, values in idx.host.items():
    serial = idx.cameras.get(origin, (0, None))[0]
    if origin and (not idx.traces.get(serial) or idx.serials.get(serial) != origin):
      gaps["host_without_matching_trace"] += 1
      if details:
        rows.append({"originNs": origin, "host": list(values), "missing": ["matching_trace"], "controlContext": idx.control_context(origin)})
  issues = idx.issues
  if not idx.counts["stage"]:
    issues["no_host_stages"] += 1
  if not idx.counts["traces"]:
    issues["no_board_delivery_data"] += 1
  for service in ("driverMonitoringState", "carState", "carControl", "selfdriveStateSP"):
    if not idx.context[service]:
      idx.context["no_valid_" + service] += 1
  status = "unavailable" if not evidence["paired"] else "partial" if issues or conflicts or gaps else "paired"
  result = {"timingEvidence": status, "observations": idx.counts, "issues": issues, "missing": gaps, "conflicts": conflicts,
            "pairedFlags": evidence, "unsubmittedObservations": observations, "contextSamplesOnly": idx.context,
            "pairedContext": coverage, "pairedByMode": modes, "continuityByMode": continuity.summary,
            "timingUs": {k: {"n": len(v), "min": min(v), "median": median(v), "max": max(v)} for k, v in timing.items()},
            "limits": ["Timing uses paired rows. Unsubmitted observations can overlap and include incomplete rows.",
                       "Runs cover adjacent paired slots only. Window length spans first source to last successor on Panda's clock.",
                       "Mode requires an exact carState identity. DM counts are independent. Submission and TX echoes do not establish EPS acceptance."]}
  if details:
    result["rows"] = rows
  return result


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlogs", type=Path, nargs="+")
  parser.add_argument("--details", action="store_true", help="include each observed source and raw Panda record")
  args = parser.parse_args()
  try:
    print(json.dumps(analyze(read_rlogs(args.rlogs), args.details), indent=2))
  except (OSError, EOFError, ValueError, capnp.KjException, zstandard.ZstdError) as err:
    parser.error(str(err))
