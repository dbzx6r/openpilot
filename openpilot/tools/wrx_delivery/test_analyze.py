import bz2
import tempfile
import unittest
from pathlib import Path

import zstandard

from openpilot.cereal import log
from openpilot.tools.wrx_delivery.analyze import MASK, Continuity, analyze, read_rlogs

BASE = 3_000_000_000
SERIAL = 2**40


def frame(counter, active=False):
  data = bytes((counter + 16 * active, 0, 0, 0, 3 * active, 0, 48 * active))
  return bytes(((0x25 + sum(data)) & 255,)) + data


def camera(stamp, serial, counter, active=False):
  e = log.Event.new_message(logMonoTime=stamp, wrxCameraSerial=serial)
  e.init("can", 1)[0] = {"address": 0x124, "src": 2, "dat": frame(counter, active)}
  return e


def fixture(stamp=BASE, serial=SERIAL, sequence=1, *, factory=False, short=False):
  def message(dt):
    return log.Event.new_message(logMonoTime=stamp + dt * 1000)

  def vote(dt, confirm=0, commit=0, end=0):
    e = message(dt)
    e.init("sendcan", 0)
    e.wrxCommand = {"cameraMonoTime": stamp, "decisionMonoTime": stamp + 11_000_000, "data": frame(0, True),
                    "confirmMonoTime": confirm, "commitMonoTime": commit, "receiptEndNs": end}
    return e

  def ack(dt, confirm=0):
    e = message(dt + 100)
    e.init("wrxStageReceipt")
    e.wrxStageReceipt = {"cameraMonoTime": stamp, "decisionMonoTime": stamp + 11_000_000, "confirmMonoTime": confirm,
                         "spiStartNs": stamp + dt * 1000, "spiEndNs": stamp + (dt + 90) * 1000, "ageUs": dt + 120}
    return e

  events = [camera(stamp, serial, 15), vote(11_010), ack(11_020)]
  gap = 18_500 if short else 20_200
  target = camera(stamp + (gap - 100) * 1000, 0 if factory else serial + 1, 0, factory)
  # A later CAN packet carries the diagnostic and a TX echo, not the source camera.
  carrier = message(22_000)
  carrier.init("can", 1)[0] = {"address": 0x124, "src": 128, "dat": frame(0, not short)}
  d = carrier.init("wrxDelivery")
  d.sequence, d.sourceSerial = sequence, serial
  d.sourceStampUs, d.cameraStampUs = MASK - 999, gap - 1000
  d.decisionUs, d.stageUs = 11_000, 11_140
  if short:
    d.flags = 0x312  # short, queued, available, decision current
    target.wrxSkippedCameraMonoTime = stamp
    skip = message(18_600)
    skip.init("sendcan", 0)
    skip.wrxCommand = {"cameraMonoTime": stamp, "decisionMonoTime": stamp + 11_000_000, "skipMonoTime": target.logMonoTime}
    events += [target, skip]
  else:
    confirm = stamp + 19_100_000
    events += [vote(19_110, confirm, end=stamp + 11_110_000), ack(19_120, confirm),
               vote(19_300, confirm, stamp + 19_300_000, stamp + 19_210_000), target]
    d.confirmUs, d.commitUs, d.commitDoneUs = 19_240, 19_450, 19_500
    d.angleUs, d.torqueUs = 14_000, 15_000
    if factory:
      d.flags = 0x11f
    else:
      d.flags, d.submitUs = 0xfe, gap + 8
      target.wrxSelectedCameraMonoTime = stamp
  return [*events, carrier]


def context():
  for service in ("carState", "driverMonitoringState", "carControl", "selfdriveStateSP"):
    e = log.Event.new_message(logMonoTime=52_300_000)
    value = e.init(service)
    if service == "driverMonitoringState":
      value.alwaysOnLockout = True
    if service == "carState":
      value.steeringPressed = True
    yield e


def tag(events, stamp, acc=False):
  # Deliberately unrelated MONOTONIC and BOOTTIME values, with context logged
  # after the board record. The stage has no fresh paired control identity.
  for e in events:
    if e.which() == "sendcan" and e.wrxCommand.decisionMonoTime != e.wrxCommand.cameraMonoTime + 11_000_000:
      e.wrxControlStateMonoTime = stamp
    elif e.which() == "sendcan" and (e.wrxCommand.confirmMonoTime or e.wrxCommand.skipMonoTime):
      e.wrxControlStateMonoTime = stamp
  state = log.Event.new_message(logMonoTime=stamp)
  cs = state.init("carState")
  cs.canValid, cs.cruiseState.available, cs.cruiseState.enabled = True, True, acc
  cs.brakePressed, cs.gearShifter, cs.steeringTorque, cs.steeringAngleDeg = not acc, "drive", -3, 12.5
  sp = log.Event.new_message(logMonoTime=stamp + 1)
  ss = sp.init("selfdriveStateSP")
  ss.wrxCarStateMonoTime, ss.mads.enabled, ss.mads.active = stamp, not acc, not acc
  control = log.Event.new_message(logMonoTime=stamp + 2, wrxControlStateMonoTime=stamp)
  cc = control.init("carControl")
  cc.latActive, cc.enabled = True, acc
  return [*events, state, sp, control]


class TestDelivery(unittest.TestCase):
  def test_continuity(self):
    runs = Continuity()

    def add(n, seq, mode="standby", outcome="submitted", offset=0):
      start = (MASK - 100 + 20_000 * n) & MASK
      runs.add({"originNs": n, "targetNs": n + 1, "timingUs": {"h7_camera": 20_000},
                "delivery": {"sourceSerial": SERIAL + n, "sequence": seq,
                             "sourceStampUs": start + offset, "cameraStampUs": (start + 20_000) & MASK}}, mode, outcome)

    add(0, MASK)
    add(1, 1)
    add(2, 2, outcome="factory_queued")
    add(3, 3, outcome="factory_queued")
    add(4, 4)
    add(5, 6)
    add(6, 7, offset=1)
    add(7, 8, mode="acc")
    add(9, 9, mode="acc")
    self.assertEqual(runs.summary["standby"], {"adjacent_pairs": 4, "submitted_runs": 4, "factory_queued_runs": 1,
                                              "submitted_to_factory_queued": 1, "factory_queued_to_submitted": 1,
                                              "longest_submitted": 2, "longest_submitted_window_us": 40_000,
                                              "longest_factory_queued": 2, "longest_factory_queued_window_us": 40_000})
    self.assertEqual(runs.summary["acc"]["submitted_runs"], 2)

  def test_exact_control_context(self):
    events = tag(fixture(), 100)
    events += tag(fixture(BASE + 320_000_000, SERIAL + 16, 2, short=True), 500, acc=True)
    out = analyze(log.Event.read_multiple_bytes(b"".join(e.to_bytes() for e in events)), True)
    self.assertEqual(out["pairedByMode"], {"standby": {"submitted": 1}, "acc": {"factory_queued": 1}})
    self.assertEqual(out["continuityByMode"]["standby"]["longest_submitted_window_us"], 20_200)
    ctx = out["rows"][0]["controlContext"]
    self.assertEqual(ctx["carControl"], {"latActive": True, "enabled": False})
    self.assertEqual(ctx["mads"], {"enabled": True, "active": True})
    self.assertEqual(ctx["carState"], {"cruiseAvailable": True, "cruiseEnabled": False, "brakePressed": True, "steeringPressed": False,
                                      "steeringAngleDeg": 12.5, "steeringTorque": -3, "gearShifter": "drive"})

  def test_context_gaps_do_not_change_timing(self):
    for case in ("no_tag", "missing", "invalid", "off_by_one", "duplicate", "mixed_tags", "reuse"):
      with self.subTest(case=case):
        events = tag(fixture(), 100)
        if case == "no_tag":
          events[3].wrxControlStateMonoTime = events[5].wrxControlStateMonoTime = 0
        elif case == "missing":
          events.pop()
        elif case == "invalid":
          events[-2].valid = False
        elif case == "off_by_one":
          events[-3].logMonoTime += 1
        elif case == "duplicate":
          events.append(events[-1])
        elif case == "mixed_tags":
          events[5].wrxControlStateMonoTime += 1
        else:
          events += tag(fixture(BASE + 320_000_000, SERIAL + 16, 2), 100)[:-3]
        out = analyze(events)
        self.assertEqual(out["timingEvidence"], "paired", out)
        self.assertFalse(out["pairedByMode"])
        status = "conflict" if case in ("duplicate", "mixed_tags", "reuse") else "unavailable"
        self.assertEqual(out["pairedContext"], {status: 2 if case == "reuse" else 1})

  def test_reject_mixed_boots(self):
    events = [log.Event.new_message() for _ in range(2)]
    for i, event in enumerate(events):
      event.init("initData").bootlogId = str(i)
    with self.assertRaisesRegex(ValueError, "Mixed boots"):
      analyze(events)

  def test_delayed_trace_wrap_and_split_segments(self):
    events = fixture()
    encoded = [e.to_bytes() for e in events]
    with tempfile.TemporaryDirectory() as tmpdir:
      paths = [Path(tmpdir) / str(i) for i in range(3)]
      paths[0].write_bytes(b"".join(encoded[:3]))
      paths[1].write_bytes(bz2.compress(b"".join(encoded[3:-1])))
      paths[2].write_bytes(zstandard.compress(encoded[-1]))
      out = analyze([*read_rlogs(paths), *context()], True)
    self.assertEqual(out["timingEvidence"], "paired", out)
    self.assertEqual(out["timingUs"]["h7_camera"]["median"], 20_200)
    self.assertEqual(out["timingUs"]["host_camera"]["median"], 20_100)
    self.assertEqual(out["timingUs"]["camera_to_submit"]["median"], 8)
    self.assertEqual(out["pairedFlags"]["echo_proposal"], 1)
    self.assertEqual(out["contextSamplesOnly"]["dm_veto"], 1)
    self.assertEqual(out["contextSamplesOnly"]["steering_pressed"], 1)
    self.assertEqual(out["rows"][0]["delivery"]["sourceSerial"], SERIAL)
    self.assertEqual(out["rows"][0]["proposedAngleDeg"], -0.03)

  def test_short_and_untagged_factory(self):
    events = fixture(sequence=MASK, factory=True) + fixture(BASE + 320_000_000, SERIAL + 16, short=True)
    out = analyze(events)
    self.assertFalse(out["conflicts"], out)
    self.assertEqual(out["pairedFlags"]["short"], 1)
    self.assertEqual(out["pairedFlags"]["factory_request"], 1)
    self.assertEqual(out["pairedFlags"]["echo_factory"], 1)
    self.assertEqual(out["pairedFlags"]["echo_indistinguishable"], 1)
    self.assertEqual(out["pairedFlags"]["submitted"], 0)
    self.assertNotIn("trace_sequence_discontinuities", out["issues"])

  def test_missing_evidence(self):
    for lost in range(8):
      with self.subTest(lost=lost):
        events = fixture()
        del events[lost]
        out = analyze(events)
        self.assertEqual(out["timingEvidence"], "unavailable", out)
        self.assertFalse(out["timingUs"])
    self.assertIn("no_board_delivery_data", analyze(context())["issues"])

  def test_expiry_and_missing_diagnostic(self):
    events = fixture()
    d = events[-1].wrxDelivery
    d.flags, d.submitUs, d.cameraStampUs = 0x112, 0, 19_500
    d.angleUs = 0
    events[-1].can[0].dat = frame(0)
    events[6].wrxSelectedCameraMonoTime = 0
    events += fixture(BASE + 320_000_000, SERIAL + 16, sequence=3)
    out = analyze([*events, *context()])
    self.assertEqual(out["timingEvidence"], "partial")
    self.assertEqual(out["issues"]["trace_sequence_discontinuities"], 1)
    self.assertEqual(out["unsubmittedObservations"]["confirmation_expired"], 1)
    self.assertEqual(out["unsubmittedObservations"]["late_without_current_pair_and_grants"], 1)
    self.assertEqual(out["pairedFlags"]["submitted"], 1)

  def test_withdrawn_before_confirmation(self):
    events = fixture(short=True)
    d = events[-1].wrxDelivery
    d.flags = 0x502
    events[3].wrxSkippedCameraMonoTime = 0
    cmd = events[4].wrxCommand
    cmd.data, cmd.skipMonoTime = frame(0), 0
    events[4].logMonoTime = cmd.decisionMonoTime = BASE + 17_000_000
    out = analyze(events)
    self.assertEqual(out["observations"]["withdraw"], 1)
    self.assertEqual(out["pairedFlags"]["withdrawn"], 1)
    self.assertEqual(out["unsubmittedObservations"]["no_confirm"], 1)
    self.assertNotIn("camera_to_submit", out["timingUs"])

  def test_mismatch(self):
    for bad in ("counter", "receipt", "ack", "serial", "duplicate", "selected", "both", "echo", "late", "invalid"):
      with self.subTest(bad=bad):
        events = fixture()
        d = events[-1].wrxDelivery
        if bad == "counter":
          d.counter = 1
        elif bad == "receipt":
          events[3].wrxCommand.receiptEndNs += 1
        elif bad == "ack":
          events[4].wrxStageReceipt.ageUs -= 1
        elif bad == "serial":
          events[6].wrxCameraSerial += 16
        elif bad == "duplicate":
          events.append(events[-1])
        elif bad == "selected":
          events[6].wrxSelectedCameraMonoTime = 0
        elif bad == "both":
          d.flags |= 256
        elif bad == "echo":
          events[-1].can[0].dat = frame(0)
        elif bad == "late":
          d.commitDoneUs = 21_000
        else:
          events[1].valid = False
        out = analyze(events)
        self.assertEqual(out["timingEvidence"], "unavailable", out)
        self.assertFalse(out["pairedFlags"])

  def test_no_vehicle_or_qlog_sources(self):
    for path in (Path("https://invalid/rlog.zst"), Path("12--qlog.zst"), Path(__file__).parent):
      with self.assertRaises(ValueError):
        list(read_rlogs([path]))

  def test_truncated_zstd(self):
    with tempfile.TemporaryDirectory() as tmpdir:
      path = Path(tmpdir) / "rlog.zst"
      frame_bytes = zstandard.compress(fixture()[0].to_bytes())
      path.write_bytes(frame_bytes * 2)
      self.assertEqual(len(list(read_rlogs([path]))), 2)
      path.write_bytes(frame_bytes + frame_bytes[:-1])
      with self.assertRaisesRegex(ValueError, "Incomplete zstd"):
        list(read_rlogs([path]))
