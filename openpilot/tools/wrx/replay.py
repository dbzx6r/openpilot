"""Offline check of a complete 2024 WRX 6MT stock route, starting at segment zero."""
import argparse
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import zstandard

from openpilot.cereal import log
from opendbc.can import CANParser
from opendbc.car import Bus, CanData, structs
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.values import CAR, DBC, CanBus
from opendbc.car.subaru.wrx_cruise import CruiseOutcome, WrxCruiseSwitch


def events(paths):
  # Local rlogs only. Order within each segment matters because the recorded
  # carControl for a tick is the last one received before carOutput.
  wanted = {"initData", "carParams", "can", "carControl", "carOutput", "carState", "sendcan"}
  for path in paths:
    with path.open("rb") as raw, zstandard.ZstdDecompressor().stream_reader(raw) as reader:
      messages = log.Event.read_multiple_bytes(reader.read())
      yield from sorted((e for e in messages if e.which() in wanted), key=lambda e: e.logMonoTime)


def replay(messages):
  stats = Counter()
  switch = WrxCruiseSwitch()
  dashboard = {"ES_DashStatus": "es_dashstatus_msg", "ES_LKAS_State": "es_lkas_state_msg",
               "ES_Infotainment": "es_infotainment_msg", "ES_Distance": "es_distance_msg"}
  parser = CANParser(DBC[CAR.SUBARU_WRX_2024][Bus.pt], [(name, 0) for name in dashboard], CanBus.camera)
  cs = SimpleNamespace(**{attr: parser.vl[name] for name, attr in dashboard.items()})
  pending = []
  boot = controller = control = selected = state = None
  last_tick = 0
  for msg in messages:
    kind, now = msg.which(), msg.logMonoTime
    if kind == "initData" and msg.initData.bootlogId:
      if boot is not None and boot != msg.initData.bootlogId:
        raise ValueError("Route crosses a reboot")
      boot = msg.initData.bootlogId
    elif kind == "carParams" and controller is None:
      cp = msg.carParams
      if (cp.carFingerprint != CAR.SUBARU_WRX_2024 or cp.transmissionType != structs.CarParams.TransmissionType.manual or
          cp.passive or cp.dashcamOnly or cp.openpilotLongitudinalControl):
        raise ValueError("Expected 2024 WRX 6MT with stock ACC")
      controller = CarController(DBC[cp.carFingerprint], cp)
    elif kind == "can":
      # The switch is observational. Never substitute it for the recorded
      # cruise state or feed it back into the baseline steering controller.
      frames = [CanData(f.address, f.dat, f.src) for f in msg.can if f.src in (CanBus.alt, CanBus.camera)]
      was_available = switch.main_available
      switch.update(now, frames, msg.valid)
      if switch.main_available != was_available:
        stats["main_rises" if switch.main_available else "main_falls"] += 1
      if switch.outcome != CruiseOutcome.NONE:
        stats[switch.outcome.name] += 1
      if msg.valid:
        for f in msg.can:
          if f.src == 192 and f.address == 0x124 and len(f.dat) == 8 and f.dat[1] & 0x10:
            stats["recorded_active_rejections"] += 1
        pending.extend((now, [f]) for f in frames if f.src == CanBus.camera and f.address in parser.addresses)
    elif kind == "carControl":
      control = msg
    elif kind == "carOutput":
      selected, state = control, None
      parser.update(pending)
      pending.clear()
    elif kind == "carState":
      state = msg
    elif kind == "sendcan":
      recorded = [CanData(f.address, f.dat, f.src) for f in msg.sendcan]
      if not last_tick and not any(f.address == 0x124 and f.src == CanBus.main for f in recorded):
        continue
      if (controller is None or selected is None or state is None or now <= last_tick or
          not (msg.valid and selected.valid and state.valid)):
        raise ValueError(f"Missing or invalid control cycle at {now}")
      cs.out = state.carState
      _, generated = controller.update(selected.carControl, cs, now)
      if generated != recorded:
        raise ValueError(f"Sender mismatch on tick {stats['ticks']} at {now}")
      steering = [data for addr, data, bus in generated if addr == 0x124 and bus == CanBus.main]
      if len(steering) != int(stats["ticks"] % 2 == 0):
        raise ValueError(f"Unexpected steering cadence at {now}")
      stats["ticks"] += 1
      stats["steering_frames"] += len(steering)
      stats["requests"] += int(bool(steering and steering[0][1] & 0x10))
      last_tick = now
      selected = state = None
  if not stats["requests"]:
    raise ValueError("No active steering to compare")
  return stats


if __name__ == "__main__":
  cli = argparse.ArgumentParser(description=__doc__)
  cli.add_argument("segments", nargs="+", type=Path, help="All local --N--rlog.zst files from one route")
  paths = sorted(cli.parse_args().segments, key=lambda p: int(p.name.split("--")[-2]))
  if len({p.name.rsplit("--", 2)[0] for p in paths}) != 1 or any(not p.name.endswith(f"--{n}--rlog.zst") for n, p in enumerate(paths)):
    cli.error("Provide one route with contiguous segments starting at 0")
  print(dict(replay(events(paths))))
