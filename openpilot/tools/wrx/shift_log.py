"""Offline comparison of the WRX ACC shift timer and recorded 0x124 requests.

Uses the BSM-equipped 2024 manual's raw CAN so older routes without wrxStandbyDrive
are comparable. This measures timing and motion only. It cannot grant control.
"""
import argparse
import json
from bisect import bisect_left
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CAR, DBC, CanBus
from opendbc.car.subaru.wrx_cruise import WRX_INPUT_TIMEOUT_NS, wrx_samples
from openpilot.tools.wrx.steering_log import events, source

Gear = structs.CarState.GearShifter
DB = DBC[CAR.SUBARU_WRX_2024][Bus.pt]


def observations(messages, requests):
  pt = CANParser(DB, [(n, 0) for n in ("Throttle", "BodyInfo", "BSD_RCTA")], CanBus.main)
  alt = CANParser(DB, [(n, 0) for n in ("Cruise_Status", "Wheel_Speeds", "WRX_Direction", "Brake_Status")], CanBus.alt)
  parsers = {p.bus: p for p in (pt, alt)}
  last = 0
  for event in messages:
    now = event.logMonoTime
    if event.which() == "sendcan":
      for f in event.sendcan:
        if f.src == 0 and f.address == 0x124:
          valid = event.valid and len(f.dat) == 8 and f.dat[0] == subaru_checksum(f.address, None, bytearray(f.dat))
          requests.append((now, source(f) if valid else "invalid"))
    elif event.which() == "can":
      if now <= last:
        raise ValueError("Supply consecutive rlogs from a single route in time order")
      valid = event.valid and now - last <= WRX_INPUT_TIMEOUT_NS
      last = now
      frames = [(f.address, f.dat, f.src) for f in event.can if f.src in parsers and f.address in parsers[f.src].addresses]
      for p in parsers.values():
        batch = [(a, d, b) for a, d, b in frames if b == p.bus and len(d) == 8]
        p.update((now, batch))
        count = sum(len(p.vl_all[a]["COUNTER"]) for a in p.addresses)
        valid &= count == sum(b == p.bus for _, _, b in frames)
        for addr in p.addresses:
          stamp = p.ts_nanos[addr]["COUNTER"]
          valid &= stamp > 0 and now - stamp <= WRX_INPUT_TIMEOUT_NS and not p.message_states[addr].counter_fail
      cruise, wheels = alt.vl["Cruise_Status"], alt.vl["Wheel_Speeds"]
      gear = int(cruise["WRX_Gear_Indicator"])
      speed = sum(wheels[w] for w in ("FL", "FR", "RL", "RR")) * CV.KPH_TO_MS / 4
      forward = all(d == 1 for i in range(1, 5) for d in wrx_samples(alt, "WRX_Direction", f"State_{i}"))
      reverse = any(any(wrx_samples(pt, n, "WRX_Reverse")) for n in ("BodyInfo", "BSD_RCTA"))
      if not valid or reverse or 7 in wrx_samples(alt, "Cruise_Status", "WRX_Gear_Indicator"):
        yield None
        continue
      yield SimpleNamespace(now=now, gear=gear, speed=speed, forward=forward, brake=any(wrx_samples(alt, "Brake_Status", "Brake")),
                            carNotReady=bool(cruise["Clutch_Depressed"]), gearShifter=Gear.neutral if pt.vl["Throttle"]["Neutral"] else Gear.unknown)


def windows(samples):
  prev = window = None
  for cs in samples:
    if cs is None:
      prev = window = None
      continue
    if (window is None and prev and prev.gear and prev.forward and prev.speed and not prev.carNotReady and
        prev.gearShifter != Gear.neutral and cs.carNotReady):
      window = [prev]
    if window:
      window.append(cs)
      if not cs.speed or (cs.gear and not cs.carNotReady and cs.gearShifter != Gear.neutral):
        yield window
        window = None
    prev = cs


def compare(window, requests):
  first, end = window[1], window[-1]
  # Use the actual stock timing predicate with private timer state. Never
  # synthesize cruise engagement or interpret the timer as ACC authorization.
  timer = SimpleNamespace(wrx_shift_start=None, wrx_clutch_release=None)
  expired = release = None
  down = moving_down = neutral_up = 0
  motion = True
  for prev, cs in pairwise(window):
    # Raw speed only. Real ACC also checks filtered speed and other inputs.
    # Include the tick before clutch-in. Releasing the brake cannot restore ACC.
    motion &= prev.forward and not prev.brake and prev.speed >= 16 * CV.MPH_TO_MS
    if prev.carNotReady and expired is None:
      down += cs.now - prev.now
      if motion:
        moving_down += cs.now - prev.now
    if not prev.carNotReady and prev.gearShifter == Gear.neutral:
      neutral_up += cs.now - prev.now
    if expired is None and not CarInterface._wrx_shift_valid(timer, prev, cs, cs.now):
      expired = cs.now
    if prev.carNotReady and not cs.carNotReady:
      release = cs.now
    if not cs.carNotReady and cs.gearShifter != Gear.neutral:
      # CarInterface.update clears both timers on this sample, even if
      # the instrument cluster has yet to display the next forward gear.
      timer.wrx_shift_start = timer.wrx_clutch_release = None

  start, stop = first.now, end.now
  i, j = bisect_left(requests, (start,)), bisect_left(requests, (stop,))
  before = requests[i - 1][1] if i and start - requests[i - 1][0] <= WRX_INPUT_TIMEOUT_NS else None
  resume = None
  if before == "mads" and end.speed:
    for ts, owner in requests[j:]:
      if ts - stop > WRX_INPUT_TIMEOUT_NS or owner in ("invalid", "unclassified", "cruise"):
        break
      if owner == "mads":
        resume = (ts - stop) / 1e6
        break
  return {
    "startNs": start, "outcome": "stop" if not end.speed else "same" if end.gear == window[0].gear else "change",
    "fromGear": window[0].gear, "toGear": end.gear if end.speed else None, "entryMph": first.speed * CV.MS_TO_MPH,
    "brakeBeforeEntry": window[0].brake, "brakeAtEntry": first.brake,
    "forwardThroughout": all(s.forward for s in window), "durationMs": (stop - start) / 1e6,
    "timerClutchDownMs": down / 1e6, "rawMotionClutchDownMs": moving_down / 1e6,
    "timerFailedMs": None if expired is None else (expired - start) / 1e6,
    "neutralClutchUpMs": neutral_up / 1e6, "gearWaitMs": (stop - release) / 1e6 if release and end.speed else None,
    "previousRequest": before, "recordedFrames": j - i, "recordedActive": sum(o not in ("inactive", "invalid") for _, o in requests[i:j]),
    "invalidFrames": sum(o == "invalid" for _, o in requests[i:j]), "firstMadsAfterGearMs": resume,
  }


def analyze(messages):
  requests = []
  shifts = list(windows(observations(messages, requests)))
  requests.sort()
  return [compare(w, requests) for w in shifts]


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlogs", type=Path, nargs="+", help="One WRX route, full rlog.zst segments in order")
  print(json.dumps(analyze(events(parser.parse_args().rlogs)), indent=2))
