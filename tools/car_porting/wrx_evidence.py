"""Summarize recorded Subaru signals in saved comma rlog segments."""

import argparse
import bz2
import re
from collections import Counter, defaultdict
from collections.abc import Iterable, Iterator
from pathlib import Path

import capnp
import zstandard
from opendbc.can.dbc import DBC, Signal
from opendbc.car import Bus
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import CAR, DBC as SUBARU_DBC, FW_QUERY_CONFIG, SUBARU_ALT_VERSION_REQUEST, SUBARU_VERSION_REQUEST
from openpilot.cereal import log


# Discrete fields retain every change. Continuous measurements use the range
# of observed samples in each second, including short dips between transitions.
STATES = {
  "ES_DashStatus": ("Cruise_State", "Cruise_On", "Cruise_Activated_Dash", "Cruise_Disengaged_Dash", "Cruise_State_Msg"),
  "ES_Status": ("Cruise_Activated", "Cruise_Hold"),
  "ES_Brake": ("Cruise_Activated", "Cruise_Brake_Active"),
  "ES_LKAS_State": ("LKAS_Dash_State", "LKAS_ACTIVE"),
  "ES_LKAS_ANGLE": ("LKAS_Request",),
  "ES_Distance": ("Cruise_Cancel", "Cruise_Set", "Cruise_Resume"),
  "Cruise_Buttons": ("Main", "Set", "Resume"),
  "CruiseControl": ("Cruise_On", "Cruise_Activated"),
  "Cruise_Status": ("Cruise_On", "Cruise_Activated", "Clutch_Depressed"),
  "Throttle": ("Neutral",),
  "Transmission": ("Gear",),
  "CVT": ("CVT_Gear",),
  "Brake_Status": ("Brake", "ES_Brake"),
  "Brake_Pedal": ("Brake_Lights",),
  "Steering_Torque": ("Steer_Error_1", "Steer_Error_2", "Steer_Warning"),
  "Steering_Torque_2": ("Steering_Active", "Steering_Disabled"),
}
MEASUREMENTS = {
  "Brake_Pedal": {"Speed": "km/h", "Brake_Pedal": "counts"},
  "Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), "km/h"),
  "Throttle": {"Engine_RPM": "rpm"},
  "ES_LKAS_ANGLE": {"LKAS_Output": "deg"},
  "Steering_2": {"Steering_Angle": "deg"},
  "Steering_Torque": {"Steer_Torque_Sensor": "DBC units", "Steer_Torque_Output": "DBC units"},
}
MESSAGES = STATES.keys() | MEASUREMENTS.keys()
WRX = CAR.SUBARU_WRX_2026


def local_events(path: Path):
  if not path.is_file():
    raise ValueError("expected a local, regular rlog file")
  opener = {".zst": zstandard.open, ".bz2": bz2.open}.get(path.suffix, open)
  with opener(path, "rb") as f:
    # One segment at a time. The logger can write events out of timestamp order.
    return sorted(log.Event.read_multiple_bytes(f.read()), key=lambda e: e.logMonoTime)


def scaled_value(sig: Signal, data: bytes) -> float:
  raw = sig.get_raw_value(data)
  if sig.is_signed and raw & (1 << (sig.size - 1)):
    raw -= 1 << sig.size
  return raw * sig.factor + sig.offset


def firmware_line(fw):
  version = bytes(fw.fwVersion)
  known = version in FW_VERSIONS[WRX].get((fw.ecu.raw, fw.address, fw.subAddress or None), ())
  version_query = bool(fw.request) and bytes(fw.request[-1]) in (SUBARU_VERSION_REQUEST, SUBARU_ALT_VERSION_REQUEST)
  if known or (version_query and re.fullmatch(FW_QUERY_CONFIG.fw_version_regex, version)):
    value = version.hex()
  else:
    value = f"unreported ({len(version)} bytes)"
  return f"carParams.carFw bus={fw.bus} ecu={fw.ecu} address={fw.address:#x} subAddress={fw.subAddress} version={value}"


def evidence(paths: Iterable[Path]) -> Iterator[str]:
  dbc = DBC(SUBARU_DBC[WRX][Bus.pt])
  selected = {dbc.name_to_msg[name].address: dbc.name_to_msg[name] for name in MESSAGES}
  yield "Seconds from the first segment start. CAN RX values are Subaru DBC candidates; Cruise_State=2 is labeled Ready in the DBC."
  yield "Ranges use observed samples in each one-second window. Gear and button values require independent observation."
  origin = previous_start = None
  for number, path in enumerate(paths, 1):
    events = local_events(path)
    if not events:
      raise ValueError(f"segment {number} contains no events")
    start = events[0].logMonoTime
    if previous_start is not None and start <= previous_start:
      raise ValueError("supply distinct segments from one drive in chronological order")
    previous_start = start
    if origin is None:
      origin = start

    yield f"Segment {number} starts at +{(start - origin) / 1e9:.3f} s"
    rows = []
    seen: dict[int, set[str]] = defaultdict(set)
    previous = {}
    ranges: dict[tuple[int, int, str], dict[str, tuple[float, float]]] = defaultdict(dict)
    firmware = set()
    rejected = Counter()
    for event in events:
      if not event.valid:
        continue
      t = event.logMonoTime - origin
      if event.which() == "carParams":
        for fw in event.carParams.carFw:
          if fw.brand == "subaru":
            line = firmware_line(fw)
            if line not in firmware:
              rows.append((t, line))
              firmware.add(line)
      elif event.which() == "can":
        for frame in event.can:
          bus, address = frame.src, frame.address
          if bus >= 0x80:  # Panda returned/rejected a transmission; this is not a received observation.
            continue
          observed = seen[bus]
          if msg := selected.get(address):
            dat = bytes(frame.dat)
            checksum = msg.sigs["CHECKSUM"]
            if len(dat) != msg.size or (checksum.calc_checksum and checksum.get_raw_value(dat) != checksum.calc_checksum(address, checksum, bytearray(dat))):
              rejected[bus] += 1
              continue
            observed.add(msg.name)
            fields = []
            for name in STATES.get(msg.name, ()):
              value = msg.sigs[name].get_raw_value(dat)
              key = (bus, msg.name, name)
              if previous.get(key) != value:
                fields.append(f"{name}={value}")
                previous[key] = value
            if fields:
              rows.append((t, f"bus={bus} {msg.name} " + " ".join(fields)))
            if msg.name in MEASUREMENTS:
              window = ranges[t // 10**9, bus, msg.name]
              for name in MEASUREMENTS[msg.name]:
                sample = scaled_value(msg.sigs[name], dat)
                low, high = window.get(name, (sample, sample))
                window[name] = (min(low, sample), max(high, sample))

    for (second, bus, message), fields in ranges.items():
      values = [f"{name}={low:g}..{high:g} {MEASUREMENTS[message][name]}" for name, (low, high) in fields.items()]
      rows.append((second * 10**9, f"1s range bus={bus} {message} " + " ".join(values)))
    for t, line in sorted(rows, key=lambda row: row[0]):
      yield f"+{t / 1e9:.3f} s  {line}"
    if not seen:
      yield "No recorded CAN RX frames. All candidate CAN messages are unobserved."
    for bus, messages in sorted(seen.items()):
      yield f"bus={bus} unobserved messages: {', '.join(sorted(MESSAGES - messages)) or 'none'}"
      if rejected[bus]:
        yield f"bus={bus} skipped {rejected[bus]} candidate frames with wrong length or checksum"
    if not firmware:
      yield "No Subaru firmware entries recorded in carParams."


def main():
  parser = argparse.ArgumentParser(description=__doc__, epilog="From the checkout: python -m tools.car_porting.wrx_evidence /path/to/segment-0/rlog.zst")
  parser.add_argument("rlogs", nargs="+", type=Path, help="local full rlog, rlog.zst or rlog.bz2 files from one drive, in time order")
  args = parser.parse_args()
  try:
    for line in evidence(args.rlogs):
      print(line)
  except (OSError, ValueError, capnp.KjException, zstandard.ZstdError) as exc:
    parser.exit(1, f"Could not read local rlog ({type(exc).__name__}). Check the input files and segment order.\n")


if __name__ == "__main__":
  main()
