"""Compare two observed status signals in a complete, stationary WRX lighting recording."""
import argparse
import json
from collections import Counter
from itertools import pairwise
from pathlib import Path
from statistics import median

from openpilot.selfdrive.ui.mici.layouts.settings.hazard_patterns import FACTORY, PATTERNS, lamps_at

DASH, STATUS = 0x390, 0x3AE
DIRECTIONS = {0: "off", 1: "left", 3: "right", 5: "both"}
LAMPS = ("off", "left", "right", "both")


def preview_counts(pattern, duration_ms):
  """Count rising edges on two simulated pixels during a recorded interval."""
  counts = [0, 0]
  last = (False, False)
  for t in range(duration_ms):
    pair = lamps_at(pattern, t)
    for i in (0, 1):
      counts[i] += pair[i] and not last[i]
    last = pair
  return counts


def analyze(messages, pattern=FACTORY):
  # Use one bus only. Copies on other buses and Panda echoes are not new flashes.
  counts = Counter()
  previous = {}
  pulses, intervals, switch_edges, tails = [], [], [], []
  start = lamp_on = state_on = None
  state = lamp = "off"
  switch = False
  samples = 0
  for event in messages:
    if start is None:
      start = event.logMonoTime
    kind = event.which()
    if kind == "carState" and event.valid:
      samples += 1
      if not event.carState.standstill or event.carState.vEgoRaw != 0:
        raise ValueError("Use a stationary recording")
    if kind not in ("can", "sendcan"):
      continue
    for frame in getattr(event, kind):
      address = frame.address
      if address not in (DASH, STATUS):
        continue
      if kind == "sendcan":
        counts["sendcan"] += 1
        continue
      if frame.src != 0:
        continue
      t = (event.logMonoTime - start) / 1e6
      data = frame.dat
      checksum = (sum(data[1:]) + (address >> 8) + (address & 255)) & 255
      if not event.valid or len(data) != 8 or data[0] != checksum:
        raise ValueError(f"Invalid {address:#x} sample at {t:.1f} ms")
      counter = data[1] & 15
      if address in previous:
        last_t, last_counter = previous[address]
        if counter != (last_counter + 1) % 16 or not 0 <= t - last_t < 250:
          raise ValueError(f"Discontinuous {address:#x} recording at {t:.1f} ms")
      previous[address] = (t, counter)
      counts[hex(address)] += 1

      if address == DASH:
        current = LAMPS[(data[6] >> 2) & 3]
        if current != lamp:
          if lamp_on is not None:
            pulses.append((lamp_on, t, lamp))
          lamp_on = t if current != "off" else None
          lamp = current
      else:
        # These are correlations in the recording. Neither field establishes switch ownership.
        flag = bool(data[2] & 8)
        if flag != switch:
          switch_edges.append(t)
          switch = flag
        current = DIRECTIONS.get(data[3] >> 4)
        if current is None:
          raise ValueError(f"Unknown signaling state at {t:.1f} ms")
        if current in ("left", "right") and (data[3] & 15) == 0:
          tails.append(t)
        if current != state:
          if state_on is not None:
            intervals.append((state_on, t, state))
          state_on = t if current != "off" else None
          state = current

  if not samples or len(previous) != 2 or not intervals or state_on is not None or lamp_on is not None:
    raise ValueError("Expected a complete stationary test with both status signals")

  episodes, off_times = [], []
  for begin, end, direction in intervals:
    group = [(on, off) for on, off, side in pulses if begin <= on < end and side == direction]
    if not group:
      raise ValueError(f"No matching lamp onset at {begin:.1f} ms")
    off_times.extend(b[0] - a[1] for a, b in pairwise(group))
    entry = {"state": direction, "first_on_s": round(group[0][0] / 1000, 3), "last_off_s": round(group[-1][1] / 1000, 3),
             "lead_ms": round(group[0][0] - begin, 2), "flashes": len(group)}
    if direction == "both":
      entry["preview_left_right"] = preview_counts(pattern, round(group[-1][1] - group[0][0]))
    else:
      # A zero low nibble before the high nibble clears occurred on the two courtesy taps.
      entry["low_nibble_cleared"] = any(begin <= t < end for t in tails)
    episodes.append(entry)
  if sum(row["flashes"] for row in episodes) != len(pulses):
    raise ValueError("Unmatched lamp onset")
  return {"frames": {k: counts[k] for k in ("0x390", "0x3ae", "sendcan")}, "stationary_samples": samples,
          "median_on_ms": round(median(off - on for on, off, _ in pulses), 2),
          "median_off_ms": round(median(off_times), 2) if off_times else None,
          "bit19_edges_s": [round(t / 1000, 3) for t in switch_edges], "preview": pattern, "episodes": episodes}


if __name__ == "__main__":
  from openpilot.tools.wrx.steering_log import events

  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("logs", type=Path, nargs="+", help="Consecutive full rlogs in segment order")
  parser.add_argument("--preview", choices=list(PATTERNS), default=FACTORY)
  args = parser.parse_args()
  print(json.dumps(analyze(events(args.logs), args.preview), indent=2))
