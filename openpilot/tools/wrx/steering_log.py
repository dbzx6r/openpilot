"""Read full WRX rlogs. Keep host intent, camera input, echoes and controller results separate."""
import argparse
import json
from collections import Counter
from pathlib import Path

import zstandard

from openpilot.cereal import log

BUFFERS = ('wrxHostTx', 'wrxFactoryTx')
TOTALS = ('submitted', 'cancelRequests', 'sent', 'cancelled', 'sentDespiteCancel', 'sentWithoutCancelFlag', 'unknown')


def events(paths):
  for path in paths:
    if 'qlog' in path.name:
      raise ValueError("Use full rlogs. Quick logs omit most CAN traffic.")
    with path.open('rb') as raw, zstandard.ZstdDecompressor().stream_reader(raw) as reader:
      yield from log.Event.read_multiple_bytes(reader.read())


def source(frame):
  """Only attribute requests explicitly marked at the point of application."""
  if not frame.dat[1] & 0x10:
    return 'inactive'
  if frame.wrxMadsRequest == frame.wrxCruiseRequest:
    return 'unclassified'
  return 'mads' if frame.wrxMadsRequest else 'cruise'


def analyze(messages):
  requests, camera, echoes, profiles, issues = (Counter() for _ in range(5))
  permissions, ages = {}, {}
  last_uptime = None
  first = last = None
  paired = absent = 0
  for event in messages:
    kind = event.which()
    if kind == 'pandaStates':
      if not event.valid or not event.pandaStates:
        issues['invalid_panda_states'] += 1
        continue
      for i, p in enumerate(event.pandaStates):
        profile = f'{p.safetyModel}/{p.safetyParam:#x}/{p.alternativeExperience}'
        profiles[profile] += 1
        if i != 0:
          continue
        # card uses the primary Panda. Lateral alone also covers normal cruise.
        flags = permissions.setdefault(profile, Counter())
        flags['samples'] += 1
        flags['controlsAllowed'] += p.controlsAllowed
        flags['controlsAllowedMads'] += p.controlsAllowedMads
        flags['controlsAllowedLateral'] += p.controlsAllowedLateral
        flags['both'] += p.controlsAllowed and p.controlsAllowedMads
        flags['unhealthy'] += bool(p.heartbeatLost or p.safetyRxChecksInvalid or p.faults)
        if last_uptime is not None and p.uptime < last_uptime and first:
          issues['panda_restart'] += 1
        last_uptime = p.uptime
    elif kind == 'peripheralState':
      state = event.peripheralState
      present = [state._has(name) for name in BUFFERS]
      if not any(present):
        absent += 1
        continue
      if not event.valid or not all(present):
        issues['invalid_or_partial_pair'] += 1
        continue
      pair = {name: getattr(state, name).to_dict() for name in BUFFERS}
      if any(buf['readEndMonoTime'] < buf['readStartMonoTime'] or not buf['readStartMonoTime'] for buf in pair.values()):
        issues['invalid_read_time'] += 1
        continue
      if last and any(buf['readStartMonoTime'] < last[name]['readEndMonoTime'] or
                      any(buf[key] < last[name][key] for key in TOTALS) for name, buf in pair.items()):
        issues['counter_reset_or_reordered'] += 1
      first = first or pair
      last = pair
      paired += 1
    elif kind in ('sendcan', 'can'):
      for f in getattr(event, kind):
        if f.address != 0x124 or f.src not in ((0,) if kind == 'sendcan' else (2, 128, 192)):
          continue
        if not event.valid or len(f.dat) != 8 or f.dat[0] != (0x25 + sum(f.dat[1:])) & 0xff:
          issues[f'invalid_{kind}_0x124'] += 1
          continue
        active = bool(f.dat[1] & 0x10)
        if kind == 'sendcan':
          owner = source(f)
          requests[owner] += 1
          if active:
            age = event.wrxControlAgeUsPlusOne
            stats = ages.setdefault(owner, Counter())
            if not age:
              stats['untimed'] += 1
            elif age >= 100001:
              stats['expiredOrInvalid'] += 1
            else:
              stats['timed'] += 1
              stats['maxUs'] = max(stats['maxUs'], age - 1)
        elif f.src == 2:
          camera['active' if active else 'inactive'] += 1
        elif f.src == 128:
          echoes['submitted_active' if active else 'submitted_inactive'] += 1
        else:
          echoes['rejected_active' if active else 'rejected_inactive'] += 1

  # Both modes and inactive traffic use the host buffer. Never allocate its
  # cancellations or completions to individual commands based on proximity.
  deltas = {}
  if paired >= 2 and first and last and not issues['counter_reset_or_reordered'] and not issues['panda_restart']:
    for name in BUFFERS:
      start, end = first[name], last[name]
      totals = {key: end[key] - start[key] for key in TOTALS}
      totals.update(pendingStart=start['pending'], pendingEnd=end['pending'], lastCancelObservationUs=end['lastCancelObservationUs'],
                    startNs=start['readStartMonoTime'], endNs=end['readEndMonoTime'])
      deltas[name] = totals
  return {'hostRequests': requests, 'eyeSightInputs': camera, 'echoes': echoes, 'pandaProfiles': profiles,
          'pandaPermissionSamples': permissions, 'requestAge': ages,
          'pairedReads': paired, 'reportsWithoutCounters': absent, 'bufferDeltas': deltas, 'issues': issues}


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlogs', type=Path, nargs='+', help='Full rlog.zst segments from one WRX route, in order')
  args = parser.parse_args()
  print(json.dumps(analyze(events(args.rlogs)), indent=2, sort_keys=True))
