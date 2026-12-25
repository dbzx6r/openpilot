import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import zstandard

from openpilot.cereal import log
from openpilot.selfdrive.car import card
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.tools.wrx.steering_log import analyze, events

ACTIVE = (0x124, bytes.fromhex("3510000000000000"), 0)
IDLE = (0x124, bytes.fromhex("2500000000000000"), 0)


def event(frames, kind='sendcan', owner=None):
  data = can_list_to_can_capnp(frames, kind, wrx_owner=owner)
  with log.Event.from_bytes(data) as msg:
    return msg.as_builder()


def report(n, submitted, sent, cancelled=0):
  e = log.Event.new_message(valid=True, logMonoTime=n)
  peripheral = e.init('peripheralState')
  peripheral.wrxHostTx = {'submitted': submitted, 'sent': sent, 'cancelled': cancelled, 'readStartMonoTime': n, 'readEndMonoTime': n+1}
  peripheral.wrxFactoryTx = {'readStartMonoTime': n+2, 'readEndMonoTime': n+3}
  return e


def permission(uptime, ordinary, independent):
  e = log.Event.new_message(valid=True)
  ps = e.init('pandaStates', 1)[0]
  ps.uptime, ps.safetyModel, ps.safetyParam, ps.alternativeExperience = uptime, 'subaru', 0x109, 1024
  ps.controlsAllowed = ordinary
  ps.controlsAllowedMads = independent
  ps.controlsAllowedLateral = ordinary or independent
  return e


class TestSteeringLog(unittest.TestCase):
  def test_card(self):
    car = SimpleNamespace(initialized_prev=True, can_log_mono_time=200, sm=Mock(), pm=Mock(), CI=Mock())
    car.sm.logMonoTime = {'carControl': 100}
    for enabled, cruise, stamp, policy, wrx, expected in (
      (False, False, 100, True, True, 'mads'),
      (True, True, 0, True, True, 'cruise'),
      (True, True, 0, False, True, 'cruise'),
      (True, True, 0, False, False, 'unclassified'),
      (False, False, 100, False, True, 'unclassified'),
      (False, True, 100, True, True, 'unclassified'),
      (True, True, 100, True, True, 'unclassified'),
    ):
      with self.subTest(expected=expected, policy=policy, stamp=stamp), patch.object(card, 'update_permission'):
        car.wrx_mads, car.wrx_angle = policy, wrx
        frames = [ACTIVE, IDLE, (*ACTIVE[:2], 2), (0x123, ACTIVE[1], 0)]
        car.CI.apply.return_value = (None, frames)
        cs = SimpleNamespace(cruiseState=SimpleNamespace(enabled=cruise), canValid=True)
        cc = SimpleNamespace(enabled=enabled, latActive=True, wrxMadsMonoTime=stamp)
        card.Car.controls_update(car, cs, cc)
        service, data = car.pm.send.call_args.args
        self.assertEqual(service, 'sendcan')
        self.assertEqual(can_capnp_to_list([data], service)[0][1], frames)
        self.assertEqual(len(data), len(can_list_to_can_capnp(frames, service)))
        with log.Event.from_bytes(data) as msg:
          self.assertEqual(analyze([msg])['hostRequests'], {expected: 1, 'inactive': 1})
          for f in list(msg.sendcan)[1:]:
            self.assertFalse(f.wrxMadsRequest or f.wrxCruiseRequest)

  def test_sources(self):
    mixed = event([ACTIVE], owner='mads')
    mixed.sendcan[0].wrxCruiseRequest = True
    rx = event([(*ACTIVE[:2], bus) for bus in (2, 128, 192)] + [(*IDLE[:2], 2)], 'can', 'mads')
    self.assertTrue(all(not f.wrxMadsRequest for f in rx.can))
    result = analyze([event([ACTIVE]), mixed, event([ACTIVE], owner='mads'), event([ACTIVE], owner='cruise'), rx])
    self.assertEqual(result['hostRequests'], {'unclassified': 2, 'cruise': 1, 'mads': 1})
    self.assertEqual(result['eyeSightInputs'], {'active': 1, 'inactive': 1})
    self.assertEqual(result['echoes'], {'submitted_active': 1, 'rejected_active': 1})
    self.assertEqual(result['bufferDeltas'], {})

  def test_control_age(self):
    # Only active requests on the matched profile carry a source age.
    with patch('openpilot.selfdrive.pandad.pandad_api_impl.time.monotonic', return_value=1.0):
      for source, expected in [(None, 0), (1_000_000_000, 1), (999_999_999, 2), (990_000_000, 10_001),
                               (900_000_000, 100_001), (1_000_000_001, 100_001), (0, 100_001)]:
        for owner in ('cruise', 'mads'):
          data = can_list_to_can_capnp([ACTIVE], 'sendcan', wrx_owner=owner, wrx_source_ns=source)
          with log.Event.from_bytes(data) as msg:
            self.assertEqual(msg.wrxControlAgeUsPlusOne, expected)
            self.assertEqual(msg.sendcan[0].dat, ACTIVE[1])
      for frame in (IDLE, (*ACTIVE[:2], 2), (0x123, ACTIVE[1], 0)):
        data = can_list_to_can_capnp([frame], 'sendcan', wrx_owner='mads', wrx_source_ns=990_000_000)
        with log.Event.from_bytes(data) as msg:
          self.assertEqual(msg.wrxControlAgeUsPlusOne, 0)

  def test_outcomes(self):
    baseline = report(10, 50, 50)
    cancelled = report(20, 52, 51, 1)
    partial = report(15, 51, 50)
    partial.peripheralState.disown('wrxFactoryTx')
    missing = log.Event.new_message(valid=True)
    missing.init('peripheralState')
    result = analyze([missing, baseline, partial, cancelled])
    self.assertEqual(result['reportsWithoutCounters'], 1)
    self.assertEqual(result['pairedReads'], 2)
    self.assertEqual(result['issues'], {'invalid_or_partial_pair': 1})
    self.assertEqual(result['bufferDeltas']['wrxHostTx']['cancelled'], 1)
    self.assertEqual(result['bufferDeltas']['wrxHostTx']['sent'], 1)
    self.assertEqual(result['bufferDeltas']['wrxFactoryTx']['sent'], 0)
    self.assertEqual(analyze([baseline, report(20, 0, 0)])['bufferDeltas'], {})

  def test_invalid(self):
    result = analyze([event([(0x124, b'', 0), (0x124, bytes(8), 0)], owner='mads')])
    self.assertFalse(result['hostRequests'])
    self.assertEqual(result['issues'], {'invalid_sendcan_0x124': 2})
    with self.assertRaises(ValueError):
      list(events([Path('qlog.zst')]))

  def test_full_log(self):
    cruise = event([ACTIVE], owner='cruise')
    mads = event([ACTIVE], owner='mads')
    mads.wrxControlAgeUsPlusOne = 10000
    expired = event([ACTIVE], owner='mads')
    expired.wrxControlAgeUsPlusOne = 100001
    last = report(20, 6, 2, 1)
    tx = last.peripheralState.wrxHostTx
    tx.cancelRequests, tx.sentDespiteCancel, tx.sentWithoutCancelFlag = 3, 1, 1
    tx.pending, tx.lastCancelObservationUs = 1, 159
    unhealthy = permission(4, False, False)
    unhealthy.pandaStates[0].heartbeatLost = True
    rows = [report(10, 0, 0), permission(1, True, False), cruise, permission(2, True, True),
            permission(3, False, True), mads, expired, unhealthy, last]
    with tempfile.TemporaryDirectory() as tmp:
      path = Path(tmp) / 'rlog.zst'
      path.write_bytes(zstandard.ZstdCompressor().compress(b''.join(row.to_bytes() for row in rows)))
      result = analyze(events([path]))
    self.assertEqual(result['pandaPermissionSamples']['subaru/0x109/1024'],
                     {"samples": 4, "controlsAllowed": 2, "controlsAllowedMads": 2, "controlsAllowedLateral": 3, "both": 1, "unhealthy": 1})
    self.assertEqual(result['requestAge'], {'cruise': {'untimed': 1}, 'mads': {'timed': 1, 'maxUs': 9999, 'expiredOrInvalid': 1}})
    self.assertEqual(result['bufferDeltas']['wrxHostTx'],
                     {"submitted": 6, "sent": 2, "cancelled": 1, "cancelRequests": 3, "sentDespiteCancel": 1, "sentWithoutCancelFlag": 1,
                          "unknown": 0, "pendingStart": 0, "pendingEnd": 1, "startNs": 10, "endNs": 21, "lastCancelObservationUs": 159})

  def test_primary_panda_restart(self):
    before = permission(50, True, False)
    invalid = permission(45, False, True)
    invalid.valid = False
    after = permission(1, False, False)
    result = analyze([before, report(10, 0, 0), invalid, after, report(20, 1, 1)])
    self.assertEqual(result['issues'], {'invalid_panda_states': 1, 'panda_restart': 1})
    self.assertEqual(result['pandaPermissionSamples']['subaru/0x109/1024']['controlsAllowedMads'], 0)
    self.assertFalse(result['bufferDeltas'])
