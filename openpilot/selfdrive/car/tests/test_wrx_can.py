import unittest
from unittest.mock import MagicMock, patch

from opendbc.car import structs
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_cruise import CruiseOutcome
from openpilot.cereal import custom, log
from openpilot.selfdrive.car import card
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp


class TestWrxCan(unittest.TestCase):
  def test_shadow_never_drives_controls(self):
    # Exercise the ordinary card publisher, even with downstream controls
    # initialized and the observer reporting a positive candidate.
    car = card.Car.__new__(card.Car)
    car.CP = structs.CarParams(carFingerprint=CAR.SUBARU_WRX_2024, passive=True, dashcamOnly=True)
    car.CI = MagicMock()
    car.CI.wrx_switch.outcome = CruiseOutcome.MAIN_ON_RELEASE
    car.CI.update.return_value = (structs.CarState(canValid=True), structs.CarStateSP())
    car.RI = MagicMock()
    car.RI.update.return_value = None
    car.can_sock, car.pm, car.sm, car.rk = MagicMock(), MagicMock(), MagicMock(), MagicMock()
    car.sm.frame, car.rk.remaining = 1, 0.
    car.sm.__getitem__.side_effect = {'carControl': structs.CarControl(), 'longitudinalPlanSP': None, 'onroadEvents': []}.__getitem__
    car.sm.seen = {'onroadEvents': True}
    car.sm.all_checks.return_value = True
    car.can_rcv_cum_timeout_counter = 0
    car.v_cruise_helper = MagicMock()
    car.v_cruise_helper.v_cruise_kph = car.v_cruise_helper.v_cruise_cluster_kph = 0
    car.is_metric = True
    car.last_actuators_output = structs.CarControl.Actuators()
    car.wrx_shadow = MagicMock()
    car.wrx_shadow.observe.return_value = custom.CarStateSP.WrxShadow.new_message(version=1, candidate=True)
    can = can_list_to_can_capnp([(0x22c, bytes(8), 1)])
    with patch.object(card.messaging, 'drain_sock_raw', return_value=[can]):
      car.step()
      self.assertTrue(car.initialized_prev)
      sent = dict(call.args for call in car.pm.send.call_args_list)
      self.assertEqual(set(sent), {'carState', 'carStateSP', 'carOutput'})
      with log.Event.from_bytes(sent['carStateSP'].to_bytes()) as e:
        self.assertTrue(e.valid and e.carStateSP.wrxShadow.candidate)
      self.assertTrue(car.CP.passive and car.CP.dashcamOnly)
      car.pm.reset_mock()
      car.wrx_shadow.observe.side_effect = ValueError('missing sample')
      with patch.object(card.cloudlog, 'exception'):
        car.step()
      self.assertIsNone(car.wrx_shadow)
      sent = dict(call.args for call in car.pm.send.call_args_list)
      self.assertEqual(set(sent), {'carState', 'carStateSP', 'carOutput'})
      self.assertFalse(sent['carStateSP'].carStateSP._has('wrxShadow'))
    car.CI.apply.assert_not_called()
    car.CI.init.assert_not_called()

  def test_partial_panda_receive(self):
    good = can_list_to_can_capnp([(0x13c, bytes(8), 1)])
    bad = can_list_to_can_capnp([(0x22c, bytes(8), 1)], valid=False)
    self.assertEqual(len(can_capnp_to_list([bad, good])), 2)

    for envelopes in ([bad], [bad, good], [good, bad], [good]):
      with self.subTest(count=len(envelopes), valid_first=envelopes[0] == good):
        car = MagicMock()
        car.wrx_shadow = None
        car.CP.carFingerprint = CAR.SUBARU_WRX_2024
        car.CI.update.return_value = (structs.CarState(canValid=True), structs.CarStateSP())
        car.can_rcv_cum_timeout_counter = 0
        car.v_cruise_helper.v_cruise_kph = car.v_cruise_helper.v_cruise_cluster_kph = 0
        car.sm['carControl'].enabled = False
        with patch.object(card.messaging, "drain_sock_raw", return_value=envelopes), patch.object(card, "REPLAY", True):
          cs, _, _ = card.Car.state_update(car)

        expected = can_capnp_to_list([good]) if good in envelopes else []
        car.CI.update.assert_called_once_with(expected)
        car.RI.update.assert_called_once_with(expected)
        self.assertEqual(cs.canValid, bad not in envelopes)
        self.assertEqual(car.can_rcv_cum_timeout_counter, int(not expected))
        if expected:
          self.assertEqual(car.can_log_mono_time, expected[0][0])
