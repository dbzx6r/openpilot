import unittest
from unittest.mock import MagicMock, patch

from opendbc.car import structs
from opendbc.car.subaru.values import CAR
from openpilot.selfdrive.car import card
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp


class TestWrxCan(unittest.TestCase):
  def test_partial_panda_receive(self):
    good = can_list_to_can_capnp([(0x13c, bytes(8), 1)])
    bad = can_list_to_can_capnp([(0x22c, bytes(8), 1)], valid=False)
    self.assertEqual(len(can_capnp_to_list([bad, good])), 2)

    for envelopes in ([bad], [bad, good], [good, bad], [good]):
      with self.subTest(count=len(envelopes), valid_first=envelopes[0] == good):
        car = MagicMock()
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
