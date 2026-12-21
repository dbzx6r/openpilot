import unittest

from opendbc.car import structs
from opendbc.car.subaru.values import WRX_INPUT_TIMEOUT_NS
from opendbc.car.subaru.wrx_controller import CONTROL_NS
from openpilot.cereal import log
from openpilot.selfdrive.car.tests.wrx_intent import WITHDRAWAL_NS, WrxIntent

STATE = 1_000_000_000
PUBLICATION = STATE + 3_000_000
CAMERA = STATE + CONTROL_NS
LAST = CAMERA - WITHDRAWAL_NS
ORIGINAL = bytes.fromhex("25 00 00 00 00 00 00 00")
OFFER = bytes.fromhex("65 10 00 00 00 00 00 30")


class TestWrxIntent(unittest.TestCase):
  def setUp(self):
    self.cc = structs.CarControl(latActive=True)
    self.dm = log.DriverMonitoringState.new_message()

  def prepare(self):
    slot = WrxIntent()
    slot.monitor(CAMERA - WRX_INPUT_TIMEOUT_NS, True, self.dm)
    self.assertTrue(slot.prepare(STATE, 15, self.cc, OFFER))
    return slot

  def ready(self):
    slot = self.prepare()
    self.assertTrue(slot.publish(PUBLICATION, STATE, True, self.cc))
    self.assertTrue(slot.check(LAST, self.cc))
    return slot

  def test_one_shot_on_every_outcome(self):
    for serial, data, healthy, outcome in ((16, ORIGINAL, True, "compare"), (16, OFFER, True, "factory"),
                                           (16, ORIGINAL, False, "withdrawn"), (32, ORIGINAL, True, "withdrawn"),
                                           (16, ORIGINAL[:7], True, "factory"), (16, b"\x26\x01" + bytes(6), True, "factory")):
      with self.subTest(serial=serial, data=data, healthy=healthy):
        slot = self.ready()
        self.assertEqual(slot.consume(CAMERA, serial, data, check_ns=LAST, healthy=healthy), outcome)
        self.assertEqual(slot.consume(CAMERA, 16, ORIGINAL, check_ns=LAST, healthy=True), "withdrawn")

  def test_check_cannot_renew_inputs_or_be_inferred(self):
    for offset in (-1, 0, 1):
      slot = self.prepare()
      self.assertTrue(slot.publish(PUBLICATION, STATE, True, self.cc))
      self.assertTrue(slot.check(LAST + offset, self.cc))
      self.assertEqual(slot.consume(CAMERA, 16, ORIGINAL, check_ns=LAST + offset, healthy=True),
                       "no_recent_check" if offset < 0 else "compare")
    slot = self.ready()
    self.assertTrue(slot.check(CAMERA, self.cc))
    self.assertEqual(slot.consume(CAMERA + 1, 16, ORIGINAL, check_ns=CAMERA, healthy=True), "expired_input")
    slot = self.ready()
    self.assertEqual(slot.consume(CAMERA, 16, ORIGINAL, check_ns=LAST + 1, healthy=True), "no_recent_check")
    slot = self.ready()
    self.assertTrue(slot.check(CAMERA, self.cc))
    self.assertEqual(slot.consume(CAMERA, 16, ORIGINAL, check_ns=CAMERA, healthy=True), "no_recent_check")

  def test_control_must_match_state_and_request(self):
    for state, stamp, valid in ((STATE - 1, PUBLICATION, True), (STATE, STATE, True), (STATE, PUBLICATION, False), (STATE, CAMERA, True)):
      slot = self.prepare()
      self.assertFalse(slot.publish(stamp, state, valid, self.cc))
      self.assertFalse(slot.publish(PUBLICATION, STATE, True, self.cc))
    slot = self.prepare()
    self.cc.actuators.steeringAngleDeg = 1.
    self.assertFalse(slot.publish(PUBLICATION, STATE, True, self.cc))

  def test_vetoes_consume_intent(self):
    for why in ("withdraw", "cancel", "inactive", "long", "escalation", "new_control", "lockout", "superseded_check", "nonfinite"):
      with self.subTest(why=why):
        slot = self.ready()
        other = structs.CarControl(latActive=True)
        if why == "withdraw":
          slot.withdraw()
        elif why == "new_control":
          self.assertFalse(slot.publish(LAST + 1, STATE, True, other))
        elif why == "lockout":
          slot.monitor(LAST + 1, True, log.DriverMonitoringState.new_message(lockout=True))
          slot.monitor(LAST + 2, True, self.dm)
        elif why == "superseded_check":
          self.assertTrue(slot.check(LAST + 1, other))
        else:
          other.cruiseControl.cancel = why == "cancel"
          other.latActive = why != "inactive"
          other.longActive = why == "long"
          other.driverMonitoringEscalation = why == "escalation"
          if why == "nonfinite":
            other.actuators.steeringAngleDeg = float("nan")
          self.assertFalse(slot.check(LAST + 1, other))
        self.assertNotEqual(slot.consume(CAMERA, 16, ORIGINAL, check_ns=LAST, healthy=True), "compare")
