"""Offline WRX event tests. No vehicle connection, messaging sockets or persistent settings.

From a built sunnypilot checkout, run python3 -m unittest -v openpilot.sunnypilot.mads.tests.test_wrx_mads
The decoder tests use packed WRX CAN inputs. All engagement is simulated.
"""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventName = log.OnroadEvent.EventName


class TestWrxMads(unittest.TestCase):
  def setUp(self):
    car = CAR.SUBARU_WRX_2024
    fw = [structs.CarParams.CarFw(brand="subaru", ecu=ecu, address=addr, fwVersion=versions[0])
          for (ecu, addr, _), versions in FW_VERSIONS[car].items()]
    cp = CarInterface.get_params(car, gen_empty_fingerprint(), fw, alpha_long=False, is_release=False, docs=False)
    self.assertTrue(cp.dashcamOnly)
    cp.passive = True
    sp = CarInterface.get_non_essential_params_sp(cp, car)
    self.ci = CarInterface(cp, sp)
    self.pack = CANPacker(DBC[car][Bus.pt]).make_can_msg
    self.car_events = CarEvents(cp)
    params = SimpleNamespace(get_bool=lambda k: k in ("Mads", "MadsMainCruiseAllowed"),
                             get=lambda k, **kw: MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    self.sd = SimpleNamespace(CP=cp, CP_SP=sp, params=params, enabled=False, initialized=True, events=Events(),
                              events_sp=EventsSP(), state_machine=StateMachine(), CS_prev=structs.CarState())
    with patch("openpilot.sunnypilot.mads.mads.Params", return_value=params):
      self.mads = ModularAssistiveDrivingSystem(self.sd)

  def step(self, cs):
    self.sd.events.clear()
    self.sd.events_sp.clear()
    for event in self.car_events.update(cs, self.sd.CS_prev, structs.CarControl()).names:
      self.sd.events.add(event)
    if cs.brakePressed and (not self.sd.CS_prev.brakePressed or not cs.standstill):
      self.sd.events.add(EventName.pedalPressed)
    # Exercise only the event policy. The real passive update never steps this state machine.
    self.mads.update_events(cs)
    self.mads.enabled, self.mads.active = self.mads.state_machine.update()
    self.sd.CS_prev = cs
    return self.mads.active

  def test_passive_update_does_not_actuate(self):
    # Even an idealized main edge must leave the passive production update inactive.
    cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
    cs.cruiseState.available = True
    self.mads.update(cs)
    self.assertFalse(self.mads.enabled)
    self.assertFalse(self.mads.active)
    cc = structs.CarControl(enabled=True, latActive=True)
    _, sends = self.ci.apply(cc.as_reader(), structs.CarControlSP(), 0)
    self.assertFalse(sends)

  def test_synthetic_main_without_acc(self):
    # Hypothetical known forward gear and an unambiguous main edge. Neither is inferred from WRX logs.
    for stop in ("main_off", "camera_veto", "after_brake_release"):
      with self.subTest(stop=stop):
        end = 50 if stop == "after_brake_release" else 35
        for frame in range(60):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=10 <= frame < 45)
          cs.cruiseState.available = frame >= 2 and (frame < end or stop == "camera_veto")
          cs.blockPcmEnable = frame == end and stop == "camera_veto"
          self.assertFalse(cs.cruiseState.enabled)
          self.assertEqual(self.step(cs), 2 <= frame < end, frame)

  def test_main_off_during_braking_cannot_resume_on_gear_change(self):
    # Main can drop without a separate cancel event. A simultaneous low-speed
    # gear change must not convert that disengagement to a resumable pause.
    self.assertFalse(self.step(structs.CarState(canValid=True, gearShifter="drive")))
    for gear in ("neutral", "unknown", "reverse"):
      with self.subTest(gear=gear):
        for frame in range(7):
          cs = structs.CarState(canValid=True, gearShifter=gear if frame in (2, 3) else "drive", vEgo=1., brakePressed=1 <= frame <= 4)
          cs.cruiseState.available = frame < 2
          self.assertEqual(self.step(cs), frame < 2, frame)
          self.assertEqual(self.mads.enabled, frame < 2, frame)

  def test_brake_modes_without_acc(self):
    self.assertFalse(self.step(structs.CarState(canValid=True, gearShifter="drive")))
    for mode, expected in (
      (MadsSteeringModeOnBrake.REMAIN_ACTIVE, [True, True, True, True, False]),
      (MadsSteeringModeOnBrake.PAUSE, [True, False, False, True, False]),
      (MadsSteeringModeOnBrake.DISENGAGE, [True, False, False, False, False]),
    ):
      with self.subTest(mode=mode):
        self.mads.steering_mode_on_brake = mode
        states = []
        for i in range(5):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=i in (1, 2))
          cs.cruiseState.available = i != 4
          states.append(self.step(cs))
        self.assertEqual(states, expected)

  def wrx_sample(self, frame, *, main, brake, acc=False, cancel=False, camera=False):
    values = {
      (CanBus.main, "Throttle"): {"Engine_RPM": 1800},
      (CanBus.alt, "Cruise_Status"): {"WRX_Gear_Indicator": 3},
      (CanBus.alt, "WRX_Cruise_Status"): {"Cruise_On": main, "Cruise_Cancel": cancel},
      (CanBus.alt, "ES_Status"): {"Cruise_Activated": acc},
      (CanBus.alt, "ES_Distance"): {"Cruise_Cancel": cancel},
      (CanBus.alt, "Brake_Status"): {"Brake": brake},
      (CanBus.alt, "Wheel_Speeds"): dict.fromkeys(("FL", "FR", "RL", "RR"), 40),
      (CanBus.camera, "ES_DashStatus"): {"Cruise_On": 1},
      (CanBus.camera, "ES_LKAS_ANGLE"): {"LKAS_Request": camera},
    }
    frames = [self.pack(msg.name, parser.bus, values.get((parser.bus, msg.name), {}))
              for parser in self.ci.can_parsers.values() for msg in parser.message_states.values()]
    return frame * 50_000_000, frames

  def test_decoded_main_off_while_braking(self):
    # Model an unambiguous main edge for the state machine. In the actual
    # recordings every main-on transition coincides with a cancellation.
    self.ci.CS.update(self.ci.can_parsers)

    for i in (1, 2, 3, 4, 5, 7, 8, 9, 10):
      # In one batch main drops then returns. Neither the camera display,
      # main recovery nor subsequent brake release should cause a restart.
      batch = [self.wrx_sample(6, main=False, brake=True)] if i == 7 else []
      batch.append(self.wrx_sample(i, main=i >= 3, brake=4 <= i <= 8))
      cs, _ = self.ci.update(batch)
      self.assertTrue(cs.canValid)
      self.assertFalse(cs.cruiseState.enabled)
      self.assertEqual(cs.brakePressed, 4 <= i <= 8)
      self.assertEqual(cs.blockPcmEnable, i == 7)
      self.assertEqual(self.step(cs), 3 <= i <= 5, i)
      self.assertEqual(self.mads.enabled, 3 <= i <= 5, i)

  def test_disengage_brake_wins_over_other_inputs(self):
    self.mads.steering_mode_on_brake = MadsSteeringModeOnBrake.DISENGAGE
    self.mads.disengage_on_accelerator = True
    for overlap in ("main", "held", "gas", "neutral"):
      with self.subTest(overlap=overlap):
        # After a simultaneous pedal or gear change, neither brake release
        # nor returning to drive is a new request for assistance.
        brake_frame = 2 if overlap in ("main", "held") else 3
        for frame in range(7):
          braking = frame == brake_frame or (overlap == "held" and frame == 1)
          gear = "neutral" if overlap == "neutral" and braking else "drive"
          cs = structs.CarState(canValid=True, gearShifter=gear, vEgo=1., brakePressed=braking, gasPressed=braking and overlap == "gas")
          cs.cruiseState.available = frame >= 2
          self.assertEqual(self.step(cs), 2 <= frame < brake_frame, frame)
          self.assertEqual(self.mads.enabled, 2 <= frame < brake_frame, frame)

  def test_batched_brake_disengagement(self):
    self.mads.steering_mode_on_brake = MadsSteeringModeOnBrake.DISENGAGE
    self.ci.CS.update(self.ci.can_parsers)
    for i in (1, 2, 3, 5, 6):
      batch = [self.wrx_sample(4, main=True, brake=True)] if i == 5 else []
      batch.append(self.wrx_sample(i, main=i >= 3, brake=False))
      cs, _ = self.ci.update(batch)
      self.assertTrue(cs.canValid)
      self.assertEqual(cs.brakePressed, i == 5)
      self.assertEqual(self.step(cs), i == 3)
      self.assertEqual(self.mads.enabled, i == 3)

  def test_startup_with_main_already_on(self):
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 7):
      cs, _ = self.ci.update([self.wrx_sample(i, main=True, brake=False)])
      self.assertTrue(cs.cruiseState.available)
      self.assertFalse(self.step(cs))
      self.assertFalse(self.mads.enabled)

  def test_main_request_outside_drive_is_not_queued(self):
    for gear in ("neutral", "reverse", "unknown"):
      with self.subTest(gear=gear):
        for i in range(6):
          cs = structs.CarState(canValid=True, gearShifter=gear if i == 2 else "drive", vEgo=1.)
          cs.cruiseState.available = i >= 2
          self.assertFalse(self.step(cs))
          self.assertFalse(self.mads.enabled)

  def test_stale_brake_and_recovery(self):
    self.mads.steering_mode_on_brake = MadsSteeringModeOnBrake.DISENGAGE
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 100):
      _, frames = self.wrx_sample(i, main=i >= 76, brake=False)
      if 80 <= i < 90:
        frames = [msg for msg in frames if msg[0] != 0x13c]
      cs, _ = self.ci.update([(i * 20_000_000, frames)])
      # The parser still accepts the bus at the first stale sample.
      if i == 87:
        self.assertTrue(cs.canValid)
      self.assertEqual(cs.blockPcmEnable, 87 <= i < 90, i)
      self.assertEqual(self.step(cs), 76 <= i < 87, i)
      self.assertEqual(self.mads.enabled, 76 <= i < 87, i)

  def test_acc_cancel_with_main_retained(self):
    # The single CRUISE switch can return ACC to standby with main still on.
    # A change in when the ACC status arrives must not cause a restart.
    self.ci.CS.update(self.ci.can_parsers)
    for sequence, delta in enumerate((0, 1, -1)):
      with self.subTest(acc_drop_relative_to_cancel=delta):
        for i in range(1, 13):
          frame = 12 * sequence + i
          sample = self.wrx_sample(frame, main=i >= 3, brake=False, acc=4 <= i < 7 + delta, cancel=7 <= i <= 9)
          cs, _ = self.ci.update([sample])
          self.assertTrue(cs.canValid)
          self.assertEqual(cs.cruiseState.available, i >= 3)
          self.assertEqual(cs.cruiseState.enabled, 4 <= i < 7 + delta)
          self.assertEqual(self.step(cs), 3 <= i < 7, i)
          self.assertEqual(self.mads.enabled, 3 <= i < 7, i)

  def test_recorded_main_cancel_pattern(self):
    # Reconstruct the paired edge and release seen on the manual. Keep the decoder's actual gear.
    # Register the messages requested by the WRX decoder before supplying the first batch.
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 12):
      cs, _ = self.ci.update([self.wrx_sample(i, main=i >= 3, brake=5 <= i <= 8, cancel=i == 3, camera=i == 7)])
      self.assertTrue(cs.canValid)
      self.assertFalse(cs.standstill)
      self.assertEqual(cs.gearShifter, structs.CarState.GearShifter.drive)
      self.assertEqual(cs.stockLkas, i == 7)
      self.assertEqual(cs.cruiseState.available, i >= 3)
      self.assertFalse(cs.cruiseState.enabled)
      self.assertEqual(cs.brakePressed, 5 <= i <= 8)
      self.assertEqual(cs.blockPcmEnable, i in (3, 7))
      self.assertFalse(self.step(cs))
      self.assertFalse(self.mads.enabled)
