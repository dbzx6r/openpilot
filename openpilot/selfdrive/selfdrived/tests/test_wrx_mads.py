import unittest
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.mads.mads import ModularAssistiveDrivingSystem
from openpilot.selfdrive.selfdrived.mads.state import State
from openpilot.selfdrive.selfdrived.state import StateMachine

E = log.OnroadEvent.EventName


class PandaSubscription(dict):
  def __init__(self, ps):
    super().__init__(pandaStates=[ps])
    self.valid = {"pandaStates": True}
    self.alive = {"pandaStates": True}


class TestWrxMads(unittest.TestCase):
  def setUp(self):
    settings = {"WrxMads": True, "MadsMainCruiseAllowed": True, "MadsUnifiedEngagementMode": True, "MadsSteeringMode": 0}
    params = SimpleNamespace(get_bool=settings.get, get=lambda k, **kw: settings[k])
    self.ps = log.PandaState.new_message(safetyModel="subaru", safetyParam=0x209, alternativeExperience=1024,
                                         controlsAllowedLateral=True, controlsAllowedMads=True)
    self.cp = car.CarParams.new_message(alternativeExperience=1024, safetyConfigs=[{"safetyModel": "subaru", "safetyParam": 0x209}])
    self.sm = PandaSubscription(self.ps)
    self.sd = SimpleNamespace(CP=self.cp, sm=self.sm, params=params, initialized=True, enabled=False, events=Events(),
                              state_machine=StateMachine(), disengage_on_accelerator=False, CS_prev=car.CarState.new_message())
    self.mads = ModularAssistiveDrivingSystem(self.sd)
    self.cs = car.CarState.new_message(canValid=True, vEgo=18., wrxStandbyDrive=True)
    self.cs.cruiseState.wrxMainQualified = True

  def test_ordinary_profile_and_mode_mismatch_cannot_send_mads_heartbeat(self):
    for param, alt in ((9, 0), (9, 1024), (0x109, 1024), (0x209, 5120)):
      self.cp.safetyConfigs[0].safetyParam = param
      self.cp.alternativeExperience = alt
      self.assertFalse(ModularAssistiveDrivingSystem(self.sd).enabled_toggle)

  def tick(self, *extra, valid=True):
    self.sd.events.clear()
    for event in (E.wrongGear, E.pcmDisable, *extra):
      self.sd.events.add(event)
    names = self.sd.events.names.copy()
    self.mads.update(self.cs.as_reader(), valid)
    self.assertEqual(self.sd.events.names, names)
    self.assertEqual(self.sd.state_machine.soft_disable_timer, 0)
    self.sd.CS_prev = self.cs.as_reader().as_builder()
    return self.mads.state_machine.state

  def test_main_source(self):
    self.cs.cruiseState.available = True
    self.cs.cruiseState.wrxMainQualified = False
    self.assertEqual(self.tick(), State.disabled)
    self.cs.cruiseState.wrxMainQualified = True
    self.assertEqual(self.tick(), State.enabled)
    self.assertFalse(self.sd.enabled)
    self.assertEqual(self.cs.gearShifter, "unknown")
    self.cs.cruiseState.wrxMainQualified = False
    self.assertEqual(self.tick(), State.disabled)

  def test_standby_requires_drive(self):
    self.cs.wrxStandbyDrive = False
    self.assertEqual(self.tick(), State.paused)
    self.assertFalse(self.mads.active)
    self.assertEqual(self.tick(), State.paused)
    self.cs.wrxStandbyDrive = True
    self.assertEqual(self.tick(), State.enabled)

  def test_override_and_disengage(self):
    self.assertEqual(self.tick(), State.enabled)
    self.assertEqual(self.tick(E.steerOverride), State.overriding)
    self.assertEqual(self.tick(), State.enabled)
    self.assertEqual(self.tick(E.steerOverride, E.steerDisengage), State.disabled)
    self.assertEqual(self.tick(), State.disabled)

  def test_manual_stop_before_wrong_gear_timeout(self):
    self.cp.transmissionType = 'manual'
    self.assertEqual(self.tick(), State.enabled)
    self.cs.wrxStandbyDrive = False
    self.cs.blockPcmEnable = self.cs.carNotReady = True
    self.cs.vEgo = 9.5
    self.assertEqual(self.tick(E.carNotReady), State.softDisabling)
    self.cs.vEgo = 7.
    self.assertEqual(self.tick(E.carNotReady), State.paused)
    self.cs.carNotReady = False
    self.cs.gearShifter = 'neutral'
    for _ in range(310):
      self.assertEqual(self.tick(), State.paused)
    self.cs.standstill = True
    self.cs.vEgo = 0.
    self.assertEqual(self.tick(), State.paused)
    self.assertTrue(self.mads.enabled)
    self.assertFalse(self.mads.active)
    self.cs.standstill = self.cs.blockPcmEnable = False
    self.cs.wrxStandbyDrive = True
    self.cs.gearShifter = 'unknown'
    self.cs.vEgo = 10.
    self.assertEqual(self.tick(), State.enabled)

  def test_manual_stop_does_not_hide_faults_or_rearm(self):
    self.cp.transmissionType = 'manual'
    self.assertEqual(self.tick(), State.enabled)
    self.cs.wrxStandbyDrive = False
    self.cs.blockPcmEnable = True
    self.cs.vEgo = 6.
    self.assertEqual(self.tick(), State.softDisabling)  # unknown without clutch
    self.cs.gearShifter = 'neutral'
    self.assertEqual(self.tick(E.steerTempUnavailable), State.softDisabling)
    self.assertEqual(self.tick(), State.paused)
    self.assertEqual(self.tick(E.steerDisengage), State.disabled)
    self.cs.wrxStandbyDrive = True
    self.cs.blockPcmEnable = False
    self.cs.gearShifter = 'unknown'
    self.cs.vEgo = 10.
    self.assertEqual(self.tick(), State.disabled)

  def test_manual_shifts_retain_session_without_a_new_main_edge(self):
    self.cp.transmissionType = 'manual'
    self.assertEqual(self.tick(), State.enabled)
    # Normal shift and double-clutch, with a brief clutch-up neutral interval.
    # This checks session continuity only. Angle permission is independent.
    for phases in (((155, True),), ((100, True), (10, False), (125, True))):
      self.cs.wrxStandbyDrive = False
      self.cs.blockPcmEnable = True
      for frames, clutch in phases:
        self.cs.carNotReady = clutch
        self.cs.gearShifter = 'unknown' if clutch else 'neutral'
        events = (E.carNotReady,) if clutch else ()
        for _ in range(frames):
          self.assertEqual(self.tick(*events), State.softDisabling)
          self.assertTrue(self.mads.enabled)
      self.cs.gearShifter = 'unknown'
      self.cs.wrxStandbyDrive = True
      self.cs.blockPcmEnable = self.cs.carNotReady = False
      self.assertEqual(self.tick(), State.enabled)

  def test_neutral_at_speed_still_times_out(self):
    self.cp.transmissionType = 'manual'
    self.assertEqual(self.tick(), State.enabled)
    self.cs.wrxStandbyDrive = False
    self.cs.blockPcmEnable = True
    self.cs.gearShifter = 'neutral'
    for _ in range(300):
      self.assertEqual(self.tick(), State.softDisabling)
    self.assertEqual(self.tick(), State.disabled)
    self.cs.vEgo = 0.
    self.assertEqual(self.tick(), State.disabled)

  def test_native_mismatch(self):
    self.assertEqual(self.tick(), State.enabled)
    self.ps.controlsAllowedLateral = self.ps.controlsAllowedMads = False
    for _ in range(199):
      self.assertEqual(self.tick(), State.enabled)
    self.assertEqual(self.tick(), State.disabled)
    self.assertEqual(self.tick(), State.disabled)
    self.ps.controlsAllowedLateral = self.ps.controlsAllowedMads = True
    self.assertEqual(self.tick(), State.disabled)

  def test_lkas_ready_does_not_reset_mismatch_budget(self):
    self.cs.vEgo = 3.8
    self.cs.blockPcmEnable = True
    self.assertEqual(self.tick(), State.enabled)
    for _ in range(3):
      self.ps.controlsAllowedLateral = self.ps.controlsAllowedMads = False
      for _ in range(60):
        self.assertEqual(self.tick(E.invalidLkasSetting), State.enabled)
      self.ps.controlsAllowedLateral = self.ps.controlsAllowedMads = True
      self.assertEqual(self.tick(), State.enabled)
    self.ps.controlsAllowedLateral = self.ps.controlsAllowedMads = False
    for _ in range(19):
      self.assertEqual(self.tick(E.invalidLkasSetting), State.enabled)
    self.assertEqual(self.tick(E.invalidLkasSetting), State.disabled)
    self.ps.controlsAllowedLateral = self.ps.controlsAllowedMads = True
    self.assertEqual(self.tick(), State.disabled)

  def test_combined_permission_and_acc(self):
    self.ps.controlsAllowedMads = False
    self.ps.controlsAllowed = True
    self.assertEqual(self.tick(), State.enabled)
    for _ in range(205):
      self.assertEqual(self.tick(), State.enabled)
    self.ps.controlsAllowed = self.ps.controlsAllowedLateral = False
    self.tick()
    self.assertEqual(self.mads.lateral_mismatch_counter, 1)
    self.sd.enabled = True
    self.tick()
    self.assertEqual(self.mads.lateral_mismatch_counter, 0)

  def test_no_rearm_on_recovery(self):
    self.assertEqual(self.tick(), State.enabled)
    self.assertEqual(self.tick(valid=False), State.disabled)
    self.assertFalse(self.mads.valid)
    self.assertEqual(self.tick(), State.disabled)

  def test_panda_feedback(self):
    for field, value in (("heartbeatLost", True), ("safetyRxChecksInvalid", True), ("safetyModel", "silent"),
                         ("safetyParam", 8), ("alternativeExperience", 1)):
      with self.subTest(field=field):
        self.cs.cruiseState.wrxMainQualified = False
        self.tick()
        self.cs.cruiseState.wrxMainQualified = True
        self.assertEqual(self.tick(), State.enabled)
        old = getattr(self.ps, field)
        setattr(self.ps, field, value)
        self.assertEqual(self.tick(), State.disabled)
        self.assertFalse(self.mads.valid)
        setattr(self.ps, field, old)
        self.assertEqual(self.tick(), State.disabled)

  def test_missing_panda(self):
    self.sm.alive["pandaStates"] = False
    self.assertEqual(self.tick(), State.disabled)
    self.assertFalse(self.mads.valid)
    self.sm.alive["pandaStates"] = True
    self.sm["pandaStates"].clear()
    self.assertEqual(self.tick(), State.disabled)
    self.assertFalse(self.mads.valid)

  def test_driver_monitoring_and_soft_disable(self):
    self.assertEqual(self.tick(E.tooDistracted), State.disabled)
    self.cs.cruiseState.wrxMainQualified = False
    self.tick()
    self.cs.cruiseState.wrxMainQualified = True
    self.assertEqual(self.tick(), State.enabled)
    for _ in range(300):
      self.assertEqual(self.tick(E.steerTempUnavailable), State.softDisabling)
    self.assertEqual(self.tick(E.steerTempUnavailable), State.disabled)

  def test_braking(self):
    self.assertEqual(self.tick(), State.enabled)
    self.cs.brakePressed = True
    self.assertEqual(self.tick(E.pedalPressed), State.enabled)
    self.mads.steering_mode_on_brake = 1
    self.assertEqual(self.tick(E.pedalPressed), State.paused)
    self.assertTrue(self.mads.enabled)
    self.assertFalse(self.mads.active)
    self.cs.brakePressed = False
    self.assertEqual(self.tick(), State.enabled)
    self.cs.brakePressed = True
    self.assertEqual(self.tick(E.pedalPressed, E.steerDisengage), State.disabled)

  def test_held_brake_at_entry(self):
    self.cs.brakePressed = True
    self.mads.steering_mode_on_brake = 1
    self.assertEqual(self.tick(E.pedalPressed), State.paused)
    self.assertFalse(self.mads.active)
    self.assertEqual(self.tick(), State.paused)
    self.cs.cruiseState.wrxMainQualified = False
    self.assertEqual(self.tick(), State.disabled)
    self.cs.cruiseState.wrxMainQualified = True
    self.mads.steering_mode_on_brake = 2
    self.assertEqual(self.tick(E.pedalPressed), State.disabled)
    self.cs.brakePressed = False
    self.assertEqual(self.tick(), State.disabled)

  def test_hard_disable_at_paused_entry(self):
    self.cs.wrxStandbyDrive = False
    self.assertEqual(self.tick(E.steerDisengage), State.disabled)
    self.cs.wrxStandbyDrive = True
    self.assertEqual(self.tick(), State.disabled)

  def test_mads_off(self):
    self.mads.enabled_toggle = False
    self.assertEqual(self.tick(), State.disabled)
    self.sd.enabled = True
    self.assertEqual(self.tick(E.pcmEnable), State.disabled)
    self.assertTrue(self.sd.enabled)

  def test_mismatch_while_pausing(self):
    self.assertEqual(self.tick(), State.enabled)
    self.mads.steering_mode_on_brake = 1
    self.ps.controlsAllowedLateral = self.ps.controlsAllowedMads = False
    self.mads.lateral_mismatch_counter = 199
    self.cs.brakePressed = True
    self.assertEqual(self.tick(E.pedalPressed), State.disabled)
    self.cs.brakePressed = False
    self.assertEqual(self.tick(), State.disabled)
