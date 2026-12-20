"""Offline WRX event tests. No vehicle connection, messaging sockets or persistent settings.

From a built sunnypilot checkout, run python3 -m unittest -v openpilot.sunnypilot.mads.tests.test_wrx_mads
The decoder tests use packed WRX CAN inputs. All engagement is simulated.
"""
import time
import unittest
from itertools import product
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, WRX_CARS, CanBus
from opendbc.car.subaru.wrx_cruise import CruiseOutcome
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import custom, log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake, read_steering_mode_param, set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName


class WrxMessages(dict):
  panda_valid = True

  def __init__(self, **messages):
    super().__init__(messages)
    self.recv_time = dict.fromkeys(messages, time.monotonic())
    self.updated = dict.fromkeys(messages, True)

  def all_checks(self, services):
    return self.panda_valid if "pandaStates" in services else True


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
    params = SimpleNamespace(get_bool=lambda k: k in ("Mads", "MadsMainCruiseAllowed", "MadsUnifiedEngagementMode"),
                             get=lambda k, **kw: MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    # Model the proposed Subaru profile. A passive device uses noOutput.
    self.base_grant = None
    self.panda = log.PandaState.new_message(safetyModel="subaru", safetyParam=cp.safetyConfigs[0].safetyParam,
                                           controlsAllowedLateral=True)
    self.panda_age = self.output_age = 0.
    sm = WrxMessages(pandaStates=[self.panda], carControl=structs.CarControl())
    self.sd = SimpleNamespace(CP=cp, CP_SP=sp, params=params, enabled=False, initialized=True, events=Events(), wrx_panda_now_ns=0,
                              events_sp=EventsSP(), state_machine=StateMachine(), CS_prev=structs.CarState(), sm=sm)
    self.sd.CP.alternativeExperience = 0
    set_alternative_experience(cp, sp, params)
    self.panda.alternativeExperience = cp.alternativeExperience
    with patch("openpilot.sunnypilot.mads.mads.Params", return_value=params):
      self.mads = ModularAssistiveDrivingSystem(self.sd)

  def set_brake_mode(self, mode):
    # Exercise the generic state machine's other modes in isolation. Normal
    # WRX setup above always uses the real platform policy for both consumers.
    self.mads.steering_mode_on_brake = mode
    self.sd.CP.alternativeExperience = 0
    with patch("openpilot.sunnypilot.mads.helpers.read_steering_mode_param", return_value=mode):
      set_alternative_experience(self.sd.CP, self.sd.CP_SP, self.sd.params)
    self.panda.alternativeExperience = self.sd.CP.alternativeExperience

  def test_brake_setting_is_vehicle_specific(self):
    # Read-only params also catch accidental writes to cruise preferences.
    ae = ALTERNATIVE_EXPERIENCE
    for car, saved, enabled in product((*WRX_CARS, CAR.SUBARU_OUTBACK), (0, 1, 2), (False, True)):
      with self.subTest(car=car, saved=saved, enabled=enabled):
        cp = structs.CarParams(brand="subaru", carFingerprint=car, alternativeExperience=ae.ALLOW_AEB)
        sp = structs.CarParamsSP()
        params = SimpleNamespace(get_bool=lambda key, on=enabled: on and key == "Mads", get=lambda key, mode=saved, **kw: mode)
        set_alternative_experience(cp, sp, params)
        set_car_specific_params(cp, sp, params)
        expected = MadsSteeringModeOnBrake.DISENGAGE if car in WRX_CARS else saved
        self.assertEqual(read_steering_mode_param(cp, sp, params), expected)
        modes = (0, ae.MADS_PAUSE_LATERAL_ON_BRAKE, ae.MADS_DISENGAGE_LATERAL_ON_BRAKE)
        flags = (ae.ENABLE_MADS | modes[expected]) if enabled else 0
        self.assertEqual(cp.alternativeExperience, ae.ALLOW_AEB | flags)

  def test_standby_brake_requires_new_request(self):
    # A saved Remain Active preference must not survive as the effective
    # setting. Even a continuing synthetic lateral grant cannot resume MADS.
    self.assertEqual(self.mads.steering_mode_on_brake, MadsSteeringModeOnBrake.DISENGAGE)
    self.assertTrue(self.mads.main_enabled_toggle)
    self.mads.unified_engagement_mode = False
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 10):
      sample = self.wrx_sample(i, main=i not in (1, 7, 9), brake=i in (3, 4))
      cs, _ = self.ci.update([sample])
      self.assertTrue(cs.canValid)
      self.assertFalse(cs.cruiseState.enabled)
      self.assertEqual(self.step(cs, main_release=i in (2, 8)), i in (2, 8), i)
      self.assertEqual(self.mads.enabled, self.mads.active)
      self.assertFalse(self.sd.enabled)

  def step(self, cs, *, car_ns=None, panda_ns=None, main_release=False):
    # Model car and pedal events in selfdrived order. The Panda status and
    # prior output are synthetic. CP stays passive even for positive tests.
    base = cs.cruiseState.enabled if self.base_grant is None else self.base_grant
    self.panda.controlsAllowed = self.panda.controlsAllowedLongitudinal = base
    now = time.monotonic()
    self.sd.wrx_car_state_ns = time.monotonic_ns() if car_ns is None else car_ns
    self.sd.sm.logMonoTime = {"pandaStates": self.sd.wrx_car_state_ns if panda_ns is None else panda_ns}
    self.sd.sm.recv_time = {"pandaStates": now - self.panda_age, "carControl": now - self.output_age}
    self.sd.events.clear()
    self.sd.events_sp.clear()
    if cs.canValid:
      for event in self.car_events.update(cs, self.sd.CS_prev, structs.CarControl()).names:
        self.sd.events.add(event)
      if cs.brakePressed and (not self.sd.CS_prev.brakePressed or not cs.standstill):
        self.sd.events.add(EventName.pedalPressed)
    if cs.canTimeout:
      self.sd.events.add(EventName.canBusMissing)
    elif not cs.canValid:
      self.sd.events.add(EventName.canError)

    self.mads.update_base_events(cs)
    self.sd.enabled, self.sd.active = self.sd.state_machine.update(self.sd.events)
    if main_release:
      # Policy-only cases begin after a verified pulse and release. The
      # packed switch tests below instead run every sample through the CI.
      self.sd.CS_prev.buttonEvents = [structs.CarState.ButtonEvent(type="mainCruise", pressed=False)]
      self.mads.wrx_main_pulse_ns = self.sd.wrx_car_state_ns - 10_000_000
    self.mads.update(cs)
    if self.mads.enabled_toggle:
      # Explicitly step the event policy only here. Passive update skips it.
      self.mads.enabled, self.mads.active = self.mads.state_machine.update()
    if isinstance(self.sd.sm, WrxMessages):
      # Model the base engagement and the previous steering output separately.
      # A retained policy state does not imply uninterrupted steering.
      active = self.mads.active if self.mads.enabled_toggle else self.sd.active
      self.sd.sm["carControl"].enabled = self.sd.enabled
      self.sd.sm["carControl"].latActive = active and not cs.brakePressed and not cs.steerFaultTemporary and not cs.steerFaultPermanent
    self.sd.CS_prev = cs
    return self.mads.active

  def test_unified_engagement_after_main_cancel_pulse(self):
    # The simultaneous main/cancel is never a start. A subsequent new ACC
    # engagement is a distinct source of engagement when Unified is enabled.
    self.ci.CS.update(self.ci.can_parsers)
    for unified in (True, False):
      self.mads.unified_engagement_mode = unified
      for i in range(1, 10):
        frame = i if unified else i + 9
        sample = self.wrx_sample(frame, main=2 <= i < 9, cancel=i in (2, 7), acc=4 <= i < 7, brake=False)
        cs, _ = self.ci.update([sample])
        self.assertEqual(self.step(cs), unified and 4 <= i < 7, i)
        self.assertEqual(self.sd.enabled, 4 <= i < 7, i)

  def test_acc_drop_and_return_in_one_update(self):
    self.ci.CS.update(self.ci.can_parsers)
    frame = 0
    for drop_during_start in (False, True):
      with self.subTest(drop_during_start=drop_during_start):
        for i in range(1, 12):
          frame += 1
          # The middle sub-sample has no cancel or fault. Only the
          # interrupted ACC status distinguishes this from a steady hold.
          sequence = [4 <= i <= 7 or i == 10]
          if i == (4 if drop_during_start else 5):
            sequence = [True, False, True]
          batch = [self.wrx_sample(frame, main=2 <= i < 11, cancel=i == 2, acc=acc, brake=False) for acc in sequence]
          cs, _ = self.ci.update(batch)
          self.assertTrue(cs.canValid)
          self.assertEqual(self.step(cs), (i == 4 and not drop_during_start) or i == 10)
          self.assertEqual(self.mads.enabled, self.mads.active)

  def test_no_engagement_on_acc_recovery(self):
    # An invalid interval can make ACC appear to drop and rise. The base
    # machine runs first, so checking this in MADS alone would be too late.
    for gap in ("invalid", "timeout", "blocked", "sensor"):
      with self.subTest(gap=gap):
        for i in range(8):
          cs = structs.CarState(canValid=not (i == 2 and gap == "invalid"), canTimeout=i == 2 and gap == "timeout",
                                vehicleSensorsInvalid=i == 2 and gap == "sensor",
                                blockPcmEnable=(i == 2 and gap == "blocked") or i == 7, gearShifter="drive")
          cs.cruiseState.available = True
          cs.cruiseState.enabled = i in (1, 3, 4, 6)
          active = self.step(cs)
          self.assertEqual(self.sd.enabled, i in (1, 6), i)
          self.assertEqual(active, i in (1, 6), i)

  def test_eyesight_request_with_acc_still_engaged(self):
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 10):
      sample = self.wrx_sample(i, main=i >= 2, cancel=i == 2, acc=i >= 4, camera=i in (5, 6), brake=False)
      cs, _ = self.ci.update([sample])
      self.assertEqual(self.step(cs), i == 4, i)
      self.assertEqual(self.sd.enabled, i >= 4, i)
      self.assertEqual(self.sd.events_sp.has(EventNameSP.manualSteeringRequired), i == 5)
      if i == 5:
        alerts = self.sd.events_sp.create_alerts(self.sd.state_machine.current_alert_types)
        self.assertTrue(any(a.alert_type == "manualSteeringRequired/userDisable" for a in alerts))

  def test_wrx_acc_permission_loss(self):
    # A confirmed base grant can span multiple car updates. A denial can
    # arrive on the rising edge itself or during ACC. Neither may retry.
    for mads, at in product((False, True), (4, 8)):
      for loss in ("denied", "missing", "old", "rx", "silent", "invalid", "profile", "experience"):
        with self.subTest(mads=mads, at=at, loss=loss):
          self.setUp()
          self.mads.enabled_toggle = mads
          self.ci.CS.update(self.ci.can_parsers)
          for i in range(1, 14):
            cached = at == 8 and i in (5, 6)
            self.sd.sm.updated["pandaStates"] = not cached
            self.base_grant = not (i == at and loss == "denied")
            self.panda.safetyParam = 1 if i == at and loss == "profile" else self.sd.CP.safetyConfigs[0].safetyParam
            self.panda.alternativeExperience = self.sd.CP.alternativeExperience ^ int(i == at and loss == "experience")
            self.panda.safetyRxChecksInvalid = i == at and loss == "rx"
            self.panda.safetyModel = "silent" if i == at and loss == "silent" else "subaru"
            self.sd.sm["pandaStates"] = [] if i == at and loss == "missing" else [self.panda]
            self.sd.sm.panda_valid = not (i == at and loss == "invalid")
            self.panda_age = 0.16 if i == at and loss == "old" else 0.
            sample = self.wrx_sample(i, main=i >= 2, cancel=i == 2, acc=4 <= i <= 10 or i >= 12, brake=False)
            cs, _ = self.ci.update([sample])
            self.step(cs)
            self.assertEqual(self.sd.active, 4 <= i < at or i >= 12, i)
            self.assertEqual(self.mads.active, mads and self.sd.active, i)
            if i == at:
              self.assertTrue(self.sd.events.has(EventName.controlsMismatch))
              self.assertIn(ET.NO_ENTRY if at == 4 else ET.IMMEDIATE_DISABLE, self.sd.state_machine.current_alert_types)

  def test_set_cannot_start_from_unconfirmed_base_report(self):
    for mads, prior_grant, updated in product((False, True), repeat=3):
      with self.subTest(mads=mads, prior_grant=prior_grant, updated=updated):
        self.setUp()
        self.mads.enabled_toggle = mads
        for i in range(10):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
          cs.cruiseState.available = True
          cs.cruiseState.enabled = 2 <= i < 7 or i >= 8
          stamp = 1_000_000_000 + i * 10_000_000
          self.sd.sm.updated["pandaStates"] = i > 6 or (i == 2 and updated)
          self.base_grant = prior_grant if i <= 6 else cs.cruiseState.enabled
          self.step(cs, car_ns=stamp, panda_ns=stamp if i > 6 else 1_000_000_000)
          self.assertEqual(self.sd.active, i >= 8, i)
          self.assertEqual(self.mads.active, mads and i >= 8, i)
          if i == 2:
            self.assertTrue(self.sd.events.has(EventName.controlsMismatch))

  def test_explicit_steering_disengage_wins_over_entry_and_shift(self):
    # Exercise the event contract independently of vehicle decoding.
    # Ordinary wheel torque is not an explicit disengagement request.
    for mads in (False, True):
      for trigger in ("held", "shift", "braking"):
        with self.subTest(mads=mads, trigger=trigger):
          self.setUp()
          self.mads.enabled_toggle = mads
          self.ci.CS.update(self.ci.can_parsers)
          for i in range(1, 13):
            sample = self.wrx_sample(i, main=i >= 2, cancel=i == 2, acc=4 <= i <= 8 or i >= 11,
                                     brake=trigger == "braking" and 5 <= i <= 7)
            cs, _ = self.ci.update([sample])
            cs.steeringDisengage = 3 <= i <= 6 if trigger == "held" else i == 6
            if trigger == "shift" and 5 <= i <= 7:
              cs.gearShifter = "neutral"
              cs.vEgo = 2.4
            self.step(cs)
            if trigger == "held" or i >= 6:
              self.assertEqual(self.sd.enabled, i >= 11, i)
              self.assertEqual(self.mads.enabled, mads and i >= 11, i)
            elif i == 4:
              self.assertTrue(self.sd.active)
              self.assertEqual(self.mads.active, mads)

  def test_mads_off_requires_fresh_acc_after_wrx_veto(self):
    # Without MADS, controlsd uses the base active bit. A one-frame veto
    # must end fallback steering, even if the car retains speed control.
    self.mads.enabled_toggle = False
    self.ci.CS.update(self.ci.can_parsers)
    frame = 0
    for veto in ("camera", "selection", "cancel"):
      with self.subTest(veto=veto):
        for i in range(1, 12):
          frame += 1
          sample = self.wrx_sample(frame, main=2 <= i <= 10, acc=4 <= i <= 8 or i == 10, brake=False,
                                   cancel=i == 2 or (i == 5 and veto == "cancel"), camera=i == 5 and veto == "camera",
                                   selection=int(i == 5 and veto == "selection"))
          cs, _ = self.ci.update([sample])
          self.assertFalse(self.step(cs), i)
          self.assertEqual(self.sd.active, i in (4, 10), i)
          self.assertEqual(self.sd.enabled, i in (4, 10), i)
          self.assertEqual(self.sd.events_sp.has(EventNameSP.manualSteeringRequired), i == 5, i)
          if i == 5:
            self.assertTrue(cs.cruiseState.enabled)
            self.assertTrue(cs.blockPcmEnable)
            self.assertFalse(self.sd.events.has(EventName.pcmDisable))
            self.assertIn(ET.USER_DISABLE, self.sd.state_machine.current_alert_types)
          if i == 11:
            self.assertTrue(self.sd.events.has(EventName.pcmDisable))

  def test_eyesight_selected_before_acc(self):
    # The camera can be selected before its first request. Clearing the
    # display while it is still requesting must not create a new start.
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 14):
      selection = 1 if i in (3, 4) else 2 if i == 5 else 0
      sample = self.wrx_sample(i, main=i >= 2, cancel=i in (2, 11), acc=4 <= i <= 10 or i == 13,
                               selection=selection, camera=5 <= i <= 8, brake=False)
      cs, _ = self.ci.update([sample])
      self.assertEqual(cs.invalidLkasSetting, 3 <= i <= 5)
      self.assertEqual(cs.stockLkas, 5 <= i <= 8)
      self.assertEqual(self.step(cs), i == 13, i)
      self.assertEqual(self.sd.enabled, i == 13, i)

  def test_eyesight_selection_during_braking(self):
    self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    # Remain Active applies to the brake alone. EyeSight selection ends
    # lateral assistance even if no camera torque or angle request follows.
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 11):
      sample = self.wrx_sample(i, main=i >= 2, cancel=i == 2, acc=i == 4, brake=5 <= i <= 8, selection=int(i == 6))
      cs, _ = self.ci.update([sample])
      self.assertFalse(cs.stockLkas)
      self.assertEqual(self.step(cs), i in (4, 5), i)
      self.assertEqual(self.mads.enabled, i in (4, 5), i)

  def test_eyesight_selection_cleared_within_batch(self):
    self.ci.CS.update(self.ci.can_parsers)
    for i in (1, 2, 3, 4, 6, 7):
      batch = [self.wrx_sample(5, main=True, acc=True, brake=False, selection=1)] if i == 6 else []
      batch.append(self.wrx_sample(i, main=i >= 2, cancel=i == 2, acc=i >= 4, brake=False))
      cs, _ = self.ci.update(batch)
      self.assertEqual(cs.invalidLkasSetting, i == 6)
      self.assertEqual(self.step(cs), i == 4, i)
      self.assertEqual(self.sd.events_sp.has(EventNameSP.manualSteeringRequired), i == 6)

  def test_dashboard_confirmation_never_retries_main(self):
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 10):
      # Main status and display can lag the first cancel indication. A
      # subsequent dashboard fault and recovery must not retrigger MADS.
      dash = {"Cruise_On": 1, "Display_Own_Car": i >= 4, "Cruise_Fault": i == 7}
      cs, _ = self.ci.update([self.wrx_sample(i, main=i >= 3, cancel=2 <= i <= 5, brake=False, dashboard=dash)])
      self.assertEqual(cs.accFaulted, i == 7, i)
      self.assertFalse(self.step(cs), i)
      self.assertFalse(self.sd.enabled)

  def test_unified_brake_after_acc_drops(self):
    # Synthetic extension of the recorded ACC start. A brake press alone
    # follows the selected policy. Cancel during the hold always wins.
    self.ci.CS.update(self.ci.can_parsers)
    frame = 0
    for mode in (MadsSteeringModeOnBrake.REMAIN_ACTIVE, MadsSteeringModeOnBrake.PAUSE, MadsSteeringModeOnBrake.DISENGAGE):
      self.set_brake_mode(mode)
      for cancel in (False, True):
        with self.subTest(mode=mode, cancel=cancel):
          for i in range(1, 12):
            frame += 1
            braking = 6 <= i <= 8
            sample = self.wrx_sample(frame, main=2 <= i <= 10, cancel=i == 2 or (cancel and i == 7), acc=4 <= i <= 5, brake=braking)
            cs, _ = self.ci.update([sample])
            active = self.step(cs)
            self.assertEqual(self.sd.enabled, 4 <= i <= 5, i)
            end = 6 if mode == MadsSteeringModeOnBrake.DISENGAGE else (7 if cancel else 11)
            enabled = 4 <= i < end
            self.assertEqual(self.mads.enabled, enabled, i)
            self.assertEqual(active, enabled and not (mode == MadsSteeringModeOnBrake.PAUSE and braking), i)

  def test_rejected_acc_start_cannot_enable_mads_on_brake(self):
    # The base machine rejects the ACC request. Do not turn that rejection
    # into a lateral-only start when MADS consumes the pedal event.
    self.ci.CS.update(self.ci.can_parsers)
    frame = 0
    for mode in (MadsSteeringModeOnBrake.REMAIN_ACTIVE, MadsSteeringModeOnBrake.PAUSE, MadsSteeringModeOnBrake.DISENGAGE):
      self.set_brake_mode(mode)
      for pedal_start in (3, 4):
        with self.subTest(mode=mode, pedal_start=pedal_start):
          for i in range(1, 11):
            frame += 1
            sample = self.wrx_sample(frame, main=2 <= i <= 9, cancel=i == 2, brake=pedal_start <= i <= 6, acc=i in (4, 9))
            cs, _ = self.ci.update([sample])
            active = self.step(cs)
            if i == 4:
              self.assertIn(ET.NO_ENTRY, self.sd.state_machine.current_alert_types)
              self.assertNotIn(ET.ENABLE, self.sd.state_machine.current_alert_types)
            self.assertEqual(self.sd.enabled, i == 9, i)
            self.assertEqual(active, i == 9, i)
            self.assertEqual(self.mads.enabled, i == 9, i)

  def test_no_new_session_from_main_during_braking(self):
    for mode in (MadsSteeringModeOnBrake.PAUSE, MadsSteeringModeOnBrake.REMAIN_ACTIVE):
      self.set_brake_mode(mode)
      for pressed_at in (1, 2):
        with self.subTest(mode=mode, pressed_at=pressed_at):
          for i in range(11):
            cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=pressed_at <= i <= 4)
            cs.cruiseState.available = 2 <= i <= 6 or 8 <= i < 10
            self.assertEqual(self.step(cs, main_release=i in (2, 8)), 8 <= i < 10, i)
            self.assertEqual(self.mads.enabled, 8 <= i < 10, i)

  def test_shared_switch_outcomes(self):
    # The pulse can precede the actual state change by one counter.
    # Only the matched main-on release reports a mainCruise event.
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 16):
      sample = self.wrx_sample(i, main=4 <= i < 13, brake=False, acc=7 <= i < 9,
                               cancel=i in (3, 4, 5, 8, 9, 10, 13, 14))
      cs, _ = self.ci.update([sample])
      expected = {4: CruiseOutcome.MAIN_ON, 6: CruiseOutcome.MAIN_ON_RELEASE, 9: CruiseOutcome.ACC_TO_STANDBY, 13: CruiseOutcome.MAIN_OFF}
      self.assertEqual(self.ci.wrx_switch.outcome, expected.get(i, CruiseOutcome.NONE), i)
      self.assertEqual([(str(b.type), b.pressed) for b in cs.buttonEvents], [("mainCruise", False)] if i == 6 else [])
      if i in expected:
        self.assertEqual(cs.blockPcmEnable, i != 6)
      self.assertEqual(self.step(cs), i == 7, i)

  def test_paired_main_release_requires_next_clean_sample(self):
    for interruption in (None, "unpaired", "missing_release", "stale", "repeat", "denial", "base", "toggle", "brake", "cancel", "fault"):
      with self.subTest(interruption=interruption):
        self.setUp()
        self.ci.CS.update(self.ci.can_parsers)
        for i in range(1, 11):
          # The first pulse turns main on and releases at 4. A later
          # cancel with main still high cannot supply a second request.
          cancel = (interruption != "unpaired" and i in (2, 3)) or i == 7 or (i == 5 and interruption == "cancel")
          sample = self.wrx_sample(i, main=i >= 2, cancel=cancel, brake=i == 5 and interruption == "brake")
          cs, _ = self.ci.update([sample])
          if i == 4 and interruption == "missing_release":
            cs.buttonEvents = []
          if i == 3 and interruption == "fault":
            cs.steerFaultTemporary = True
          self.mads.main_enabled_toggle = not (i == 3 and interruption == "toggle")
          self.panda.controlsAllowedLateral = not (i == 5 and interruption == "denial")
          self.base_grant = i == 5 and interruption == "base"
          stamp = i * 50_000_000
          if i == 5:
            if interruption == "stale":
              stamp += 150_000_000
            elif interruption == "repeat":
              stamp -= 50_000_000
          self.assertEqual(self.step(cs, car_ns=stamp), interruption is None and i in (5, 6), i)
          self.assertFalse(self.sd.enabled)
          self.assertEqual(self.sd.events_sp.has(EventNameSP.lkasEnable), interruption is None and i == 5)

  def test_paired_main_passive_no_output(self):
    # Exercise the actual passive update, without the synthetic transition
    # used by step(). Neither a paired release nor a cancel grants steering.
    self.sd.CP.safetyConfigs = [structs.CarParams.SafetyConfig(safetyModel="noOutput")]
    self.panda.safetyModel = "noOutput"
    self.panda.safetyParam = 0
    self.panda.controlsAllowedLateral = False
    self.ci.CS.update(self.ci.can_parsers)
    for i in range(1, 9):
      cs, _ = self.ci.update([self.wrx_sample(i, main=i >= 2, brake=False, cancel=i in (2, 3, 6))])
      self.assertEqual(bool(cs.buttonEvents), i == 4)
      self.sd.wrx_car_state_ns = i * 50_000_000
      self.sd.sm.logMonoTime = {"pandaStates": self.sd.wrx_car_state_ns}
      self.sd.events_sp.clear()
      self.mads.update(cs)
      self.assertFalse(self.mads.enabled or self.mads.active or self.mads.wrx_main_request_ns)
      self.assertFalse(self.sd.events_sp.names)
      self.sd.CS_prev = cs

  def test_conflicting_angle_requires_a_new_request(self):
    # Each simulated episode starts outside the nominal angle envelope.
    # Straightening, deceleration and pedal release must not retry a start.
    for source in ("main", "unified", "base"):
      for sign in (-1, 1):
        with self.subTest(source=source, sign=sign):
          self.setUp()
          self.mads.enabled_toggle = source != "base"
          for i in range(10):
            cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=20. if i <= 4 else 12.,
                                  steeringAngleDeg=sign * 25. if i <= 2 else 0., brakePressed=i == 4)
            cs.cruiseState.available = 2 <= i <= 5 or 7 <= i <= 8
            cs.cruiseState.enabled = source != "main" and cs.cruiseState.available
            lateral = self.step(cs, main_release=source == "main" and i in (2, 7))
            self.assertEqual(lateral, source != "base" and i in (7, 8), i)
            if source == "base":
              self.assertEqual(self.sd.active, i in (7, 8), i)
            if i == 2 and source != "main":
              self.assertTrue(cs.cruiseState.enabled)
              self.assertTrue(self.sd.events_sp.has(EventNameSP.manualSteeringRequired))
              self.assertIn(ET.USER_DISABLE, self.sd.state_machine.current_alert_types)

  def test_wrx_driver_input_at_steering_entry(self):
    # Contact during an existing session is distinct from starting or
    # resuming steering against driver input. No retry just on release.
    for source, direction in product(("main", "base", "unified", "pause", "held", "continuous", "shift", "in_gear"), (-1, 1)):
      with self.subTest(source=source, direction=direction):
        self.setUp()
        self.ci.CS.update(self.ci.can_parsers)
        self.mads.enabled_toggle = source != "base"
        if source in ("pause", "held"):
          self.set_brake_mode(MadsSteeringModeOnBrake.PAUSE)
        for i in range(1, 12):
          acc = source in ("base", "unified") and (4 <= i < 8 or i == 10)
          main = (2 if source != "main" else 4) <= i < 8 or i == 10
          braking = (source == "pause" and i == 3) or (source == "held" and 3 <= i <= 5)
          sample = self.wrx_sample(i, main=main, acc=acc, cancel=source in ("base", "unified") and i == 2,
                                   brake=braking, torque=direction * 81 if i == 4 else 0)
          cs, _ = self.ci.update([sample])
          self.assertTrue(cs.canValid)
          self.assertEqual(cs.steeringPressed, i == 4)
          self.assertFalse(cs.steeringDisengage)
          if source in ("shift", "in_gear"):
            # Keep the packed torque samples and model a low-speed gear pause.
            cs.vEgo = 2.
            if i == 3 or (source == "shift" and 4 <= i <= 5):
              cs.gearShifter = structs.CarState.GearShifter.neutral
          self.step(cs, main_release=source not in ("base", "unified") and i in (4 if source == "main" else 2, 10))
          active = self.sd.active if source == "base" else self.mads.active
          expected = ((source in ("pause", "in_gear") and i == 2) or (source in ("held", "shift") and i in (2, 6, 7)) or
                      (source == "continuous" and 2 <= i < 8))
          self.assertEqual(active, expected or i == 10, i)
          if i == 4 and acc:
            self.assertTrue(self.sd.events_sp.has(EventNameSP.manualSteeringRequired))

  def test_angle_entry_check_does_not_end_active_steering(self):
    for i in range(8):
      cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=13. if i < 4 else 13.5, steeringAngleDeg=46.75)
      cs.cruiseState.available = 2 <= i <= 6
      self.assertEqual(self.step(cs, main_release=i == 2), 2 <= i <= 6, i)

  def test_angle_recheck_after_output_interruption(self):
    # controlsd can suspend steering while the engagement state stays active.
    # Recovery outside the entry envelope must require another engagement.
    for mads in (True, False):
      for cause in ("eps", "output", "stale"):
        with self.subTest(mads=mads, cause=cause):
          self.setUp()
          self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
          self.mads.enabled_toggle = mads
          for i in range(10):
            cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=13.14 if i in (3, 4) else 13.13,
                                  steeringAngleDeg=46.75, brakePressed=mads and 3 <= i <= 5,
                                  steerFaultTemporary=cause == "eps" and i == 3)
            cs.cruiseState.available = 2 <= i <= 6 or i == 8
            cs.cruiseState.enabled = not mads and cs.cruiseState.available
            if cause == "output" and i == 4:
              self.sd.sm["carControl"].latActive = False
            self.output_age = 0.16 if i == 4 and cause == "stale" else 0.
            self.step(cs, main_release=mads and i in (2, 8))
            self.assertEqual(self.mads.active if mads else self.sd.active, i in (2, 3, 8), i)
            if i == 4 and not mads:
              self.assertTrue(self.sd.events_sp.has(EventNameSP.manualSteeringRequired))

  def test_no_transfer_from_acc_without_lateral_permission(self):
    # ACC permission alone cannot retain the steering session. A subsequent
    # positive report or pedal release is not a new engagement request.
    for failure in ("denied", "missing", "silent", "stale", "late", "cached", "rx"):
      with self.subTest(failure=failure):
        self.setUp()
        self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
        self.ci.CS.update(self.ci.can_parsers)
        loss = 8 if failure == "late" else 5
        for i in range(1, 13):
          self.panda.safetyRxChecksInvalid = i == loss and failure == "rx"
          self.panda_age = 0.16 if i == loss and failure == "cached" else 0.
          self.panda.controlsAllowedLateral = i != loss or failure not in ("denied", "late")
          self.panda.safetyModel = "silent" if i == loss and failure == "silent" else "subaru"
          self.sd.sm["pandaStates"] = [] if i == loss and failure == "missing" else [self.panda]
          self.sd.sm.panda_valid = i != loss or failure != "stale"
          sample = self.wrx_sample(i, main=i >= 2, cancel=i == 2, acc=i in (4, 11), brake=5 <= i <= 7)
          cs, _ = self.ci.update([sample])
          self.assertEqual(self.step(cs), 4 <= i < loss or i >= 11, i)
          if i == loss:
            self.assertTrue(self.sd.events_sp.has(EventNameSP.controlsMismatchLateral))
            self.assertIn(ET.IMMEDIATE_DISABLE, self.sd.state_machine.current_alert_types)

  def test_independent_permission_on_main_and_during_standby(self):
    modes = (MadsSteeringModeOnBrake.REMAIN_ACTIVE, MadsSteeringModeOnBrake.PAUSE, MadsSteeringModeOnBrake.DISENGAGE)
    for mode, loss, failure in product(modes, (2, 4), ("denied", "missing", "silent", "invalid", "expired", "rx", "profile", "experience")):
      with self.subTest(mode=mode, loss=loss, failure=failure):
        self.setUp()
        self.set_brake_mode(mode)
        profile = self.ci.CP.safetyConfigs[0].safetyParam
        for i in range(10):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
          cs.cruiseState.available = 2 <= i <= 5 or i == 8
          self.panda.controlsAllowedLateral = i != loss or failure != "denied"
          self.panda.safetyModel = "silent" if i == loss and failure == "silent" else "subaru"
          self.panda.safetyParam = 1 if i == loss and failure == "profile" else profile
          self.panda.alternativeExperience = self.ci.CP.alternativeExperience ^ int(i == loss and failure == "experience")
          self.panda.safetyRxChecksInvalid = i == loss and failure == "rx"
          self.sd.sm["pandaStates"] = [] if i == loss and failure == "missing" else [self.panda]
          self.sd.sm.panda_valid = i != loss or failure != "invalid"
          self.panda_age = 0.16 if i == loss and failure == "expired" else 0.
          self.assertEqual(self.step(cs, main_release=i in (2, 8)), 2 <= i < loss or i == 8, i)
          self.assertFalse(self.sd.enabled)
          if i == loss:
            self.assertTrue(self.sd.events_sp.has(EventNameSP.controlsMismatchLateral))

  def test_standby_brake_pause_needs_permission_to_resume(self):
    for regranted in (False, True):
      with self.subTest(regranted=regranted):
        self.setUp()
        self.set_brake_mode(MadsSteeringModeOnBrake.PAUSE)
        for i in range(10):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=3 <= i <= 5)
          cs.cruiseState.available = 2 <= i <= 7
          self.panda.controlsAllowedLateral = i < 3 or i >= (6 if regranted else 7)
          self.assertEqual(self.step(cs, main_release=i == 2), i == 2 or (regranted and i in (6, 7)), i)
          self.assertEqual(self.mads.enabled, 2 <= i <= 5 or (regranted and i in (6, 7)), i)
          self.assertFalse(self.sd.enabled)

  def test_base_grant_cannot_authorize_standby(self):
    # The C4 health packet reports lateral as the union of base and
    # independent permissions. A base-only grant sets all three fields.
    for transition, report in product(("main", "transfer", "resume"), ("base", "cached_base", "cached_lateral", "queued_lateral")):
      with self.subTest(transition=transition, report=report):
        self.setUp()
        self.set_brake_mode(MadsSteeringModeOnBrake.PAUSE if transition == "resume" else MadsSteeringModeOnBrake.REMAIN_ACTIVE)
        self.mads.unified_engagement_mode = transition == "transfer"
        for i in range(9):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=transition == "resume" and i in (3, 4))
          cs.cruiseState.available = i >= (5 if transition == "main" else 2)
          cs.cruiseState.enabled = transition == "transfer" and 2 <= i < 5
          self.base_grant = cs.cruiseState.enabled or (i == 5 and report in ("base", "cached_base"))
          self.sd.sm.updated["pandaStates"] = i != 5 or report in ("base", "queued_lateral")
          self.panda_age = 0.08 if not self.sd.sm.updated["pandaStates"] else 0.
          stamp = 1_000_000_000 + i * 10_000_000
          # A queued report precedes the actual transition by one ns.
          # The synthetic main release occurs one car update earlier.
          edge = stamp - (10_000_000 if transition == "main" else 0)
          active = self.step(cs, main_release=i == (5 if transition == "main" else 2), car_ns=stamp,
                             panda_ns=edge - 1 if i == 5 and report == "queued_lateral" else stamp)
          self.assertEqual(active, cs.cruiseState.enabled or (transition == "resume" and i == 2), i)
          self.assertEqual(self.sd.enabled, cs.cruiseState.enabled, i)
          if i == 5:
            self.assertTrue(self.sd.events_sp.has(EventNameSP.controlsMismatchLateral))

  def test_report_between_paired_release_and_next_car_update(self):
    # The report must be new and dated at or after the observed release.
    # Exercise both sides of the cutoff using the actual packed switch.
    for offset in (-1, 0, 858_000, 9_999_999):
      with self.subTest(offset=offset):
        self.setUp()
        self.ci.CS.update(self.ci.can_parsers)
        for i in range(1, 6):
          cs, _ = self.ci.update([self.wrx_sample(i, main=i >= 2, brake=False, cancel=i in (2, 3))])
          stamp = i * 10_000_000
          self.panda.controlsAllowedLateral = i == 5
          active = self.step(cs, car_ns=stamp, panda_ns=40_000_000 + offset if i == 5 else stamp)
          self.assertEqual(active, i == 5 and offset >= 0)

  def test_panda_report_during_release_waits_for_next_update(self):
    # On the recorded timing, the report precedes publication of the
    # release by 1.039 ms. A cached positive cannot enable the car.
    for result in ("allow", "deny", "cancel", "timeout"):
      with self.subTest(result=result):
        self.setUp()
        self.ci.CS.update(self.ci.can_parsers)
        for i in range(1, 16):
          cs, _ = self.ci.update([self.wrx_sample(i, main=i >= 2, brake=False, cancel=i in (2, 3) or (i == 7 and result == "cancel"))])
          stamp = i * 10_000_000
          cached = 4 <= i < 14
          report = 40_000_000 - 1_039_000 if cached else stamp
          self.sd.sm.updated["pandaStates"] = i <= 4 or not cached
          self.panda.controlsAllowedLateral = i >= 4 and not (i == 14 and result == "deny")
          if result == "timeout" and i >= 14:
            stamp += 160_000_000
            report += 160_000_000
          active = self.step(cs, car_ns=stamp, panda_ns=report)
          self.assertEqual(active, i >= 14 and result == "allow", i)

  def test_standby_first_report(self):
    # A synthetic, unambiguous edge with the 20-51 ms health delays seen
    # in the logs. The shared cancel pulse is tested separately below.
    for delay, interruption in product((20_300, 29_800, 50_500), (
      None, "deny", "old_positive", "unavailable", "base", "steering", "cancel", "camera", "brake", "gear", "can", "timeout", "toggle",
      "silent", "angle", "main_off", "acc", "fault",
    )):
      with self.subTest(delay=delay, interruption=interruption):
        self.setUp()
        self.mads.unified_engagement_mode = False
        edge = 1_000_000_000
        report = edge + delay * 1000
        for i in range(13):
          t = edge + (i - 2) * 10_000_000
          grant = t >= report
          new = report <= t < report + 10_000_000
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
          cs.cruiseState.available = i >= 2
          if i == 3:
            cs.steeringPressed = interruption == "steering"
            cs.blockPcmEnable = interruption == "cancel"
            cs.stockLkas = interruption == "camera"
            cs.brakePressed = interruption == "brake"
            cs.gearShifter = "neutral" if interruption == "gear" else "drive"
            cs.canValid = interruption != "can"
            cs.steeringAngleDeg = 170. if interruption == "angle" else 0.
            cs.steerFaultTemporary = interruption == "fault"
            if interruption == "silent":
              t = 0
          if interruption == "main_off" and i >= 3:
            cs.cruiseState.available = False
          cs.cruiseState.enabled = interruption == "acc" and 3 <= i < 9
          self.mads.main_enabled_toggle = not (i == 3 and interruption == "toggle")
          self.sd.sm.updated["pandaStates"] = i < 2 or new or (i == 2 and interruption == "old_positive") or i == 11
          self.panda.controlsAllowedLateral = (grant and not (new and interruption == "deny")) or (i == 2 and interruption == "old_positive")
          self.base_grant = (new and interruption == "base") or cs.cruiseState.enabled
          self.sd.sm.panda_valid = not (i == 3 and interruption == "unavailable")
          stamp = report if grant else edge - 15_000_000  # 5 ms before the simulated release
          if interruption == "timeout" and i >= 3:
            t += 160_000_000
            stamp += 160_000_000
          self.assertEqual(self.step(cs, main_release=i == 2, car_ns=t, panda_ns=stamp), grant and interruption is None, i)
          # A SET during the pending main switch interrupts the request.
          # The test supplies no current base report on that SET edge.
          self.assertFalse(self.sd.enabled)
          if not grant and interruption is None:
            self.assertFalse(self.mads.enabled)
            self.assertFalse(self.sd.events_sp.has(EventNameSP.controlsMismatchLateral))

  def test_standby_to_acc_requires_current_permission(self):
    # Before ACC starts a lateral-only status is normal. It cannot
    # establish that the new ACC session has base permission.
    for report in ("cached", "queued", "cached_base", "current"):
      with self.subTest(report=report):
        self.setUp()
        self.mads.unified_engagement_mode = False
        for i in range(10):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
          cs.cruiseState.available = i >= 2
          cs.cruiseState.enabled = i >= 5
          self.base_grant = i > 5 or (i == 5 and report != "cached")
          self.sd.sm.updated["pandaStates"] = i != 5 or report in ("current", "queued")
          stamp = 1_000_000_000 + i * 10_000_000
          old = i == 5 and report != "current"
          self.panda_age = 0.03 if old else 0.
          active = self.step(cs, main_release=i == 2, car_ns=stamp, panda_ns=stamp - 30_000_000 if old else stamp)
          self.assertEqual(active, 2 <= i < 5 or (i >= 5 and report == "current"), i)
          if i == 5:
            self.assertEqual(self.sd.events.has(EventName.controlsMismatch), old)
            self.assertEqual(self.sd.enabled, not old)

  def test_standby_to_acc_and_back(self):
    self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    # A healthy report can span multiple car updates while in standby.
    # Joining and leaving ACC do not themselves toggle cruise main.
    self.mads.unified_engagement_mode = False
    for i in range(14):
      cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=9 <= i < 12)
      cs.cruiseState.available = 2 <= i < 11
      cs.cruiseState.enabled = 5 <= i < 9
      self.sd.sm.updated["pandaStates"] = i in (0, 2, 5, 9, 12)
      self.panda_age = 0. if self.sd.sm.updated["pandaStates"] else 0.03
      self.assertEqual(self.step(cs, main_release=i == 2), cs.cruiseState.available, i)
      self.assertEqual(self.sd.enabled, cs.cruiseState.enabled, i)
      self.assertFalse(self.sd.events_sp.has(EventNameSP.controlsMismatchLateral))

  def test_permission_loss_during_shift_cannot_resume(self):
    # A gear pause keeps the same session. A negative report while paused
    # must preempt a silent resume, even when the pedal stays down.
    for braking in (False, True):
      with self.subTest(braking=braking):
        self.setUp()
        self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
        for i in range(12):
          cs = structs.CarState(canValid=True, gearShifter="neutral" if 5 <= i <= 7 else "drive",
                                vEgo=2.4, brakePressed=braking and 5 <= i <= 8)
          cs.cruiseState.available = i >= 2
          cs.cruiseState.enabled = i in (3, 4)
          self.panda.controlsAllowedLateral = i != 6
          self.assertEqual(self.step(cs, main_release=i == 2), 2 <= i <= 4, i)
          self.assertEqual(self.mads.enabled, 2 <= i <= 5, i)
          if i == 6:
            self.assertTrue(self.sd.events_sp.has(EventNameSP.controlsMismatchLateral))

  def test_angle_conflict_at_pause_release(self):
    self.set_brake_mode(MadsSteeringModeOnBrake.PAUSE)
    for i in range(11):
      cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=20., brakePressed=i in (3, 4), steeringAngleDeg=25. if i == 5 else 0.)
      cs.cruiseState.available = 2 <= i <= 7 or i == 9
      self.assertEqual(self.step(cs, main_release=i in (2, 9)), i in (2, 9), i)
      self.assertEqual(self.mads.enabled, i in (2, 3, 4, 9), i)

  def test_reverse_or_fault_during_pause_needs_fresh_engagement(self):
    self.set_brake_mode(MadsSteeringModeOnBrake.PAUSE)
    for reverse in (True, False):
      for i in range(7):
        cs = structs.CarState(canValid=True, gearShifter="reverse" if reverse and i == 3 else "drive", vEgo=1.,
                              brakePressed=2 <= i <= 4, steerFaultPermanent=not reverse and i == 3)
        cs.cruiseState.available = 1 <= i < 6
        self.assertEqual(self.step(cs, main_release=i == 1), i == 1, i)
        self.assertEqual(self.mads.enabled, i in (1, 2), i)
        if i == 3 and not reverse:
          alerts = self.sd.events.create_alerts(self.sd.state_machine.current_alert_types)
          self.assertTrue(any(a.alert_type == "steerUnavailable/immediateDisable" for a in alerts))

  def test_lateral_mismatch_cannot_become_a_brake_pause(self):
    # Use a simulated negative Panda report. At the mismatch threshold,
    # a simultaneous pause must neither hide the alert nor allow a resume.
    self.set_brake_mode(MadsSteeringModeOnBrake.PAUSE)
    for i in range(6):
      cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=i == 3)
      cs.cruiseState.available = i >= 1
      if i == 3:
        self.mads.lateral_mismatch_counter = 199
        self.panda.controlsAllowedLateral = False
      self.assertEqual(self.step(cs, main_release=i == 1), 1 <= i < 3, i)
      self.assertEqual(self.mads.enabled, 1 <= i < 3, i)
      if i == 3:
        self.assertTrue(self.sd.events_sp.has(EventNameSP.controlsMismatchLateral))
        self.assertIn(ET.IMMEDIATE_DISABLE, self.sd.state_machine.current_alert_types)

  def test_passive_update_does_not_actuate(self):
    # Even an idealized main edge must leave the passive production update inactive.
    self.sd.CP.safetyConfigs = [structs.CarParams.SafetyConfig(safetyModel="noOutput")]
    self.assertFalse(self.mads.wrx_panda_valid())
    self.panda.safetyModel = "noOutput"
    self.panda.safetyParam = 0
    self.assertFalse(self.mads.wrx_panda_valid())
    cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
    cs.cruiseState.available = True
    self.mads.update(cs)
    self.assertFalse(self.mads.enabled)
    self.assertFalse(self.mads.active)
    cc = structs.CarControl(enabled=True, latActive=True)
    _, sends = self.ci.apply(cc.as_reader(), structs.CarControlSP(), 0)
    self.assertFalse(sends)

  def test_synthetic_main_without_acc(self):
    self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    # Hypothetical known forward gear and an unambiguous main edge. Neither is inferred from WRX logs.
    for stop in ("main_off", "camera_veto", "after_brake_release"):
      with self.subTest(stop=stop):
        end = 50 if stop == "after_brake_release" else 35
        for frame in range(60):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=10 <= frame < 45)
          cs.cruiseState.available = frame >= 2 and (frame < end or stop == "camera_veto")
          cs.blockPcmEnable = frame == end and stop == "camera_veto"
          self.assertFalse(cs.cruiseState.enabled)
          self.assertEqual(self.step(cs, main_release=frame == 2), 2 <= frame < end, frame)

  def test_main_off_during_braking_cannot_resume_on_gear_change(self):
    self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    # Main can drop without a separate cancel event. A simultaneous low-speed
    # gear change must not convert that disengagement to a resumable pause.
    self.assertFalse(self.step(structs.CarState(canValid=True, gearShifter="drive")))
    for gear in ("neutral", "unknown", "reverse"):
      with self.subTest(gear=gear):
        for frame in range(7):
          cs = structs.CarState(canValid=True, gearShifter=gear if frame in (2, 3) else "drive", vEgo=1., brakePressed=1 <= frame <= 4)
          cs.cruiseState.available = frame < 2
          self.assertEqual(self.step(cs, main_release=frame == 0), frame < 2, frame)
          self.assertEqual(self.mads.enabled, frame < 2, frame)

  def test_brake_modes_without_acc(self):
    self.assertFalse(self.step(structs.CarState(canValid=True, gearShifter="drive")))
    for mode, expected in (
      (MadsSteeringModeOnBrake.REMAIN_ACTIVE, [True, True, True, True, False]),
      (MadsSteeringModeOnBrake.PAUSE, [True, False, False, True, False]),
      (MadsSteeringModeOnBrake.DISENGAGE, [True, False, False, False, False]),
    ):
      with self.subTest(mode=mode):
        self.set_brake_mode(mode)
        states = []
        for i in range(5):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., brakePressed=i in (1, 2))
          cs.cruiseState.available = i != 4
          states.append(self.step(cs, main_release=i == 0))
        self.assertEqual(states, expected)

  def wrx_sample(self, frame, *, main, brake, acc=False, cancel=False, camera=False, selection=0, dashboard=None, torque=0):
    values = {
      (CanBus.main, "Throttle"): {"Engine_RPM": 1800},
      (CanBus.main, "Steering_Torque"): {"Steer_Torque_Sensor": torque},
      (CanBus.alt, "Cruise_Status"): {"WRX_Gear_Indicator": 3},
      (CanBus.alt, "WRX_Direction"): {f"State_{i}": 1 for i in range(1, 5)},
      (CanBus.alt, "WRX_Cruise_Status"): {"Cruise_On": main, "Cruise_Cancel": cancel},
      (CanBus.alt, "ES_Status"): {"Cruise_Activated": acc},
      (CanBus.alt, "ES_Distance"): {"Cruise_Cancel": cancel},
      (CanBus.alt, "Brake_Status"): {"Brake": brake},
      (CanBus.alt, "Wheel_Speeds"): dict.fromkeys(("FL", "FR", "RL", "RR"), 40),
      (CanBus.camera, "ES_DashStatus"): {"Cruise_On": 1, "Display_Own_Car": 1} if dashboard is None else dashboard,
      (CanBus.camera, "ES_LKAS_State"): {"LKAS_Dash_State": selection},
      (CanBus.camera, "ES_LKAS_ANGLE"): {"LKAS_Request": camera},
    }
    frames = [self.pack(msg.name, parser.bus, values.get((parser.bus, msg.name), {}))
              for parser in self.ci.can_parsers.values() for msg in parser.message_states.values()]
    return frame * 50_000_000, frames

  def test_decoded_main_off_while_braking(self):
    self.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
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
      self.assertEqual(self.step(cs, main_release=i == 3), 3 <= i <= 5, i)
      self.assertEqual(self.mads.enabled, 3 <= i <= 5, i)

  def test_disengage_brake_wins_over_other_inputs(self):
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
          self.assertEqual(self.step(cs, main_release=frame == 2), 2 <= frame < brake_frame, frame)
          self.assertEqual(self.mads.enabled, 2 <= frame < brake_frame, frame)

  def test_batched_brake_disengagement(self):
    self.ci.CS.update(self.ci.can_parsers)
    for i in (1, 2, 3, 5, 6):
      batch = [self.wrx_sample(4, main=True, brake=True)] if i == 5 else []
      batch.append(self.wrx_sample(i, main=i >= 3, brake=False))
      cs, _ = self.ci.update(batch)
      self.assertTrue(cs.canValid)
      self.assertEqual(cs.brakePressed, i == 5)
      self.assertEqual(self.step(cs, main_release=i == 3), i == 3)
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

  def test_stale_gear_or_steering_input_is_not_a_shift(self):
    # Missing direction or steering data can precede a whole-bus timeout.
    # The stock ACC state may stay high throughout the gap and recovery.
    self.ci.CS.update(self.ci.can_parsers)
    frame = 0
    for address in (0x3ac, 0x40, 0x241, 0x13a, 0x11a, 0x119, 0x22d):
      with self.subTest(address=hex(address)):
        for i in range(1, 24):
          frame += 1
          _, frames = self.wrx_sample(i, main=2 <= i < 23, cancel=i == 2, acc=4 <= i < 23, brake=False)
          if 8 <= i <= 16:
            frames = [msg for msg in frames if msg[0] != address]
          cs, _ = self.ci.update([(frame * 20_000_000, frames)])
          if i == 15:
            self.assertTrue(cs.canValid)
          self.assertEqual(cs.vehicleSensorsInvalid, 15 <= i <= 16, i)
          self.assertEqual(self.step(cs), 4 <= i < 15, i)
          self.assertEqual(self.sd.enabled, 4 <= i < 15, i)

  def test_stale_brake_and_recovery(self):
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
      self.assertEqual(self.step(cs, main_release=i == 76), 76 <= i < 87, i)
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
          self.assertEqual(self.step(cs, main_release=i == 3), 3 <= i < 7, i)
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
