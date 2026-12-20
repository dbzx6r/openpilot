"""Offline 2024 manual WRX tests. No socket, device, persistent setting or vehicle output."""
import time
import unittest
from types import SimpleNamespace
from typing import cast
from unittest.mock import MagicMock, patch

from opendbc.car import structs
from opendbc.safety.tests.libsafety import libsafety_py as ls
from opendbc.safety.tests.test_wrx_candidate import candidate_interface, configure_safety
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake as Mode, set_alternative_experience
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.mads.tests import test_wrx_mads
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

Event = log.OnroadEvent.EventName


class TestWrxCandidate(unittest.TestCase):
  def start(self, *, mads=True, mode=Mode.REMAIN_ACTIVE, unified=True):
    self.samples = test_wrx_mads.TestWrxMads()
    self.samples.setUp()
    self.ci = self.samples.ci = candidate_interface(mads=mads, brake_mode=mode)
    self.ci.CS.update(self.ci.can_parsers)
    sd = self.sd = self.samples.sd
    sd.CP, sd.CP_SP = self.ci.CP, self.ci.CP_SP
    self.car_events = CarEvents(sd.CP)
    flags = {"Mads": mads, "MadsMainCruiseAllowed": True, "MadsUnifiedEngagementMode": unified}
    sd.params = SimpleNamespace(get_bool=lambda k: flags.get(k, False), get=lambda k, **kw: mode)
    expected = sd.CP.alternativeExperience
    sd.CP.alternativeExperience = 0
    set_alternative_experience(sd.CP, sd.CP_SP, cast(Params, sd.params))
    self.assertEqual(sd.CP.alternativeExperience, expected)
    self.assertFalse(sd.CP.passive or sd.CP.dashcamOnly or sd.CP.openpilotLongitudinalControl)
    self.assertTrue(sd.CP_SP.pcmCruiseSpeed)
    with patch("openpilot.sunnypilot.mads.mads.Params", return_value=sd.params):
      sd.mads = ModularAssistiveDrivingSystem(sd)
    self.assertTrue(sd.mads.wrx_candidate)
    self.assertEqual(sd.mads.steering_mode_on_brake, mode)
    self.panda = self.samples.panda
    self.panda.safetyParam = sd.CP.safetyConfigs[0].safetyParam
    self.panda.alternativeExperience = sd.CP.alternativeExperience
    self.ctrl = ControlsExt.__new__(ControlsExt)
    self.ctrl.CP = sd.CP
    self.blinker = self.ctrl.blinker_pause_lateral = MagicMock()
    self.blinker.update.return_value = False
    sd.sm.logMonoTime = {"pandaStates": 0}
    self.awaiting = False
    self.lib = None
    self.staged: bytes | None = None
    self.camera: bytes | None = None
    self.forwarded: bytes | None = None
    self.replaced = False

  def application(self, cs, stamp, report, extra=None):
    # Same order as SelfdriveD.step. The existing passive fixture steps
    # MADS separately. Here the real update runs the machine exactly once.
    sd, sm = self.sd, self.sd.sm
    sd.wrx_car_state_ns = sd.wrx_panda_now_ns = stamp
    sm.updated["pandaStates"] = report is not None
    if report is not None:
      sm.logMonoTime["pandaStates"] = report
    sm.recv_time = {"pandaStates": time.monotonic() - (stamp - sm.logMonoTime["pandaStates"]) * 1e-9, "carControl": time.monotonic()}
    sd.events.clear()
    sd.events_sp.clear()
    if cs.canValid:
      for event in self.car_events.update(cs, sd.CS_prev, sm["carControl"]).names:
        sd.events.add(event)
    else:
      sd.events.add(Event.canError)
    if cs.brakePressed:
      sd.events.add(Event.pedalPressed)
    if extra is not None:
      sd.events.add(extra)
    sd.mads.update_base_events(cs)
    sd.enabled, sd.active = sd.state_machine.update(sd.events)
    sd.mads.update(cs)
    sd.CS_prev = cs
    sm["selfdriveState"] = sd
    sm["selfdriveStateSP"] = SimpleNamespace(mads=SimpleNamespace(active=sd.mads.active, available=sd.mads.enabled_toggle))
    sm["carState"] = cs
    cc = structs.CarControl(enabled=sd.enabled, latActive=self.ctrl.get_lat_active(sm))
    cc.cruiseControl.cancel = cs.cruiseState.enabled and not cc.enabled
    cc.actuators.steeringAngleDeg = 1.
    sm["carControl"] = cc
    return cc

  def test_delayed_set_and_cancel(self):
    # Inject timed health messages to test app denial paths separately
    # from controller and C hook acceptance below.
    for mads in (False, True):
      for failure in (None, "timeout", "deny", "heartbeat", "cancel", "driver", "can", "dm", "wrongProfile", "queued"):
        with self.subTest(mads=mads, failure=failure):
          self.start(mads=mads)
          for i in range(35):
            stamp = (100 + i) * 10_000_000
            cs = structs.CarState(canValid=not (i == 6 and failure == "can"), gearShifter="drive", vEgo=12.)
            cs.cruiseState.available = True
            cs.cruiseState.enabled = 3 <= i < 23
            cs.blockPcmEnable = i == 6 and failure == "cancel"
            cs.steeringPressed = i == 6 and failure == "driver"
            report = None
            if i % 10 == 0 and not (i == 10 and failure == "timeout"):
              report = stamp - (80_000_000 if i == 10 and failure == "queued" else 0)
              self.panda.heartbeatLost = i == 10 and failure == "heartbeat"
              self.panda.safetyParam = self.ci.CP.safetyConfigs[0].safetyParam ^ int(i == 10 and failure == "wrongProfile")
              base = cs.cruiseState.enabled and not (i == 10 and failure == "deny")
              self.panda.controlsAllowed = self.panda.controlsAllowedLongitudinal = base
              self.panda.controlsAllowedLateral = base or (i >= 30 and mads)
            cc = self.application(cs, stamp, report, Event.tooDistracted if i == 6 and failure == "dm" else None)
            self.assertEqual(cc.enabled, failure is None and 10 <= i < 23, i)
            self.assertEqual(cc.latActive, cc.enabled or (failure is None and mads and i >= 30), i)
            self.assertEqual(cc.latActive, self.sd.mads.active if mads else self.sd.active)

  def integrated_step(self, i, *, phase=0, signals=None, extra=None, blocked=False, **inputs):
    # Packed CAN at 50 Hz, application at 100 Hz, health sampled at 10 Hz.
    # Both the Python parser and registered C hooks consume these bytes.
    stamp = (100 + i) * 10_000_000
    if self.lib is None:
      self.lib = configure_safety(self.ci)
      self.addCleanup(self.lib.set_safety_hooks, structs.CarParams.SafetyModel.noOutput, 0)
    lib = self.lib
    lib.set_timer(stamp // 1000)
    frames = []
    if i % 2 == 0:
      pack = self.samples.pack
      with patch.object(self.samples, "pack", side_effect=lambda name, bus, data: pack(name, bus, data | (signals or {}).get(name, {}))):
        frames = self.samples.wrx_sample(i, **inputs)[1]
    self.camera = self.forwarded = None
    self.replaced = False
    for addr, data, bus in frames:
      packet = ls.make_CANPacket(addr, bus, data)
      dest = lib.safety_fwd_hook(bus, addr)
      valid = lib.safety_rx_hook(packet)
      if (bus, addr) == (2, 0x124):
        # Resolve the previous proposal against this actual camera packet,
        # before processing any later messages in the same carState batch.
        out = ls.ffi.new("CANPacket_t *")
        self.replaced = dest == 0 and valid and lib.safety_wrx_dispatch(packet, out)
        self.assertEqual(dest, 0, i)
        self.camera = data
        if self.replaced:
          self.assertEqual((out.bus, out.addr, out.data_len_code), (0, 0x124, 8), i)
          self.forwarded = bytes(out.data[0:8])
          self.assertEqual(self.forwarded, self.staged, i)
          self.assertEqual(self.forwarded[1] & 15, data[1] & 15, i)
        else:
          self.forwarded = bytes(packet.data[0:8])
          self.assertEqual(self.forwarded, data, i)
        self.staged = None
      self.assertTrue(valid, (i, hex(addr), bus))
    cs, _ = self.ci.update([(stamp, frames)])
    self.assertTrue(cs.canValid, i)
    report = None
    if i == 0 or i % 10 == phase:
      report = stamp
      self.panda.safetyRxChecksInvalid = not lib.safety_config_valid()
      self.panda.controlsAllowed = self.panda.controlsAllowedLongitudinal = lib.get_controls_allowed()
      self.panda.controlsAllowedLateral = self.panda.controlsAllowed or lib.get_controls_allowed_lateral()
    cs.blockPcmEnable |= blocked
    cc = self.application(cs, stamp, report, extra)
    self.assertFalse(cc.longActive)
    _, sends = self.ci.apply(cc, structs.CarControlSP(), stamp)
    self.assertEqual(len(sends), int(cc.latActive and self.awaiting), (i, cc.latActive))
    self.awaiting = cc.latActive and i % 2 == 0
    for addr, data, bus in sends:
      self.assertEqual((addr, bus), (0x124, 0))
      packet = ls.make_CANPacket(addr, bus, data)
      self.assertFalse(lib.safety_tx_hook(packet), i)
      self.assertIsNone(self.staged, i)
      self.assertTrue(lib.safety_wrx_stage(packet), i)
      self.staged = data
    return cc

  def test_controller_health_handoffs(self):
    for mads in (False, True):
      for phase in range(10):
        with self.subTest(mads=mads, health_phase=phase):
          self.start(mads=mads)
          # Every possible 10 Hz alignment against the 100 Hz application.
          # Main release at 16 needs a clean sample at 17 even if health
          # arrived on that same release. SET at 32, ACC drop at 52.
          main = max(17, 16 + (phase - 16) % 10)
          combined = 32 + (phase - 32) % 10
          standby = 52 + (phase - 52) % 10
          for i in range(81):
            cc = self.integrated_step(i, phase=phase, main=12 <= i < 72, acc=32 <= i < 52, cancel=i in (12, 14, 52, 54, 72), brake=False)
            self.assertEqual(cc.enabled, combined <= i < 52, i)
            self.assertEqual(cc.latActive, cc.enabled or (mads and (main <= i < 32 or standby <= i < 72)), i)
            self.assertEqual(self.sd.mads.active, mads and cc.latActive, i)
            if i == 44 or (mads and i in (28, 66)):
              self.assertTrue(self.replaced, i)

  def test_first_camera_request_preempts_staged_angle(self):
    self.start()
    for i in range(61):
      due = self.staged
      # At the 15 -> 0 counter wrap the first request arrives with no
      # earlier dashboard cue. The camera packet must win in that slot.
      signals = {"ES_LKAS_ANGLE": {"LKAS_Request": 1, "LKAS_Output": -3.25, "SET_3": 3}} if i == 32 else None
      cc = self.integrated_step(i, signals=signals, main=i >= 12, cancel=i in (12, 14), brake=False)
      self.assertEqual(cc.latActive, 20 <= i < 32, i)
      if i % 2 == 0:
        self.assertEqual(self.replaced, 22 <= i < 32, i)
      if i == 32:
        self.assertIsNotNone(due)
        self.assertNotEqual(due, self.camera)
        self.assertEqual(self.forwarded, self.camera)
        self.assertTrue(self.sd.CS_prev.stockLkas)
      if i >= 32:
        self.assertIsNone(self.staged, i)
        self.assertFalse(self.sd.mads.enabled or self.sd.mads.active, i)

  def test_controller_brake_and_takeover(self):
    for mode in (Mode.REMAIN_ACTIVE, Mode.PAUSE, Mode.DISENGAGE):
      with self.subTest(mode=mode):
        self.start(mode=mode, unified=False)
        for i in range(71):
          cc = self.integrated_step(i, main=i >= 12, cancel=i in (12, 14), brake=32 <= i < 46, torque=100 if 56 <= i < 60 else 0)
          self.assertFalse(cc.enabled, i)
          active = 20 <= i < 32 or (32 <= i < 56 and mode == Mode.REMAIN_ACTIVE) or (50 <= i < 56 and mode == Mode.PAUSE)
          self.assertEqual(cc.latActive, active, i)
          self.assertEqual(self.sd.mads.active, active, i)

  def test_remain_after_interrupted_transfer(self):
    # On a simultaneous brake and ACC fall, a cached base grant alone
    # cannot establish continuity. The next independent report can arrive
    # while the brake is still held. It must not restart steering then.
    self.start()
    for i in range(71):
      cc = self.integrated_step(i, main=i >= 12, cancel=i in (12, 14), brake=42 <= i < 56, acc=24 <= i < 42)
      self.assertEqual(cc.enabled, 30 <= i < 42, i)
      self.assertEqual(cc.latActive, 20 <= i < 24 or 30 <= i < 42 or i >= 60, i)
      self.assertEqual(self.sd.mads.active, cc.latActive, i)

  def test_disengage_when_brake_precedes_acc_drop(self):
    self.start(mode=Mode.DISENGAGE)
    for i in range(75):
      cc = self.integrated_step(i, main=i >= 12, cancel=i in (12, 14), brake=42 <= i < 56, acc=24 <= i < 48)
      self.assertEqual(cc.enabled, 30 <= i < 42, i)
      self.assertEqual(cc.latActive, 20 <= i < 24 or 30 <= i < 42, i)
      if i >= 42:
        self.assertFalse(self.sd.mads.enabled or self.sd.mads.active or self.sd.mads.wrx_pending, i)

  def test_gear_estimate_lags_clutch_release(self):
    self.start()
    for i in range(61):
      signals = {"Cruise_Status": {"Clutch_Depressed": 32 <= i < 40, "WRX_Gear_Indicator": 0 if 32 <= i < 48 else 3}}
      cc = self.integrated_step(i, signals=signals, main=i >= 12, cancel=i in (12, 14), brake=False)
      self.assertEqual(cc.latActive, 20 <= i < 32 or i >= 48, i)
      self.assertEqual(self.sd.mads.enabled, i >= 20, i)
      if 40 <= i < 48:
        self.assertFalse(self.sd.CS_prev.carNotReady)
        self.assertEqual(self.sd.CS_prev.gearShifter, structs.CarState.GearShifter.unknown)

  def test_double_clutch_and_reverse(self):
    for mads in (False, True):
      with self.subTest(mads=mads):
        self.start(mads=mads)
        for i in range(71):
          signals = {
            "Cruise_Status": {"Clutch_Depressed": 32 <= i < 36 or 38 <= i < 42},
            "Throttle": {"Neutral": 34 <= i < 40},
            "BodyInfo": {"WRX_Reverse": 54 <= i < 58},
          }
          cc = self.integrated_step(i, signals=signals, main=i >= 12, cancel=i in (12, 14), acc=not mads and i >= 24, brake=False)
          self.assertEqual(cc.latActive, (20 if mads else 30) <= i < 32 or 42 <= i < 54, i)
          if 32 <= i < 42:
            self.assertTrue(self.sd.mads.enabled if mads else self.sd.enabled, i)
          if i >= 54:
            self.assertFalse(self.sd.mads.enabled or self.sd.enabled, i)

  def test_monitoring_veto_ends_session(self):
    # The app can see lockout directly or only through card's next
    # carState. Neither a brief blinker pause nor a gear change can
    # restart steering when the veto clears and permission stays high.
    for mads, acc, shift in ((False, True, False), (True, True, False), (True, False, False), (True, False, True)):
      for direct in (True, False):
        with self.subTest(mads=mads, acc=acc, shift=shift, direct=direct):
          self.start(mads=mads)
          sd = self.sd
          sd.AM = AlertManager()
          sd.personality = log.LongitudinalPersonality.standard
          sd.is_metric = True
          for i in range(71):
            sd.sm.frame = i
            self.blinker.update.return_value = i == 41
            signals = {"Cruise_Status": {"Clutch_Depressed": shift and 38 <= i < 46, "WRX_Gear_Indicator": 0 if shift and 38 <= i < 46 else 3}}
            cc = self.integrated_step(i, main=i >= 12, cancel=i in (12, 14), acc=acc and i >= 24, brake=False, signals=signals,
                                      extra=Event.tooDistracted if direct and i == 40 else None, blocked=not direct and i == 40)
            SelfdriveD.update_alerts(cast(SelfdriveD, sd), sd.CS_prev)
            if i == 36:
              self.assertTrue(cc.latActive)
            if i == 39 and shift:
              self.assertTrue(sd.mads.enabled and not sd.mads.active)
            if i >= 40:
              self.assertFalse(cc.enabled or cc.latActive or sd.mads.enabled or sd.mads.active or sd.mads.wrx_pending, i)
              self.assertIsNone(self.staged, i)
              self.assertEqual(sd.AM.current_alert.alert_type, "manualSteeringRequired/userDisable", i)
              self.assertEqual(sd.AM.current_alert.alert_text_1 == "Factory Cruise Still Active", acc, i)

  def test_retained_cruise_alert(self):
    self.start(mads=False)
    sd = self.sd
    sd.AM = AlertManager()
    sd.personality = log.LongitudinalPersonality.standard
    sd.is_metric = True
    for i in range(156):
      sd.sm.frame = i
      cc = self.integrated_step(i, main=i >= 12, cancel=i in (12, 14), acc=24 <= i < 154, brake=False, torque=100 if i == 40 else 0)
      SelfdriveD.update_alerts(cast(SelfdriveD, sd), sd.CS_prev)
      self.assertEqual(cc.latActive, 30 <= i < 40, i)
      retained = sd.AM.current_alert.alert_text_1 == "Factory Cruise Still Active"
      self.assertEqual(retained, 40 <= i < 154, i)
