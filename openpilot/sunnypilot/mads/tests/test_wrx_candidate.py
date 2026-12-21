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
from openpilot.selfdrive.car.wrx_confirmation import reconcile_wrx_selection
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
    self.panda.wrxCommandState = "ready"  # Simulated pandad session in this fixture.
    self.panda.safetyParam = sd.CP.safetyConfigs[0].safetyParam
    self.panda.alternativeExperience = sd.CP.alternativeExperience
    self.ctrl = ControlsExt.__new__(ControlsExt)
    self.ctrl.CP = sd.CP
    self.ctrl.lat_active = False
    self.ctrl.wrx_prev_acc = None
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
    # Model a coherent pair at the simulated decision. The separate
    # transport tests inject cross-cycle and missing identities.
    sm.logMonoTime.update(carState=stamp, selfdriveStateSP=stamp, selfdriveState=stamp)
    sd.wrxCarStateMonoTime = stamp
    sm["selfdriveStateSP"] = SimpleNamespace(wrxCarStateMonoTime=stamp, mads=SimpleNamespace(active=sd.mads.active, available=sd.mads.enabled_toggle))
    sm["carState"] = cs
    cc = structs.CarControl(enabled=sd.enabled, latActive=self.ctrl.get_lat_active(sm))
    cc.cruiseControl.cancel = cs.cruiseState.enabled and not cc.enabled
    cc.actuators.steeringAngleDeg = 1.
    sm["carControl"] = cc
    return cc

  def test_conventional_profile_survives_global_mads_preference(self):
    self.start(mads=False)
    self.sd.params.get_bool = lambda key: key in ("Mads", "MadsMainCruiseAllowed")
    with patch("openpilot.sunnypilot.mads.mads.Params", return_value=self.sd.params):
      restarted = ModularAssistiveDrivingSystem(self.sd)
    self.assertTrue(restarted.wrx_candidate)
    self.assertFalse(restarted.enabled_toggle)
    self.assertEqual(self.sd.CP.alternativeExperience, 0)

  def test_mixed_permission_samples_cannot_confirm(self):
    for mads, acc in ((True, False), (True, True), (False, True)):
      self.start(mads=mads)
      for i in range(42):
        self.integrated_step(i, main=i >= 12, cancel=i in (12, 14), acc=acc and i >= 24, brake=False)
      sm = self.sd.sm
      stamp = sm.logMonoTime["carState"]
      sm.logMonoTime.update(selfdriveStateSP=stamp + 1, selfdriveState=stamp + 2)
      self.assertTrue(self.ctrl.lat_active)
      for service in ("selfdriveState", "selfdriveStateSP"):
        for bad in (0, stamp - 1, stamp + 1):
          with self.subTest(mads=mads, acc=acc, service=service, tag=bad):
            self.assertTrue(self.ctrl.get_lat_active(sm))
            self.assertEqual(self.ctrl.wrx_control_state_ns, stamp)
            sm[service].wrxCarStateMonoTime = bad
            self.assertFalse(self.ctrl.get_lat_active(sm))
            self.assertEqual(self.ctrl.wrx_control_state_ns, 0)
            sm[service].wrxCarStateMonoTime = stamp
      for service, bad in (("carState", stamp + 1), ("selfdriveStateSP", stamp - 1), ("selfdriveState", stamp)):
        with patch.dict(sm.logMonoTime, {service: bad}):
          self.assertFalse(self.ctrl.get_lat_active(sm))
          self.assertEqual(self.ctrl.wrx_control_state_ns, 0)

  def test_pair_publication_order_and_single_use(self):
    self.start()
    state = self.sd
    state.sm.frame = 1
    state.active = False
    state.events_prev = state.events.names.copy()
    state.events_sp_prev = state.events_sp.names.copy()
    state.AM = AlertManager()
    state.personality = log.LongitudinalPersonality.standard
    state.icbm = SimpleNamespace(state=0, cruise_button=0, v_target=0.)
    state.button_state_tracker = MagicMock()
    state.pm = MagicMock()
    sd = SelfdriveD.__new__(SelfdriveD)
    sd.__dict__.update(vars(state))

    def message(service):
      event = log.Event.new_message()
      event.init(service)
      return event

    for candidate, expected in ((True, ["selfdriveStateSP", "selfdriveState"]), (False, ["selfdriveState", "selfdriveStateSP"])):
      sd.mads.wrx_candidate = candidate
      sd.wrx_source_ns = 1_234_567_890
      with patch("openpilot.selfdrive.selfdrived.selfdrived.messaging.new_message", side_effect=message, create=True):
        for tag in (sd.wrx_source_ns if candidate else 0, 0):
          state.pm.reset_mock()
          sd.publish_selfdriveState(state.CS_prev)
          calls = state.pm.send.call_args_list
          self.assertEqual([call.args[0] for call in calls], expected)
          for call in calls:
            service, msg = call.args
            with log.Event.from_bytes(msg.to_bytes()) as event:
              self.assertTrue(event.valid)
              self.assertEqual(getattr(event, service).wrxCarStateMonoTime, tag)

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

  def test_permission_epoch_for_set_transfer_and_brake_release(self):
    # A report can be fresh on the socket yet predate the request. A
    # delayed transfer keeps its original epoch, including the 150 ms cap.
    self.start(mode=Mode.PAUSE)
    sd, sm, mads = self.sd, self.sd.sm, self.sd.mads
    sd.events.add(Event.pcmEnable)
    cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
    cs.cruiseState.available = True
    self.panda.controlsAllowedLateral = True
    for transfer in ("set", "join", "leave", "release"):
      acc = transfer in ("set", "join")
      cs.cruiseState.enabled = sd.enabled = acc
      self.panda.controlsAllowed = self.panda.controlsAllowedLongitudinal = acc
      mads.enabled = transfer != "set"
      sd.CS_prev.cruiseState.enabled = transfer == "leave"
      sd.CS_prev.brakePressed = transfer == "release"
      for epoch in (0, 1_000_000_000):
        mads.wrx_confirmed_ns = epoch
        sd.wrx_car_state_ns = 1_010_000_000
        start = epoch or sd.wrx_car_state_ns
        for offset, updated, lost in ((-1, True, True), (0, False, True), (0, True, False),
                                      (150_000_000, True, False), (150_000_001, True, True)):
          with self.subTest(transfer=transfer, epoch=epoch, offset=offset, updated=updated):
            sm.updated["pandaStates"] = updated
            sm.logMonoTime["pandaStates"] = start + offset
            sd.wrx_panda_now_ns = max(sd.wrx_car_state_ns, start + offset)
            sm.recv_time["pandaStates"] = time.monotonic()
            self.assertTrue(mads.wrx_panda_valid())
            denied = mads.wrx_base_permission_lost() if transfer == "set" else mads.wrx_lateral_permission_lost(cs, False)
            self.assertEqual(denied, lost)

  def test_main_and_set_respect_both_event_streams(self):
    # Standby emits pcmDisable every tick. Ignore only that event on
    # main entry, even if a conflicting event arrives on the same tick.
    sp = test_wrx_mads.EventNameSP
    for acc in (False, True):
      for event, extra in ((None, None), (Event.buttonCancel, None), (Event.tooDistracted, None), (Event.doorOpen, None),
                           (Event.canError, None), (None, sp.lkasDisable), (None, sp.silentReverseGear), (None, sp.controlsMismatchLateral)):
        with self.subTest(acc=acc, event=event, extra=extra):
          self.start()
          sd, mads = self.sd, self.sd.mads
          sd.CS_prev.canValid = True
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
          cs.cruiseState.available, cs.cruiseState.enabled = True, acc
          self.panda.controlsAllowed = self.panda.controlsAllowedLongitudinal = acc
          self.panda.controlsAllowedLateral = True
          sd.sm.logMonoTime["pandaStates"] = sd.wrx_car_state_ns = sd.wrx_panda_now_ns = 1_000_000_000
          sd.events.add(Event.pcmEnable if acc else Event.pcmDisable)
          if event is not None:
            sd.events.add(event)
          if extra is not None:
            sd.events_sp.add(extra)
          if acc:
            mads.update_base_events(cs)
            requested = sd.events.has(Event.pcmEnable)
          else:
            mads.wrx_main_pulse_ns = sd.wrx_car_state_ns - 10_000_000
            sd.CS_prev.buttonEvents = [structs.CarState.ButtonEvent(type="mainCruise", pressed=False)]
            mads.update_events(cs)
            requested = sd.events_sp.has(sp.lkasEnable)
          self.assertEqual(requested, event is None and extra is None)
          self.assertFalse(mads.wrx_pending or mads.wrx_main_request_ns)

  def integrated_step(self, i, *, phase=0, signals=None, extra=None, blocked=False, timely=None, expect_pending=True, **inputs):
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
      if timely is not None:
        # Match the observed ordering at brake entry. The camera arrives
        # before Brake_Status in the same carState batch.
        frames.sort(key=lambda frame: frame[0] == 0x13C)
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
        if timely is None:
          self.replaced = dest == 0 and valid and lib.safety_wrx_dispatch(packet, out)
        else:
          self.replaced = dest == 0 and valid and lib.safety_wrx_dispatch_timed(packet, out, timely)
          self.assertFalse(lib.safety_wrx_dispatch(packet, out), i)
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
    if timely is not None and self.camera is not None:
      # Synthesize pandad's selection receipt from the C dispatch result.
      # No matching receipt means factory fallback, even at the right counter.
      controller = self.ci.CC.wrx
      batch = log.Event.new_message(valid=True, logMonoTime=stamp)
      batch.init("can", len(frames))
      for msg, (addr, data, bus) in zip(batch.can, frames, strict=True):
        msg.address, msg.dat, msg.src = addr, data, bus
      if self.replaced:
        batch.wrxSelectedCameraMonoTime = controller.last_camera
      reconcile_wrx_selection(controller, self.ci.CS.wrx_camera, [batch.to_bytes()])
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
    self.awaiting = cc.latActive and i % 2 == 0 and expect_pending
    for addr, data, bus in sends:
      self.assertEqual((addr, bus), (0x124, 0))
      packet = ls.make_CANPacket(addr, bus, data)
      self.assertFalse(lib.safety_tx_hook(packet), i)
      self.assertIsNone(self.staged, i)
      self.assertTrue(lib.safety_wrx_stage(packet), i)
      self.staged = data
    return cc

  def test_command_session_loss(self):
    # A transport failure wins even if the most recent board report still
    # grants lateral control. Restoring the transport cannot resume a session.
    for mads, acc in ((True, False), (True, True), (False, True)):
      for state in ("unavailable", "fault"):
        with self.subTest(mads=mads, acc=acc, state=state):
          self.start(mads=mads)
          sd = self.sd
          sd.AM = AlertManager()
          sd.personality = log.LongitudinalPersonality.standard
          sd.is_metric = True
          for i in range(71):
            sd.sm.frame = i
            if i in (50, 60):
              self.panda.wrxCommandState = state if i == 50 else "ready"
            cc = self.integrated_step(i, main=i >= 12, acc=acc and i >= 24, cancel=i in (12, 14), brake=False)
            SelfdriveD.update_alerts(cast(SelfdriveD, sd), sd.CS_prev)
            if i == 49:
              self.assertTrue(cc.latActive)
            if i >= 50:
              self.assertFalse(cc.latActive or sd.mads.enabled or sd.enabled, i)
              expected = "controlsMismatch" if acc else "controlsMismatchLateral"
              self.assertEqual(sd.AM.current_alert.alert_type, f"{expected}/immediateDisable", i)
              self.assertIsNone(self.staged)
              if i > 50:
                self.assertFalse(self.replaced)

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
            if not mads:
              self.assertFalse(self.lib.get_controls_allowed_lateral(), i)
            if i == 44 or (mads and i in (28, 66)):
              # SET uses the ordinary ACC grant even with MADS disabled.
              # Standby on either side of SET needs independent permission.
              self.assertEqual(self.lib.get_controls_allowed(), i == 44, i)
              if i != 44:
                self.assertTrue(self.lib.get_controls_allowed_lateral(), i)
              self.assertTrue(self.replaced, i)
            if i >= 72:
              self.assertFalse(self.lib.get_controls_allowed() or self.lib.get_controls_allowed_lateral(), i)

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

  def test_remain_brake_entry_selection(self):
    # Standby MADS can continue steering through a brake press, but a
    # missed camera at the press cannot turn into a fresh entry under brake.
    for missed in (False, True):
      with self.subTest(missed=missed):
        self.start(mode=Mode.REMAIN_ACTIVE, unified=False)
        for i in range(51):
          braking = 32 <= i < 46
          if i == 32:
            self.assertIsNotNone(self.staged)
            self.assertTrue(self.ci.CC.wrx.active)
          cc = self.integrated_step(i, main=i >= 12, cancel=i in (12, 14), brake=braking,
                                    timely=not (missed and i == 32), expect_pending=not (missed and braking))
          self.assertFalse(cc.enabled or self.lib.get_controls_allowed(), i)
          self.assertEqual(cc.latActive, i >= 20, i)
          self.assertEqual(self.sd.mads.active, cc.latActive, i)
          if i >= 20:
            self.assertTrue(self.lib.get_controls_allowed_lateral(), i)
          if i % 2 == 0:
            self.assertEqual(self.replaced, i >= 22 and not (missed and 32 <= i < 48), i)
          if braking:
            self.assertTrue(self.sd.CS_prev.brakePressed, i)
            self.assertEqual(self.ci.CC.wrx.active, not missed, i)
            self.assertEqual(self.ci.CC.wrx.pending is not None, not missed and i % 2 == 0, i)
            self.assertEqual(self.staged is not None, not missed and i % 2 == 1, i)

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
    for mads, acc in ((True, False), (True, True), (False, True)):
      with self.subTest(mads=mads, acc=acc):
        self.start(mads=mads)
        for i in range(65):
          signals = {
            "Cruise_Status": {"Clutch_Depressed": 40 <= i < 48, "WRX_Gear_Indicator": 3 if i < 42 else 0 if i < 56 else 4},
            "Throttle": {"Neutral": 42 <= i < 46, "Throttle_Pedal": 20 if 44 <= i < 48 else 0},
          }
          cc = self.integrated_step(i, signals=signals, main=i >= 12, cancel=i in (12, 14), acc=acc and i >= 24, brake=False)
          self.assertEqual(cc.enabled, acc and i >= 30, i)
          self.assertEqual(cc.latActive, cc.enabled or (mads and i >= 20 and (not acc or i < 24)), i)
          if i >= 40:
            self.assertEqual(self.sd.mads.active, mads, i)
            if i % 2 == 0:
              self.assertTrue(self.replaced, i)
          if 48 <= i < 56:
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
          self.assertEqual(cc.latActive, (20 if mads else 30) <= i < 36 or 42 <= i < 54, i)
          if 32 <= i < 42:
            self.assertTrue(self.sd.mads.enabled if mads else self.sd.enabled, i)
          if i >= 54:
            self.assertFalse(self.sd.mads.enabled or self.sd.enabled, i)

  def test_no_restart_during_shift(self):
    # Losing even one application tick breaks continuity. A fresh zero
    # estimate after clutch release still cannot authorize a restart.
    for mads in (False, True):
      with self.subTest(mads=mads):
        self.start(mads=mads)
        for i in range(61):
          self.blinker.update.return_value = i == 43
          signals = {"Cruise_Status": {"Clutch_Depressed": 40 <= i < 48, "WRX_Gear_Indicator": 0 if 40 <= i < 54 else 4}}
          cc = self.integrated_step(i, signals=signals, main=i >= 12, cancel=i in (12, 14), acc=not mads and i >= 24, brake=False)
          self.assertEqual(cc.latActive, (20 if mads else 30) <= i < 43 or i >= 54, i)
          if 44 <= i < 54:
            self.assertFalse(self.replaced or self.staged, i)

  def test_no_deferred_start_during_shift(self):
    for mads in (False, True):
      for pending in (False, True):
        with self.subTest(mads=mads, pending=pending):
          self.start(mads=mads)
          # Main edge at 12, paired release at 16. With MADS off, SET
          # at 24 replaces the main request. Both require fresh health.
          start = (18 if pending else 12) if mads else (26 if pending else 22)
          for i in range(51):
            signals = {"Cruise_Status": {"Clutch_Depressed": start <= i < 36}}
            cc = self.integrated_step(i, signals=signals, main=i >= 12, cancel=i in (12, 14), acc=not mads and i >= 24, brake=False)
            self.assertFalse(cc.enabled or cc.latActive or self.sd.mads.enabled or self.replaced or self.staged, i)

  def test_acc_drop_during_shift(self):
    # A paired ACC fall interrupts steering even if the lateral-only
    # grant is confirmed immediately. A later Drive and a fresh grant
    # are both required before the existing MADS session may resume.
    for phase in (0, 4):
      with self.subTest(phase=phase):
        self.start()
        for i in range(67):
          signals = {"Cruise_Status": {"Clutch_Depressed": 40 <= i < 58}}
          cc = self.integrated_step(i, phase=phase, signals=signals, main=i >= 12, cancel=i in (12, 14, 44, 46),
                                    acc=24 <= i < 44, brake=False)
          if 40 <= i < 44:
            self.assertTrue(cc.enabled and cc.latActive, i)
          if i >= 44:
            self.assertFalse(cc.enabled, i)
            self.assertTrue(self.sd.mads.enabled, i)
            self.assertEqual(cc.latActive, i >= 58, i)
            self.assertEqual(self.sd.mads.active, cc.latActive, i)
            if i < 58:
              self.assertIsNone(self.staged, i)
              if i > 44:
                self.assertFalse(self.replaced, i)

  def test_shift_cannot_reuse_stale_active_indication_after_acc_change(self):
    # controlsd may receive a new selfdriveState before the corresponding
    # selfdriveStateSP. Old MADS activity cannot bridge a change of grant.
    for acc in (False, True):
      with self.subTest(acc=acc):
        self.start()
        for i in range(42):
          self.integrated_step(i, signals={"Cruise_Status": {"Clutch_Depressed": i >= 40}}, main=i >= 12,
                               cancel=i in (12, 14), acc=acc and i >= 24, brake=False)
        self.assertTrue(self.ctrl.lat_active)
        sm = self.sd.sm
        sm["carState"].cruiseState.enabled = not acc
        sm["selfdriveState"].enabled = not acc
        self.assertTrue(sm["selfdriveStateSP"].mads.active)
        self.assertFalse(self.ctrl.get_lat_active(sm))
        self.assertFalse(self.ctrl.get_lat_active(sm))

  def test_shift_transfer_requires_fresh_lateral_grant(self):
    for failure in ("deny", "queued", "timeout"):
      with self.subTest(failure=failure):
        self.start()
        for i in range(50):
          self.integrated_step(i, signals={"Cruise_Status": {"Clutch_Depressed": i >= 40}}, main=i >= 12,
                               cancel=i in (12, 14, 44, 46), acc=24 <= i < 44, brake=False)
        self.assertTrue(self.sd.mads.wrx_pending)
        # Supply a denied, pre-drop or missing first acknowledgement.
        # Even a valid subsequent grant with Drive cannot revive it.
        for i in range(50, 66):
          stamp = (100 + i) * 10_000_000
          cs = structs.CarState(canValid=True, gearShifter="unknown" if i < 60 else "drive", carNotReady=i < 60, vEgo=12.)
          cs.cruiseState.available = True
          report = None
          if i == 60 or (i == 50 and failure != "timeout"):
            report = stamp - (80_000_000 if i == 50 and failure == "queued" else 0)
            self.panda.controlsAllowed = self.panda.controlsAllowedLongitudinal = False
            self.panda.controlsAllowedLateral = i == 60 or failure != "deny"
          cc = self.application(cs, stamp, report)
          self.assertFalse(cc.latActive or cc.enabled, i)
          if i >= 60:
            self.assertFalse(self.sd.mads.enabled or self.sd.mads.wrx_pending, i)

  def test_shift_and_brake_timing(self):
    # Sweep the 10 Hz health phase against the 100 Hz application.
    # Brake can arrive before, with or after EyeSight drops ACC.
    for phase in range(10):
      for brake_start in (None, 56, 60, 64):
        with self.subTest(phase=phase, brake_start=brake_start):
          self.start()
          for i in range(88):
            signals = {"Cruise_Status": {"Clutch_Depressed": 54 <= i < 68, "WRX_Gear_Indicator": 0 if 54 <= i < 70 else 4},
                       "Throttle": {"Neutral": 58 <= i < 64}}
            acc = brake_start is not None and 32 <= i < 60
            cc = self.integrated_step(i, phase=phase, signals=signals, main=i >= 12, cancel=i in (12, 14),
                                      acc=acc, brake=(brake_start or 60) <= i < 74)
            if i < 50:
              continue
            self.assertTrue(self.sd.mads.enabled, i)
            if brake_start is None or i < min(brake_start, 60):
              self.assertTrue(cc.latActive, i)
            elif i < 74:
              self.assertFalse(cc.latActive, i)
              self.assertIsNone(self.staged, i)
              if i > min(brake_start, 60):
                self.assertFalse(self.replaced, i)
            elif i >= 84:
              self.assertTrue(cc.latActive and not cc.enabled, i)

  def test_shift_brake_queued_grant(self):
    # At tick 56 a brake starts the transfer. A packet timestamped at
    # tick 58 cannot confirm either ACC loss or brake release at tick 60.
    for drop in (56, 60):
      with self.subTest(drop=drop):
        self.start()
        for i in range(61):
          self.integrated_step(i, phase=4, signals={"Cruise_Status": {"Clutch_Depressed": i >= 54}},
                               main=i >= 12, cancel=i in (12, 14), acc=32 <= i < drop, brake=56 <= i < (60 if drop == 56 else 68))
        self.assertTrue(self.sd.mads.wrx_pending)
        self.panda.controlsAllowed = self.panda.controlsAllowedLongitudinal = False
        self.panda.controlsAllowedLateral = True
        for i in range(61, 76):
          stamp = (100 + i) * 10_000_000
          cs = structs.CarState(canValid=True, gearShifter="unknown" if i < 68 else "drive", carNotReady=i < 68,
                                brakePressed=drop == 60 and i < 68, vEgo=12.)
          cs.cruiseState.available = True
          report = stamp - 30_000_000 if i == 61 else (stamp if i == 68 else None)
          cc = self.application(cs, stamp, report)
          self.assertFalse(cc.latActive or cc.enabled or self.sd.mads.enabled or self.sd.mads.wrx_pending, i)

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
              self.assertTrue(sd.mads.enabled and sd.mads.active and cc.latActive)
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
