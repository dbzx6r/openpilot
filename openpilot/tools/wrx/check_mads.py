"""Exercise the WRX controller and compiled Panda safety together, without a CAN device."""
from itertools import pairwise
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.wrx_mads import WrxMadsInterface
from opendbc.car.subaru.values import CAR, DBC
from opendbc.safety.tests.libsafety import libsafety_py

PLATFORM = CAR.SUBARU_WRX_2024


def packet(frame):
  addr, dat, bus = frame
  return libsafety_py.make_CANPacket(addr, bus, dat)


class CameraSlots:
  """Model Panda's rule: one host command per camera frame, by arrival time.

  Camera frames that arrive between a CAN read and the command reach the
  host with the next read. All times are in microseconds.
  """
  SEND_DELAY = 3000
  LIMIT = 20_000

  def __init__(self, first, period):
    self.next, self.period = first, period
    self.hold = 0  # delay the next camera frame until this many commands miss
    self.release = 0
    self.stamp = self.counter = None
    self.free = False
    self.echoes = []
    self.log = []

  def cameras(self, until, make):
    frames = []
    while not self.hold and max(self.next, self.release) <= until:
      frame = make()
      self.stamp, self.counter, self.free = max(self.next, self.release), frame[1][1] & 0xF, True
      self.next += self.period
      frames.append(frame)
    return frames

  def submit(self, now, frame, hook):
    addr, dat, bus = frame
    wire = bytearray(dat)
    ok = self.free and self.stamp is not None and now - self.stamp < self.LIMIT
    if not ok and self.hold:
      self.hold -= 1
      self.release = now + 1000
    if ok:
      wire[1] = (wire[1] & 0xF0) | self.counter
      wire[0] = subaru_checksum(addr, None, wire)
      self.free = False
      ok = bool(hook(packet((addr, bytes(wire), bus))))
    self.echoes.append((addr, bytes(wire), 0x80 if ok else 0xC0))
    self.log.append((now, bool(wire[1] & 0x10), ok))


class WrxMadsHarness(unittest.TestCase):
  slots = None
  mads_interface = WrxMadsInterface
  platform = PLATFORM
  target = 1.0
  wheel = staticmethod(lambda tick: 0.0)

  def safety_library(self):
    return libsafety_py.libsafety

  def start(self, mode=0):
    # Separate interpreters keep the stock and sunnypilot Cap'n Proto schemas apart.
    cmd = [sys.executable, "-B", "-P", str(Path(__file__).with_name("native_mads.py"))]
    if mode is not None:
      cmd.extend(["--mads", "--brake-mode", str(mode)])
    self.native = self.enterContext(subprocess.Popen(cmd, text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    env={**os.environ, "PYTHONPATH": os.environ["WRX_NATIVE_PYTHONPATH"]}))
    self.addCleanup(self.native.stdin.close)
    experience = json.loads(self.native.stdout.readline())["alternativeExperience"]
    self.start_vehicle(mode, experience)

  def start_vehicle(self, mode, experience):
    fw = [structs.CarParams.CarFw(brand="subaru", ecu=ecu, address=addr, fwVersion=versions[0])
          for (ecu, addr, _), versions in FW_VERSIONS[self.platform].items()]
    cp = CarInterface.get_params(self.platform, gen_empty_fingerprint(), fw, False, False, False)
    cp.carFw, cp.fingerprintSource = fw, "fw"
    cp.alternativeExperience = experience
    if mode is not None:
      cp.safetyConfigs[0].safetyParam = 0x209
    self.ci = CarInterface(cp) if mode is None else self.mads_interface(cp)
    self.ci.update([])
    self.pack = CANPacker(DBC[PLATFORM][Bus.pt]).make_can_msg
    self.lib = self.safety_library()
    cfg = cp.safetyConfigs[0]
    self.assertEqual(self.lib.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam), 0)
    self.lib.init_tests()
    if mode is not None:
      self.assertTrue(self.lib.wrx_mads_init(experience, False))
      self.assertEqual(self.ci.brake_mode, mode)
    else:
      self.assertEqual(experience, 0)
    self.mads = mode is not None
    self.tick = 0
    self.slots = None
    self.sent = []
    self.dropped = set()

  def session(self, cs, event):
    print(json.dumps(event), file=self.native.stdin, flush=True)
    return json.loads(self.native.stdout.readline())

  def control(self, cs):
    cc = structs.CarControl(enabled=self.intent["enabled"], latActive=self.intent["lat_active"])
    if self.mads and cc.latActive and not cc.enabled:
      cc.wrxMadsMonoTime = self.now
    # Known test stimulus. Standby logs do not contain a model steering target.
    cc.actuators.steeringAngleDeg = self.target if cc.latActive else cs.steeringAngleDeg
    return cc

  def cycle(self, main, acc=False, pulse=False, *, brake=False, gas=False, cancel=False, extra=None, heartbeat=True,
            disengage=False, skip_cruise=False, feedback=(), camera_phase=0, steer_phase=0, cancel_at=None):
    # A 20 Hz cruise sample spans five ordinary 100 Hz host updates.
    fields = {
      "Throttle": {"Engine_RPM": 2200, "Throttle_Pedal": 50 if gas else 0},
      "WRX_Direction": {f"State_{i}": 1 for i in range(1, 5)},
      "Cruise_Status": {"WRX_Gear_Indicator": 4},
      "Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 72),
      "Brake_Status": {"Brake": brake},
      "WRX_Cruise_Status": {"Cruise_On": main, "Cruise_Cancel": pulse},
      "ES_Distance": {"Cruise_Cancel": pulse},
      "ES_Status": {"Cruise_Activated": acc},
      "ES_DashStatus": {"Cruise_On": main, "Display_Own_Car": main},
    }
    for name, values in (extra or {}).items():
      fields.setdefault(name, {}).update(values)
    specs = [(st.name, p.bus) for p in self.ci.can_parsers.values() for st in p.message_states.values()]
    specs += [("WRX_Cruise_Status", 1), ("ES_LKAS_ANGLE", 2)]
    specs = [(name, bus) for name, bus in specs if name not in self.dropped]
    if skip_cruise:
      specs = [(name, bus) for name, bus in specs if name not in self.ci.switch.MESSAGES]
    requests = []
    periods = {"Throttle": 1, "Wheel_Speeds": 2, "Steering_Torque": 2, "Steering_2": 2, "Brake_Status": 2,
               "ES_LKAS_ANGLE": 2, "ES_LKAS_State": 10, "ES_DashStatus": 10, "BodyInfo": 10}
    for _ in range(5):
      self.now = (self.tick + 1) * 10_000_000
      self.lib.set_timer(self.now // 1000)
      if "Steering_2" not in (extra or {}):
        fields["Steering_2"] = {"Steering_Angle": self.wheel(self.tick)}
      frames = [self.pack(name, bus, fields.get(name, {})) for name, bus in specs
                if self.tick % periods.get(name, 5) == (camera_phase if name == "ES_LKAS_ANGLE" else 0) and
                not (self.slots and name == "ES_LKAS_ANGLE")]
      if self.slots:
        read = self.now // 1000
        frames += self.late_cameras + self.slots.cameras(read, self.camera_frame)
        self.late_cameras = []
      for f in frames:
        self.assertTrue(self.lib.safety_rx_hook(packet(f)), hex(f[0]))
      # Panda feedback is only visible to the host, never an incoming bus frame.
      frames.extend(feedback)
      feedback = ()
      if self.slots:
        frames.extend(self.slots.echoes)
        self.slots.echoes = []
      cs = self.ci.update([(self.now, frames)])
      lateral = self.lib.get_controls_allowed_lateral()
      ordinary = self.lib.get_controls_allowed()
      event = {"main": self.ci.switch.main_available if self.mads else cs.cruiseState.available,
               "acc": cs.cruiseState.enabled, "brake": cs.brakePressed, "gas": cs.gasPressed, "gear": str(cs.gearShifter),
               "valid": cs.canValid and not cs.canTimeout, "steer_fault": cs.steerFaultTemporary or cs.steerFaultPermanent,
               "steering_pressed": cs.steeringPressed, "steering_disengage": cs.steeringDisengage or disengage,
               "block_pcm": cs.blockPcmEnable, "allowed": lateral or ordinary, "speed": cs.vEgo}
      self.intent = self.session(cs, event)
      self.lib.safety_heartbeat(self.intent["enabled"])
      if self.mads:
        self.lib.safety_heartbeat_mads(heartbeat and self.intent["mads_enabled"])
        self.ci.mads_active, self.ci.lateral_allowed = self.intent["mads_active"], lateral
      cc = self.control(cs)
      cc.cruiseControl.cancel = cancel or self.tick == cancel_at
      _, sends = self.ci.apply(cc.as_reader(), self.now)
      angles = [f for f in sends if f[0] == 0x124]
      if not self.slots:
        self.assertEqual(len(angles), int(self.tick % 2 == steer_phase))
      for f in sends:
        self.assertIn(f[0], (0x124, 0x321, 0x322, 0x323))
        if f[0] == 0x322:
          self.lkas_dash = (f[1][2] >> 2) & 3
        if self.slots and f[0] == 0x124:
          sent = self.now // 1000 + self.slots.SEND_DELAY
          self.late_cameras += self.slots.cameras(sent, self.camera_frame)
          self.slots.submit(sent, f, self.lib.safety_tx_hook)
          continue
        self.assertTrue(self.lib.safety_tx_hook(packet(f)), (self.tick, f, event, self.intent, ordinary, lateral))
      if angles:
        self.angle = angles[0]
        requests.append(bool(self.angle[1][1] & 16))
        raw = int.from_bytes(self.angle[1][5:8], 'little') & 0x1FFFF
        self.sent.append((requests[-1], ((raw ^ 0x10000) - 0x10000) * -0.01))
      if self.tick % 100 == 0:
        self.lib.safety_tick()
        self.lib.safety_heartbeat_check()
      self.assertFalse(self.lib.safety_redundancy_fault)
      self.tick += 1
    return requests

  def camera_frame(self):
    return self.pack("ES_LKAS_ANGLE", 2, {})

  def use_slots(self, phase, period):
    self.late_cameras = []
    self.slots = CameraSlots(self.now // 1000 + phase, period)

  def engage(self, mode=0):
    self.start(mode)
    self.main_on()

  def main_on(self):
    for _ in range(3 if self.tick % 10 == 0 else 4):
      self.assertFalse(any(self.cycle(False)))
    self.assertFalse(any(self.cycle(True, pulse=True)))
    requests = self.cycle(True)
    self.assertFalse(self.lib.get_controls_allowed())
    self.assertEqual(self.lib.get_controls_allowed_lateral(), self.mads)
    self.assertEqual(self.intent["lat_active"], self.mads)
    self.assertEqual(set(requests), {self.mads}, self.intent)
    if self.mads:
      self.assertTrue(any(self.angle[1][5:7]))  # nonzero limited angle, not just the request bit
      self.assertFalse(self.intent["enabled"])


class TestWrxMads(WrxMadsHarness):
  def first_steps(self):
    # Changes from the wheel angle over the most recent run of requests.
    start = max(i for i, (active, _) in enumerate(self.sent) if not active) + 1
    angles = [self.sent[start - 1][1]] + [angle for _, angle in self.sent[start:]]
    return [b - a for a, b in pairwise(angles)]

  def test_start_and_resume_ramp_in(self):
    # The rack answers about 80 ms late. A command that is already far ahead
    # then snaps the wheel, which reads as a driver override (route 2e, 15:50:50).
    for target in (10.0, -10.0):
      with self.subTest(target=target):
        self.target = target
        self.engage(1)
        for resume in (False, True):
          if resume:
            self.assertFalse(any(self.cycle(True, brake=True)))
          for _ in range(3):
            self.cycle(True)
          steps = [step * (1 if target > 0 else -1) for step in self.first_steps()]
          self.assertGreaterEqual(len(steps), 7)
          self.assertTrue(all(0.05 < step < 0.111 for step in steps[:5]), steps)
          self.assertTrue(0.1 < steps[5] < 0.161 and steps[5] < steps[6] < 0.211, steps)

  def test_start_near_center_is_held_gentle(self):
    # The ramp kept growing and threw the wheel at 21 mph (route 43, 9:20).
    slow = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 34)}
    for sign in (1, -1):
      for wheel in (0.0, 11.0, 13.0):
        with self.subTest(sign=sign, wheel=wheel):
          self.wheel = lambda tick, angle=sign * wheel: angle
          self.target = sign * (wheel + 1)
          self.engage(1)
          self.assertFalse(any(self.cycle(True, brake=True, extra=slow)))
          self.target = sign * (wheel + 60)
          for _ in range(20):
            self.assertTrue(all(self.cycle(True, extra=slow)))
          steps = [sign * step for step in self.first_steps()]
          self.assertGreater(len(steps), 40)
          held = max(steps[:30])
          if wheel < 12:
            self.assertLess(held, 0.32, steps)
            self.assertGreater(max(steps[30:]), 0.4, steps)  # it lets go again
          else:
            self.assertGreater(held, 0.6, steps)

  def test_slow_start_in_a_turn_builds_up_faster(self):
    # At 17 mph the wheel fell 43 deg behind and the driver finished the turn (route 49, 9:00).
    for kph, gain in ((36, 0.1), (45, 0.05)):
      speed = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), kph)}
      for sign in (1, -1):
        with self.subTest(kph=kph, sign=sign):
          self.wheel = lambda tick, angle=sign * 13.0: angle
          self.target = sign * 14.0
          self.engage(1)
          self.assertFalse(any(self.cycle(True, brake=True, extra=speed)))
          self.target = -sign * 60.0
          for _ in range(3):
            self.assertTrue(all(self.cycle(True, extra=speed)))
          steps = [-sign * step for step in self.first_steps()][:12]
          self.assertTrue(all(step < 0.111 for step in steps[:5]), steps)
          for i, step in enumerate(steps[5:], 1):
            self.assertAlmostEqual(step, 0.1 + gain * i, delta=0.02, msg=f"{steps}")

  def test_start_follows_a_turning_wheel(self):
    # The wheel can still be unwinding when the driver lets go (route 21, 18:11:56).
    slow = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 36)}
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self.target = 1.0
        self.wheel = lambda tick: 0.0
        self.engage(1)
        self.target, start = 0.0, self.tick
        self.wheel = lambda tick, start=start, sign=sign: sign * max(0.0, 20.0 - 0.5 * (tick - start))
        self.assertFalse(any(self.cycle(True, brake=True, extra=slow)))
        while abs(self.wheel(self.tick)) > 5:
          first = self.tick + self.tick % 2
          for i, (request, angle) in enumerate(self.sent[-len(self.cycle(True, extra=slow)):]):
            self.assertTrue(request)
            # Never more than the step beyond the wheel, never holding it back.
            lead = sign * (self.wheel(first + 2 * i) - angle)
            self.assertTrue(-0.02 <= lead <= 1.0, (lead, i))

  def test_ramp_ends_and_reaches_the_target(self):
    self.target = 5.0
    self.engage()
    for _ in range(12):
      self.assertTrue(all(self.cycle(True)))
    self.assertAlmostEqual(self.sent[-1][1], 5.0, delta=0.02)

  def test_acc_start_does_not_ramp(self):
    results = []
    for mode in (None, 2):
      self.target = 10.0
      self.engage(mode)
      # Braking ends the independent session in mode 2. Only ACC steers next.
      self.assertFalse(any(self.cycle(True, brake=True)))
      self.assertFalse(any(self.cycle(True)))
      for _ in range(4):
        self.assertTrue(all(self.cycle(True, acc=True)))
      results.append(self.first_steps()[:5])
    self.assertGreater(min(results[0]), 0.15)
    self.assertEqual(results[0], results[1])

  def test_pedals(self):
    for mode in (0, 1, 2):
      with self.subTest(mode=mode):
        self.engage(mode)
        self.assertTrue(all(self.cycle(True, gas=True)))
        for _ in range(2):
          self.assertEqual(set(self.cycle(True, brake=True)), {mode == 0})
        self.assertEqual(set(self.cycle(True)), {mode != 2})
        self.assertFalse(self.lib.get_controls_allowed())

  def test_brake_held_at_entry(self):
    for mode in (0, 1, 2):
      with self.subTest(mode=mode):
        self.start(mode)
        for _ in range(3):
          self.cycle(False, brake=True)
        self.cycle(True, pulse=True, brake=True)
        self.assertFalse(any(self.cycle(True, brake=True)))
        probe = self.pack("ES_LKAS_ANGLE", 0, {"LKAS_Output": 0, "LKAS_Request": 1, "SET_3": 3})
        self.assertFalse(self.lib.safety_tx_hook(packet(probe)))
        self.assertFalse(any(self.cycle(True)))
        self.assertFalse(self.lib.get_controls_allowed_lateral())

  def test_brake_from_acc(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, acc=True)))
    self.assertTrue(all(self.cycle(True, brake=True)))
    self.assertFalse(self.lib.get_controls_allowed())
    self.assertTrue(self.lib.get_controls_allowed_lateral())

  def test_moving_shift_and_first_confirmed_gear(self):
    self.engage()
    # Keep the probe counter separate from the camera's rolling counter.
    probe = CANPacker(DBC[PLATFORM][Bus.pt]).make_can_msg("ES_LKAS_ANGLE", 0, {"LKAS_Output": 0, "LKAS_Request": 1, "SET_3": 3})
    # 50 ms cruise samples. Include the initial stale gear, clutch-up
    # neutral on a double clutch, and the display lag after final release.
    for old, new, double in ((3, 4, False), (4, 3, True)):
      self.assertTrue(all(self.cycle(True, extra={"Cruise_Status": {"WRX_Gear_Indicator": old}})))
      phases = [(1, old, True, False), (4, 0, True, False), (3, 0, True, True)]
      if double:
        phases.extend([(2, 0, False, True), (5, 0, True, True)])
      phases.extend([(28 if double else 19, 0, True, False), (4, 0, False, False)])
      for count, gear, clutch, neutral in phases:
        extra = {"Cruise_Status": {"WRX_Gear_Indicator": gear, "Clutch_Depressed": clutch}, "Throttle": {"Neutral": neutral}}
        for _ in range(count):
          self.assertFalse(any(self.cycle(True, extra=extra)))
          self.assertTrue(self.intent["mads_enabled"], (self.tick, extra, self.intent))
          self.assertTrue(self.lib.safety_controls_allowed_mads(), (self.tick, extra, self.intent))
        # The host already withdrew. Check Panda's decision independently
        # with a zero-error request at the current measured angle.
        self.assertFalse(self.lib.safety_tx_hook(packet(probe)))
      self.assertTrue(all(self.cycle(True, extra={"Cruise_Status": {"WRX_Gear_Indicator": new}})))
      self.assertFalse(self.lib.get_controls_allowed())

  def test_stop_and_go_in_neutral(self):
    self.engage()
    for _ in range(3):
      stopped = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 0),
                 "Cruise_Status": {"WRX_Gear_Indicator": 0, "Clutch_Depressed": 1}}
      self.assertFalse(any(self.cycle(True, brake=True, extra=stopped)))
      stopped["WRX_Direction"] = {"State_3": 3}
      stopped["Throttle"] = {"Neutral": 1}
      self.assertFalse(any(self.cycle(True, brake=True, extra=stopped)))
      stopped["Cruise_Status"]["Clutch_Depressed"] = 0
      for _ in range(80):  # Longer than the wrong-gear timeout
        self.assertFalse(any(self.cycle(True, brake=True, extra=stopped)))
        self.assertTrue(self.intent["mads_enabled"])
        self.assertTrue(self.lib.safety_controls_allowed_mads())
      stopped["Cruise_Status"]["Clutch_Depressed"] = 1
      self.assertFalse(any(self.cycle(True, brake=True, extra=stopped)))
      stopped["Throttle"]["Neutral"] = 0
      del stopped["WRX_Direction"]
      self.assertFalse(any(self.cycle(True, extra=stopped)))
      slow = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 15), "Cruise_Status": {"WRX_Gear_Indicator": 1}}
      self.assertFalse(any(self.cycle(True, extra=slow)))
      self.assertTrue(all(self.cycle(True)))
      self.assertFalse(self.intent["enabled"])

  def test_startup_and_host_cancel(self):
    self.start()
    for _ in range(4):
      self.assertFalse(any(self.cycle(True)))
      self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.main_on()
    self.assertFalse(any(self.cycle(True, cancel=True)))

  def test_safety_vetoes(self):
    self.start()
    for name, signal, value in (("ES_LKAS_ANGLE", "LKAS_Request", 1), ("ES_LKAS_State", "LKAS_Dash_State", 2),
                                ("ES_LKAS_State", "LKAS_ACTIVE", 1),
                                ("ES_DashStatus", "Display_Own_Car", 0), ("ES_DashStatus", "Cruise_On", 0),
                                ("ES_Brake", "AEB_Status", 8), ("Steering_Torque", "Steer_Torque_Sensor", 81),
                                ("Steering_Torque", "Steer_Error_1", 1), ("BodyInfo", "WRX_Reverse", 1),
                                ("WRX_Cruise_Status", "Cruise_Fault", 1), ("WRX_Direction", "State_2", 0),
                                ("Cruise_Status", "Clutch_Depressed", 1), ("Throttle", "Neutral", 1),
                                ("Cruise_Status", "WRX_Gear_Indicator", 7)):
      with self.subTest(name=name, signal=signal):
        self.main_on()
        if self.tick % 10:
          self.assertTrue(all(self.cycle(True)))
        active = self.angle
        self.assertFalse(any(self.cycle(True, extra={name: {signal: value}})))
        self.assertFalse(self.lib.safety_tx_hook(packet(active)))

  def test_rejected_angle_requires_inactive_submission(self):
    self.engage()
    for acc in (False, True):
      with self.subTest(acc=acc):
        self.assertTrue(all(self.cycle(True, acc=acc)))
        addr, active, _ = self.angle
        reject = (addr, active, 0xC0)
        self.assertFalse(any(self.cycle(True, acc=acc, feedback=[reject])))
        inactive = self.angle[1]
        self.assertFalse(self.ci.CS.out.steeringPressed)
        self.assertTrue(self.lib.get_controls_allowed_lateral())
        # No feedback, a rejected withdrawal or a stale active echo cannot release the hold.
        self.assertFalse(any(self.cycle(True, acc=acc)))
        for frame in ((addr, inactive, 0xC0), (addr, active, 0x80), (addr, inactive[:-1], 0x80),
                      (addr, bytes([inactive[0] ^ 1]) + inactive[1:], 0x80), (addr, inactive, 0x81)):
          self.assertFalse(any(self.cycle(True, acc=acc, feedback=[frame])))
        released = (addr, inactive, 0x80)
        self.assertFalse(any(self.cycle(True, acc=acc, feedback=[released, reject])))
        self.assertTrue(all(self.cycle(True, acc=acc, feedback=[released])))
        self.assertTrue(all(self.cycle(True, acc=acc, feedback=[(0x321, inactive, 0xC0), (addr, active, 0xC1)])))
        self.assertFalse(any(self.cycle(True, acc=acc, feedback=[(addr, inactive, 0xC0)])))
        self.assertTrue(all(self.cycle(True, acc=acc, feedback=[released])))

  def test_recover_on_camera_tick(self):
    self.engage()
    # The camera now arrives on odd ticks. Rejection must still withdraw
    # on the original even ticks, including retries until an inactive echo.
    addr, active, _ = self.angle
    self.assertEqual(self.cycle(True, camera_phase=1, feedback=[(addr, active, 0xC0)]), [False, False])
    inactive = self.angle[1]
    # Last inactive on tick 28. Skip tick 30 once, then send on 31, 33...
    echo = (addr, inactive, 0x80)
    self.assertEqual(self.cycle(True, camera_phase=1, steer_phase=1, feedback=[echo]), [True, True])
    self.assertEqual(self.lkas_dash, 0)  # tick 30 precedes the first restart request
    self.assertEqual(self.cycle(True, camera_phase=1, steer_phase=1), [True, True, True])
    # Drift alone must not change the schedule. A second rejection can
    # move it back, again only after withdrawal on the current cadence.
    self.assertEqual(self.cycle(True, steer_phase=1), [True, True])
    self.assertEqual(self.lkas_dash, 2)
    self.assertEqual(self.cycle(True, steer_phase=1), [True] * 3)
    self.assertEqual(self.cycle(True, steer_phase=1, feedback=[(addr, self.angle[1], 0xC0)]), [False, False])
    self.assertEqual(self.cycle(True, feedback=[(addr, self.angle[1], 0x80)]), [True, True])

  def test_recovery_cannot_defer_withdrawal(self):
    self.engage()
    addr, active, _ = self.angle
    # An old inactive echo cannot stand in for a withdrawal we have yet to issue.
    old_echo = CANPacker(DBC[PLATFORM][Bus.pt]).make_can_msg("ES_LKAS_ANGLE", 0x80, {"LKAS_Request": 0})
    self.assertFalse(any(self.cycle(True, camera_phase=1, feedback=[(addr, active, 0xC0), old_echo])))
    self.assertEqual(self.cycle(True, camera_phase=1, brake=True, feedback=[(addr, self.angle[1], 0x80)]), [False] * 3)
    self.assertEqual(self.cycle(True, camera_phase=1, brake=True), [False, False])
    # Inactive retries keep the old phase. The first eligible restart on
    # release can still align to the current camera tick.
    self.assertEqual(self.cycle(True, camera_phase=1, steer_phase=1), [True, True])

  def test_brake_recovery_after_rejected_request(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, brake=True)))
    self.assertFalse(self.ci.CS.out.blockPcmEnable)
    addr, active, _ = self.angle
    self.assertFalse(any(self.cycle(True, brake=True, feedback=[(addr, active, 0xC0)])))
    self.assertTrue(self.ci.CS.out.blockPcmEnable)
    # Reject the withdrawal as well, then acknowledge a later inactive one.
    self.assertFalse(any(self.cycle(True, brake=True, feedback=[(addr, self.angle[1], 0xC0)])))
    self.assertFalse(any(self.cycle(True, brake=True, feedback=[(addr, self.angle[1], 0x80)])))
    self.assertTrue(self.ci.CS.out.blockPcmEnable)
    self.assertTrue(self.intent["mads_enabled"] and self.lib.safety_controls_allowed_mads())
    self.assertFalse(self.lib.safety_tx_hook(packet((addr, active, 0))))
    self.assertTrue(all(self.cycle(True)))
    self.assertFalse(self.ci.CS.out.blockPcmEnable)
    self.assertFalse(self.lib.get_controls_allowed())

  def test_release_during_shift_does_not_restart_steering(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, brake=True)))
    addr, active, _ = self.angle
    self.assertFalse(any(self.cycle(True, brake=True, feedback=[(addr, active, 0xC0)])))
    self.assertFalse(any(self.cycle(True, brake=True, feedback=[(addr, self.angle[1], 0x80)])))
    shift = {"Cruise_Status": {"WRX_Gear_Indicator": 0, "Clutch_Depressed": 1}}
    self.assertFalse(any(self.cycle(True, brake=True, extra=shift)))
    self.assertFalse(any(self.cycle(True, extra=shift)))
    self.assertFalse(any(self.cycle(True, brake=True)))
    slow = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 24)}  # 15 mph
    self.assertFalse(any(self.cycle(True, extra=slow)))
    self.assertTrue(self.intent["mads_enabled"] and self.lib.safety_controls_allowed_mads())
    # The shift cleared the old timing correction, even with the camera
    # on the opposite tick. Restart uses the current 50 Hz schedule.
    self.assertTrue(all(self.cycle(True, camera_phase=1)))

  def test_recovery_rechecks_control_on_shifted_tick(self):
    self.engage()
    addr, active, _ = self.angle
    self.assertFalse(any(self.cycle(True, camera_phase=1, feedback=[(addr, active, 0xC0)])))
    # Cancel arrived during the one-tick wait. Never replay tick 30's target.
    echo = (addr, self.angle[1], 0x80)
    self.assertEqual(self.cycle(True, camera_phase=1, steer_phase=1, feedback=[echo], cancel_at=31), [False, True])
    self.assertEqual(self.cycle(True, acc=True, camera_phase=1, steer_phase=1), [True] * 3)
    self.assertEqual(self.cycle(True, acc=True, camera_phase=1, steer_phase=1, cancel=True), [False, False])

  def test_acc_retry_waits_for_withdrawal_and_rechecks_cancel(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, acc=True, camera_phase=1)))
    addr, active, _ = self.angle
    # A rejected withdrawal must not move the sender off its original cadence.
    self.assertEqual(self.cycle(True, acc=True, camera_phase=1, feedback=[(addr, active, 0xC0)]), [False] * 3)
    self.assertEqual(self.cycle(True, acc=True, camera_phase=1, feedback=[(addr, self.angle[1], 0xC0)]), [False] * 2)
    echo = (addr, self.angle[1], 0x80)
    # Skip tick 40. A cancel on 41 must withdraw, even though 40 was eligible.
    self.assertEqual(self.cycle(True, acc=True, camera_phase=1, steer_phase=1, feedback=[echo], cancel_at=41), [False, True])
    self.assertEqual(self.cycle(True, acc=True, camera_phase=1, steer_phase=1), [True] * 3)
    self.assertFalse(self.ci.CC.recovering)
    # Camera drift alone does not change the cadence.
    self.assertEqual(self.cycle(True, acc=True, steer_phase=1), [True] * 2)

  def test_acc_recovery_never_crosses_a_handoff(self):
    for acc in (True, False):
      with self.subTest(acc=acc):
        self.engage()
        self.assertTrue(all(self.cycle(True, acc=acc)))
        addr, active, _ = self.angle
        self.assertFalse(any(self.cycle(True, acc=acc, camera_phase=1, feedback=[(addr, active, 0xC0)])))
        self.assertFalse(any(self.cycle(True, acc=not acc, camera_phase=1)))
        echo = (addr, self.angle[1], 0x80)
        self.assertTrue(all(self.cycle(True, acc=not acc, camera_phase=1, feedback=[echo])))
        self.assertFalse(self.ci.CC.recovering)

  def test_stock_acc_unchanged_by_mads_feedback(self):
    self.engage(None)
    self.assertTrue(all(self.cycle(True, acc=True)))
    addr, active, _ = self.angle
    self.assertTrue(all(self.cycle(True, acc=True, feedback=[(addr, active, 0xC0)])))
    self.assertFalse(any(self.cycle(False)))

  def test_inactive_echo_cannot_override_driver(self):
    self.engage()
    addr, active, _ = self.angle
    self.assertFalse(any(self.cycle(True, feedback=[(addr, active, 0xC0)])))
    self.assertFalse(any(self.cycle(True, feedback=[(addr, self.angle[1], 0x80)],
                                    extra={"Steering_Torque": {"Steer_Torque_Sensor": 81}})))
    self.assertTrue(self.intent["overriding"])

  def test_driver_override(self):
    self.engage()
    for acc in (False, True):
      for torque in (81, -81, 86, -86):
        with self.subTest(acc=acc, torque=torque):
          boundary = {"Steering_Torque": {"Steer_Torque_Sensor": 80 if torque > 0 else -80}}
          self.assertTrue(all(self.cycle(True, acc=acc, extra=boundary)))
          active = self.angle
          for _ in range(3):
            self.assertFalse(any(self.cycle(True, acc=acc, extra={"Steering_Torque": {"Steer_Torque_Sensor": torque}})))
            self.assertTrue(self.intent["overriding"])
            self.assertTrue(self.intent["mads_active"])
            self.assertTrue(self.lib.get_controls_allowed_lateral())
            self.assertEqual(self.lib.get_controls_allowed(), acc)
            self.assertFalse(self.lib.safety_tx_hook(packet(active)))
          self.assertTrue(all(self.cycle(True, acc=acc, extra=boundary)))
          self.assertFalse(self.intent["overriding"])
          self.assertEqual(self.intent["enabled"], acc)

  def test_override_cannot_enable(self):
    self.start()
    for main in (True, False):
      self.assertFalse(any(self.cycle(main, extra={"Steering_Torque": {"Steer_Torque_Sensor": 86}})))
      self.assertFalse(any(self.cycle(main)))
      self.assertFalse(self.lib.get_controls_allowed_lateral())

  def test_override_at_main_on(self):
    self.start()
    held = {"Steering_Torque": {"Steer_Torque_Sensor": 86}}
    for _ in range(3):
      self.cycle(False, extra=held)
    self.cycle(True, pulse=True, extra=held)
    self.assertFalse(any(self.cycle(True, extra=held)))
    self.assertFalse(any(self.cycle(True)))
    self.assertFalse(self.intent["mads_active"])
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.main_on()

  def test_override_and_release_between_requests(self):
    self.engage()
    active = self.angle
    # Two samples in a single batch on a tick with no steering message.
    frames = [self.pack("Steering_Torque", 0, {"Steer_Torque_Sensor": t}) for t in (86, 78)]
    self.now += 10_000_000
    self.lib.set_timer(self.now // 1000)
    for f in frames:
      self.assertTrue(self.lib.safety_rx_hook(packet(f)))
      self.assertFalse(self.lib.safety_tx_hook(packet(active)))
    # The previous request may also be rate-limited. Probe at the measured
    # angle so a rate violation cannot hide a missing override check.
    probe = CANPacker(DBC[PLATFORM][Bus.pt])
    zero = probe.make_can_msg("ES_LKAS_ANGLE", 0, {"LKAS_Output": 0, "LKAS_Request": 1, "SET_3": 3})
    self.assertFalse(self.lib.safety_tx_hook(packet(zero)))
    cs = self.ci.update([(self.now, frames)])
    self.assertTrue(cs.steeringPressed)
    self.assertFalse(cs.steeringDisengage)
    cc = structs.CarControl(latActive=True)
    _, sends = self.ci.apply(cc.as_reader(), self.now)
    self.assertFalse(any(f[0] == 0x124 for f in sends))
    self.tick += 1
    self.assertTrue(self.lib.get_controls_allowed_lateral())
    self.assertEqual(self.cycle(True), [False, True, True])

  def test_sustained_override(self):
    self.engage()
    held = {"Steering_Torque": {"Steer_Torque_Sensor": -86}, "Steering_2": {"Steering_Angle": 3}}
    for _ in range(60):
      self.assertFalse(any(self.cycle(True, extra=held)))
      self.assertTrue(self.intent["overriding"])
      self.assertTrue(self.lib.get_controls_allowed_lateral())
    self.assertAlmostEqual(self.ci.CC.apply_angle_last, 3.0, places=2)
    self.assertTrue(all(self.cycle(True, extra={"Steering_2": {"Steering_Angle": 3}})))
    self.assertFalse(self.intent["overriding"])

  def test_brake_held_on_override_release(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, brake=True)))
    self.assertFalse(any(self.cycle(True, brake=True, extra={"Steering_Torque": {"Steer_Torque_Sensor": -86}})))
    self.assertFalse(any(self.cycle(True, brake=True)))
    self.assertTrue(all(self.cycle(True)))

  def test_low_speed_on_override_release(self):
    self.engage()
    slow = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 29)}  # 18 mph
    self.assertTrue(all(self.cycle(True, extra=slow)))
    held = {**slow, "Steering_Torque": {"Steer_Torque_Sensor": 86}}
    self.assertFalse(any(self.cycle(True, extra=held)))
    self.assertFalse(any(self.cycle(True, extra=slow)))
    self.assertTrue(self.lib.get_controls_allowed_lateral())

  def test_disengage_during_override(self):
    self.engage()
    held = {"Steering_Torque": {"Steer_Torque_Sensor": 86}}
    self.assertFalse(any(self.cycle(True, extra=held)))
    # Inject the separate native event. Subaru has no known torque-based disengage signal.
    self.assertFalse(any(self.cycle(True, extra=held, disengage=True)))
    self.assertFalse(self.intent["mads_active"])
    self.assertFalse(any(self.cycle(True)))
    for _ in range(3):
      self.lib.safety_heartbeat_check()
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.assertFalse(any(self.cycle(True)))

  def test_timeout_during_override(self):
    self.engage()
    self.assertFalse(any(self.cycle(True, extra={"Steering_Torque": {"Steer_Torque_Sensor": 86}})))
    self.tick += 16
    # A fresh sample after the gap cannot silently renew an expired session.
    self.assertFalse(any(self.cycle(True)))
    self.assertFalse(self.lib.get_controls_allowed_lateral())

  def test_revocation_during_override(self):
    self.start()
    for name, signal in (("Steering_Torque", "Steer_Error_1"), ("Steering_Torque", "Steer_Error_2"),
                         ("Steering_Torque", "Steer_Warning"), ("ES_LKAS_ANGLE", "LKAS_Request"), ("WRX_Cruise_Status", "Cruise_On")):
      with self.subTest(signal=signal):
        self.main_on()
        active = self.angle
        held = {"Steering_Torque": {"Steer_Torque_Sensor": -86}}
        self.assertFalse(any(self.cycle(True, extra=held)))
        held.setdefault(name, {})[signal] = int(signal != "Cruise_On")
        self.assertFalse(any(self.cycle(signal != "Cruise_On", extra=held)))
        self.assertFalse(self.lib.get_controls_allowed_lateral())
        self.assertFalse(any(self.cycle(True)))
        self.assertFalse(self.lib.safety_tx_hook(packet(active)))

  def test_restart_outside_angle_range(self):
    self.engage()
    for sign in (-1, 1):
      stopped = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 0),
                 "Cruise_Status": {"WRX_Gear_Indicator": 0, "Clutch_Depressed": 1}}
      self.assertFalse(any(self.cycle(True, brake=True, extra=stopped)))
      for angle in (218, 204.79, 190.01):
        self.assertFalse(any(self.cycle(True, extra={"Steering_2": {"Steering_Angle": sign * angle}})))
        self.assertTrue(self.ci.CS.out.blockPcmEnable)
        self.assertTrue(self.lib.safety_controls_allowed_mads())
      # Let the inactive sender follow the wheel back before resuming.
      self.assertFalse(any(self.cycle(True, brake=True)))
      self.assertTrue(all(self.cycle(True)))

  def test_restart_follows_moving_wheel(self):
    def sample(speed, angle):
      return {"Steering_2": {"Steering_Angle": angle}, "Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), speed)}

    self.engage()
    for sign in (-1, 1):
      self.assertFalse(any(self.cycle(True, brake=True, extra=sample(0, 0))))
      for _ in range(25):
        self.assertFalse(any(self.cycle(True, brake=True, extra=sample(33, sign * 179))))
      # Inside the fixed sender range, but outside the model limit at 33 km/h.
      self.assertFalse(any(self.cycle(True, extra=sample(33, sign * 179))))
      self.assertTrue(self.lib.safety_controls_allowed_mads())
      self.assertFalse(any(self.cycle(True, brake=True, extra=sample(33, sign * 9))))
      # The previous inactive angle is 9 degrees from the new measurement.
      # Send an inactive update first, then take a fresh bounded step.
      requests = self.cycle(True, extra=sample(33, 0))
      self.assertFalse(requests[0])
      self.assertTrue(all(requests[1:]))
      self.assertTrue(self.lib.safety_controls_allowed_mads())

  def test_low_speed_lkas_ready(self):
    self.engage()
    slow = {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 14)}
    self.assertFalse(any(self.cycle(True, extra=slow)))
    for _ in range(12):  # Six 10 Hz dashboard samples
      self.assertFalse(any(self.cycle(True, extra={**slow, "ES_LKAS_State": {"LKAS_Dash_State": 1}})))
      self.assertFalse(self.lib.safety_controls_allowed_mads())
      self.assertTrue(self.intent["mads_enabled"])
    self.assertFalse(any(self.cycle(True, extra=slow)))
    self.assertTrue(self.lib.safety_controls_allowed_mads())
    self.assertFalse(any(self.cycle(True, extra={"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), 29)})))
    self.assertTrue(all(self.cycle(True)))
    self.assertFalse(self.lib.get_controls_allowed())

  def test_acc_after_factory_takeover(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, acc=True)))
    self.assertFalse(any(self.cycle(True, acc=True, extra={"ES_LKAS_State": {"LKAS_Dash_State": 1}})))
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.assertFalse(any(self.cycle(True, acc=True)))
    # EyeSight clears before the next complete cruise cycle. Ordinary ACC
    # is still enabled, but the old cruise status predates the withdrawal.
    self.assertFalse(any(self.cycle(True, acc=True, skip_cruise=True)))
    self.assertTrue(self.lib.get_controls_allowed())
    self.assertTrue(all(self.cycle(True, acc=True)))
    self.assertFalse(self.lib.get_controls_allowed_lateral())

  def test_acc_lkas_display_conflict(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, acc=True)))
    self.assertFalse(any(self.cycle(True, acc=True, extra={"ES_LKAS_State": {"LKAS_ACTIVE": 1}})))
    self.assertTrue(self.ci.CS.out.invalidLkasSetting)
    self.assertFalse(self.lib.safety_controls_allowed_mads())

  def test_no_authority_after_main_off(self):
    self.engage()
    earlier = self.angle
    # Do not wait for either matching cruise frame or the next host tick.
    self.assertTrue(self.lib.safety_rx_hook(packet(self.pack("WRX_Cruise_Status", 1, {"Cruise_On": 0}))))
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.assertFalse(self.lib.safety_tx_hook(packet(earlier)))

  def test_limits_and_longitudinal(self):
    self.engage()
    for name, bus in (("ES_Distance", 1), ("ES_Brake", 1), ("ES_Status", 1), ("Throttle", 0)):
      self.assertFalse(self.lib.safety_tx_hook(packet(self.pack(name, bus, {}))))
    self.lib.set_timer(self.now // 1000 + 20_000)
    jump = self.pack("ES_LKAS_ANGLE", 0, {"LKAS_Output": 90, "LKAS_Request": 1, "SET_3": 3})
    self.assertFalse(self.lib.safety_tx_hook(packet(jump)))
    self.assertFalse(self.lib.get_controls_allowed())

  def test_stale_inputs(self):
    self.engage()
    self.tick += 16
    self.lib.set_timer(self.now // 1000 + 150_001)
    self.assertFalse(self.lib.safety_tx_hook(packet(self.angle)))
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.assertFalse(any(self.cycle(True)))

  def test_first_permission_disagreement(self):
    self.engage()
    self.addCleanup(setattr, self.lib, "safety_redundancy_fault", False)
    self.lib.wrx_test_drop_secondary_heartbeat()
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.assertFalse(self.lib.safety_tx_hook(packet(self.angle)))
    self.assertTrue(self.lib.safety_redundancy_fault)
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.assertFalse(self.lib.safety_tx_hook(packet(self.angle)))

  def test_heartbeat_mismatch(self):
    self.engage()
    self.assertTrue(self.lib.safety_controls_allowed_mads())
    self.lib.safety_heartbeat_mads(False)
    self.assertTrue(self.lib.get_controls_allowed_lateral())
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.assertFalse(self.lib.safety_tx_hook(packet(self.angle)))
    for _ in range(3):
      self.lib.safety_heartbeat_check()
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.assertFalse(any(self.cycle(True)))
    self.assertTrue(self.intent["mads_active"])  # host has not yet reached its mismatch threshold

  def test_safety_mode_reset(self):
    self.engage()
    self.assertEqual(self.lib.set_safety_hooks(structs.CarParams.SafetyModel.subaru, 9), 0)
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.assertFalse(self.lib.safety_tx_hook(packet(self.angle)))
    self.assertFalse(self.lib.wrx_mads_init(1024, False))
    self.assertEqual(self.lib.set_safety_hooks(structs.CarParams.SafetyModel.subaru, 0x209), 0)
    self.assertFalse(self.lib.wrx_mads_init(1024, True))
    self.assertFalse(self.lib.wrx_mads_init(1024 | 2048 | 4096, False))
    self.assertEqual(self.lib.set_safety_hooks(structs.CarParams.SafetyModel.subaru, 1), 0)
    self.assertFalse(self.lib.wrx_mads_init(1024, False))

  def test_corrupt_cruise_input(self):
    self.engage()
    f = packet(self.pack("WRX_Cruise_Status", 1, {"Cruise_On": 1}))
    f[0].data[0] ^= 1
    self.assertFalse(self.lib.safety_rx_hook(f))
    self.assertFalse(self.lib.get_controls_allowed_lateral())
    self.assertFalse(self.lib.safety_tx_hook(packet(self.angle)))
    self.assertFalse(any(self.cycle(True)))

  def test_transitions(self):
    for mode in (None, 0):
      with self.subTest(mode=mode):
        self.engage(mode)
        self.assertTrue(all(self.cycle(True, acc=True)))
        self.assertTrue(self.lib.get_controls_allowed())
        self.assertFalse(any(self.cycle(True, pulse=True)))
        self.assertFalse(self.lib.get_controls_allowed())
        self.assertEqual(set(self.cycle(True)), {self.mads})
        self.assertFalse(any(self.cycle(False)))
        self.assertFalse(self.lib.get_controls_allowed_lateral())
        self.assertFalse(self.intent["lat_active"])


class TestWrxMads2026(TestWrxMads):
  """Assumes the 2024's signals. No 2026 recording confirms them."""
  platform = CAR.SUBARU_WRX_2026

  def test_missing_or_unknown_signals_never_steer(self):
    # Fail closed if the 2026 lacks a signal or encodes it differently.
    for name in ("WRX_Direction", "Cruise_Status", "WRX_Cruise_Status", "BodyInfo", "ES_DashStatus"):
      with self.subTest(missing=name):
        self.start()
        self.dropped = {name}
        for main in (False, False, False, False, True, True, True, True):
          self.assertFalse(any(self.cycle(main, pulse=main and self.tick < 25)))
        self.assertFalse(self.lib.get_controls_allowed_lateral())
        self.assertFalse(self.lib.safety_controls_allowed_mads())
    for extra in ({"Cruise_Status": {"WRX_Gear_Indicator": 0}}, {"Cruise_Status": {"WRX_Gear_Indicator": 7}},
                  {"WRX_Direction": {f"State_{i}": 0 for i in range(1, 5)}}, {"WRX_Direction": {"State_1": 3}},
                  {"BodyInfo": {"WRX_Reverse": 1}}, {"Throttle": {"Neutral": 1}}, {"Cruise_Status": {"Clutch_Depressed": 1}}):
      with self.subTest(extra=extra):
        self.start()
        for main in (False, False, False, False, True, True, True, True):
          self.assertFalse(any(self.cycle(main, pulse=main and self.tick < 25, extra=extra)))


if __name__ == "__main__":
  unittest.main()
