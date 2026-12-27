from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized
from openpilot.common.fuzzy import capnp_random_dict, fuzzy_test

from opendbc.car.structs import car
from opendbc.car import DT_CTRL
from opendbc.car.car_helpers import interfaces
from opendbc.car.fingerprints import FW_VERSIONS
from opendbc.car.fw_versions import FW_QUERY_CONFIGS
from opendbc.car.structs import CarParams
from opendbc.car.mock.values import CAR as MOCK
from opendbc.car.subaru.values import CAR as SUBARU
from opendbc.car.values import PLATFORMS
from openpilot.selfdrive.car.car_events import CarEvents, EventName
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

ALL_ECUS = tuple(sorted({ecu for ecus in FW_VERSIONS.values() for ecu in ecus} |
                        {ecu for config in FW_QUERY_CONFIGS.values() for ecu in config.extra_ecus}))
ALL_REQUESTS = tuple(sorted({tuple(request.request) for config in FW_QUERY_CONFIGS.values() for request in config.requests}))
DLC_TO_LEN = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


class TestCarInterfaces(OpenpilotTestCase):
  def test_SUBARU_WRX_cruise_warning(self):
    from unittest.mock import Mock
    from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
    from openpilot.selfdrive.selfdrived.events import ET, Events, Priority
    for platform in (SUBARU.SUBARU_WRX_2024, SUBARU.SUBARU_WRX_2026, SUBARU.SUBARU_FORESTER_2022):
      sd = Mock()
      sd.CP = car.CarParams.new_message(carFingerprint=platform)
      sd.initialized = True
      cs = car.CarState.new_message()
      sd.data_sample.return_value = cs
      for cruise, enabled in ((True, True), (True, False), (False, False)):
        sd.events = Events()
        cs.cruiseState.enabled = cruise
        sd.state_machine.update.return_value = (enabled, enabled)
        # Cruise the clutch just canceled is not worth a warning. Cruise that stays on is.
        sd.wrx_cruise_only_frames = 0
        for _ in range(20):
          SelfdriveD.step(sd)
        self.assertNotIn(EventName.wrxCruiseActive, sd.events.names)
        for _ in range(2):
          sd.events = Events()
          SelfdriveD.step(sd)
        warning = platform != SUBARU.SUBARU_FORESTER_2022 and cruise and not enabled
        self.assertEqual(EventName.wrxCruiseActive in sd.events.names, warning)
        if warning:
          alert, = sd.events.create_alerts([ET.PERMANENT])
          self.assertEqual(alert.priority, Priority.HIGH)
          self.assertEqual(alert.alert_text_1, "Cancel cruise manually")
          # The driver switched LKAS off to use cruise without steering.
          cs.wrxLkasReleased = True
          sd.events = Events()
          SelfdriveD.step(sd)
          self.assertNotIn(EventName.wrxCruiseActive, sd.events.names)
          cs.wrxLkasReleased = False

  def test_eyesight_fault_text(self):
    from openpilot.selfdrive.selfdrived.events import EVENTS
    for platform in (SUBARU.SUBARU_WRX_2024, SUBARU.SUBARU_WRX_2026, SUBARU.SUBARU_FORESTER_2022):
      cp = car.CarParams.new_message(carFingerprint=platform)
      for alert in EVENTS[EventName.accFaulted].values():
        shown = alert(cp, car.CarState.new_message(), None, False, 0, None)
        text = f"{shown.alert_text_1} {shown.alert_text_2}"
        self.assertEqual("Restart" in text, platform == SUBARU.SUBARU_FORESTER_2022)
        self.assertEqual("EyeSight" in text, platform != SUBARU.SUBARU_FORESTER_2022)

  def test_SUBARU_WRX_2024_shift_events(self):
    cp = interfaces[SUBARU.SUBARU_WRX_2024].get_non_essential_params(SUBARU.SUBARU_WRX_2024)
    events = CarEvents(cp)
    prev = car.CarState.new_message(gearShifter="drive")
    prev.cruiseState.enabled = True
    for blocked in (False, True):
      cs = car.CarState.new_message(gearShifter="neutral", carNotReady=True, blockPcmEnable=blocked)
      cs.cruiseState.available = True
      cs.cruiseState.enabled = True
      names = events.update(cs, prev, car.CarControl.new_message()).names
      self.assertEqual(EventName.pcmDisable in names, blocked)
      self.assertEqual(EventName.wrongGear in names, blocked)
      self.assertNotIn(EventName.pcmEnable, names)

  def test_SUBARU_WRX_2024_double_clutch(self):
    from openpilot.selfdrive.selfdrived.state import StateMachine

    cp = interfaces[SUBARU.SUBARU_WRX_2024].get_non_essential_params(SUBARU.SUBARU_WRX_2024)
    events, machine = CarEvents(cp), StateMachine()
    prev = car.CarState.new_message()
    # Only the first ACC rise may enable. A throttle blip in an accepted
    # shift must not cause a second enable, a wrong-gear event or a reset.
    for gear, clutch, blocked in (("drive", False, False), ("unknown", True, False), ("neutral", True, False),
                                  ("neutral", False, False), ("neutral", True, False), ("unknown", True, False),
                                  ("drive", False, False), ("neutral", False, True), ("unknown", False, True)):
      cs = car.CarState.new_message(gearShifter=gear, carNotReady=clutch, blockPcmEnable=blocked, vEgo=25.)
      cs.cruiseState.available = cs.cruiseState.enabled = True
      cs.gasPressed = gear == "neutral" and not clutch
      current = events.update(cs, prev, car.CarControl.new_message())
      self.assertEqual(EventName.pcmEnable in current.names, not prev.cruiseState.enabled)
      self.assertEqual(EventName.pcmDisable in current.names, blocked)
      self.assertEqual(EventName.wrongGear in current.names, blocked)
      self.assertEqual(machine.update(current), (not blocked, not blocked))
      prev = cs

  def test_SUBARU_WRX_2024_cruise_events(self):
    cp = interfaces[SUBARU.SUBARU_WRX_2024].get_non_essential_params(SUBARU.SUBARU_WRX_2024)
    events = CarEvents(cp)
    prev = car.CarState.new_message()
    cc = car.CarControl.new_message()
    for active, blocked, enable, disable in [(False, False, False, True), (True, False, True, False),
                                              (True, True, False, True), (True, True, False, True),
                                              (False, False, False, True), (True, True, False, True)]:
      cs = car.CarState.new_message(blockPcmEnable=blocked)
      cs.cruiseState.available = True
      cs.cruiseState.enabled = active
      names = events.update(cs, prev, cc).names
      self.assertEqual(EventName.pcmEnable in names, enable)
      self.assertEqual(EventName.pcmDisable in names, disable)
      prev = cs

  @parameterized.expand([(car,) for car in sorted(PLATFORMS)] + [MOCK.MOCK], ids=lambda car_name: car_name)
  @fuzzy_test(max_examples=20)
  def test_car_interfaces(self, car_name, fuzzy):
    fingerprint = dict(fuzzy.list(lambda: (fuzzy.integer(0, 0x800), fuzzy.choice(DLC_TO_LEN))))
    fingerprints = dict.fromkeys(range(7), fingerprint)

    def generate_car_fw():
      ecu, address, sub_address = fuzzy.choice(ALL_ECUS)
      return CarParams.CarFw(ecu=ecu, address=address, subAddress=sub_address or 0, request=fuzzy.choice(ALL_REQUESTS))

    CarInterface = interfaces[car_name]
    car_params = CarInterface.get_params(car_name, fingerprints, fuzzy.list(generate_car_fw),
                                         alpha_long=fuzzy.boolean(), is_release=False, docs=False)
    car_interface = CarInterface(car_params)
    car_params = car_interface.CP.as_reader()

    cc_msg = capnp_random_dict(fuzzy, car.CarControl.schema, real_floats=True)
    # Run car interface
    now_nanos = 0
    CC = car.CarControl.new_message(**cc_msg)
    CC = CC.as_reader()
    for _ in range(10):
      car_interface.update([])
      car_interface.apply(CC, now_nanos)
      now_nanos += DT_CTRL * 1e9  # 10 ms

    CC = car.CarControl.new_message(**cc_msg)
    CC.enabled = True
    CC.latActive = True
    CC.longActive = True
    CC = CC.as_reader()
    for _ in range(10):
      car_interface.update([])
      car_interface.apply(CC, now_nanos)
      now_nanos += DT_CTRL * 1e9  # 10ms

    # Test controller initialization
    # TODO: wait until card refactor is merged to run controller a few times
    LongControl(car_params)
    if car_params.steerControlType == CarParams.SteerControlType.angle:
      LatControlAngle(car_params, car_interface, DT_CTRL)
    elif car_params.lateralTuning.which() == 'pid':
      LatControlPID(car_params, car_interface, DT_CTRL)
    elif car_params.lateralTuning.which() == 'torque':
      LatControlTorque(car_params, car_interface, DT_CTRL)
