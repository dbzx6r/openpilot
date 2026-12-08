import os

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized
from openpilot.common.fuzzy import capnp_random_dict, fuzzy_test
from openpilot.common.params import Params

from openpilot.cereal import custom, messaging
from opendbc.car.structs import car
from opendbc.car import DT_CTRL, gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.fingerprints import FW_VERSIONS
from opendbc.car.fw_versions import FW_QUERY_CONFIGS
from opendbc.car.structs import CarParams
from opendbc.car.mock.values import CAR as MOCK
from opendbc.car.subaru.values import CAR as SUBARU
from opendbc.car.values import PLATFORMS
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

MAX_EXAMPLES = int(os.environ.get('MAX_EXAMPLES', '60'))
ALL_ECUS = tuple(sorted({ecu for ecus in FW_VERSIONS.values() for ecu in ecus} |
                        {ecu for config in FW_QUERY_CONFIGS.values() for ecu in config.extra_ecus}))
ALL_REQUESTS = tuple(sorted({tuple(request.request) for config in FW_QUERY_CONFIGS.values() for request in config.requests}))
DLC_TO_LEN = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


class TestCarInterfaces(OpenpilotTestCase):
  @staticmethod
  def wrx_manual_interface():
    platform = SUBARU.SUBARU_WRX_2026
    interface = interfaces[platform]
    firmware = [CarParams.CarFw(brand="subaru", ecu=ecu, address=address, fwVersion=versions[0])
                for (ecu, address, _), versions in FW_VERSIONS[platform].items()]
    fingerprint = gen_empty_fingerprint()
    cp = interface.get_params(platform, fingerprint, firmware, alpha_long=True, is_release=False, docs=False)
    cp_sp = interface.get_params_sp(cp, platform, fingerprint, firmware, alpha_long=True, is_release_sp=False, docs=False)
    return interface(cp, cp_sp)

  def test_wrx_mads_passive(self):
    params = Params()
    params.put_bool("OpenpilotEnabledToggle", True, block=True)
    params.put_bool("Mads", True, block=True)
    ci = self.wrx_manual_interface()
    # Exercise card's normal safety selection and the CarParams consumed by pandad.
    Car(CI=ci, RI=ci.RadarInterface(ci.CP, ci.CP_SP))
    with car.CarParams.from_bytes(params.get("CarParams")) as published:
      assert published.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS
      assert published.passive
      assert [config.safetyModel for config in published.safetyConfigs] == [CarParams.SafetyModel.noOutput]

  def test_wrx_angle_command_uses_mads_lateral_state(self):
    # Exercise the software handoff from a simulated MADS decision to the controller.
    # Calling apply directly lets us examine the result without a Panda or sendcan socket.
    ci = self.wrx_manual_interface()
    ci.update([])
    cs = car.CarState(vEgo=10., vEgoRaw=10., steeringAngleDeg=0.)
    ci.CS.out = cs.as_reader()
    params = Params()
    params.put("CarParamsSP", custom.CarParamsSP.new_message().to_bytes(), block=True)
    controls = ControlsExt(ci.CP, params)
    sm = messaging.SubMaster(["carState", "selfdriveState", "selfdriveStateSP"])
    sm.data["carState"] = ci.CS.out
    assert not sm["selfdriveState"].active
    assert not sm["carState"].cruiseState.enabled

    cc = car.CarControl(enabled=False, longActive=False)
    cc.actuators.steeringAngleDeg = 2.
    cc_sp = custom.CarControlSP.new_message().as_reader()
    frame = 0
    for mads_active in (False, True, False):
      decision = custom.SelfdriveStateSP.new_message()
      decision.mads.available = True
      decision.mads.active = mads_active
      sm.data["selfdriveStateSP"] = decision.as_reader()
      cc.latActive = controls.get_lat_active(sm)
      assert cc.latActive == mads_active
      for _ in range(4):  # Two 50 Hz steering updates cover the handoff and subsequent tracking.
        actuators, _can_messages = ci.apply(cc.as_reader(), cc_sp, frame * 10_000_000)
        frame += 1
      if mads_active:
        assert 0. < actuators.steeringAngleDeg <= cc.actuators.steeringAngleDeg
      else:
        assert actuators.steeringAngleDeg == cs.steeringAngleDeg

  @parameterized.expand([(car,) for car in sorted(PLATFORMS)] + [MOCK.MOCK], ids=lambda car_name: car_name)
  @fuzzy_test(max_examples=20)
  def test_car_interfaces(self, car_name, fuzzy):
    fingerprint = dict(fuzzy.list(lambda: (fuzzy.integer(0, 0x800), fuzzy.choice(DLC_TO_LEN))))
    fingerprints = dict.fromkeys(range(7), fingerprint)

    def generate_car_fw():
      ecu, address, sub_address = fuzzy.choice(ALL_ECUS)
      return CarParams.CarFw(ecu=ecu, address=address, subAddress=sub_address or 0, request=fuzzy.choice(ALL_REQUESTS))

    CarInterface = interfaces[car_name]
    car_fw = fuzzy.list(generate_car_fw)
    alpha_long = fuzzy.boolean()
    car_params = CarInterface.get_params(car_name, fingerprints, car_fw,
                                         alpha_long=alpha_long, is_release=False, docs=False)
    car_params_sp = CarInterface.get_params_sp(car_params, car_name, fingerprints, car_fw,
                                               alpha_long=alpha_long, is_release_sp=False, docs=False)
    car_interface = CarInterface(car_params, car_params_sp)
    car_params = car_interface.CP.as_reader()
    car_params_sp = car_interface.CP_SP
    sunnypilot_interfaces.setup_interfaces(car_interface)

    cc_msg = capnp_random_dict(fuzzy, car.CarControl.schema, real_floats=True)
    cc_sp_msg = capnp_random_dict(fuzzy, custom.CarControlSP.schema, real_floats=True)
    # Run car interface
    now_nanos = 0
    CC = car.CarControl.new_message(**cc_msg)
    CC = CC.as_reader()
    CC_SP = custom.CarControlSP.new_message(**cc_sp_msg)
    CC_SP = CC_SP.as_reader()
    for _ in range(10):
      car_interface.update([])
      car_interface.apply(CC, CC_SP, now_nanos)
      now_nanos += DT_CTRL * 1e9  # 10 ms

    CC = car.CarControl.new_message(**cc_msg)
    CC.enabled = True
    CC.latActive = True
    CC.longActive = True
    CC = CC.as_reader()
    for _ in range(10):
      car_interface.update([])
      car_interface.apply(CC, CC_SP, now_nanos)
      now_nanos += DT_CTRL * 1e9  # 10ms

    # Test controller initialization
    LongControl(car_params, car_params_sp)
    if car_params.steerControlType == CarParams.SteerControlType.angle:
      LatControlAngle(car_params, car_params_sp, car_interface, DT_CTRL)
    elif car_params.lateralTuning.which() == 'pid':
      LatControlPID(car_params, car_params_sp, car_interface, DT_CTRL)
    elif car_params.lateralTuning.which() == 'torque':
      LatControlTorque(car_params, car_params_sp, car_interface, DT_CTRL)
