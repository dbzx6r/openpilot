"""PC-only JSON lines adapter for sunnypilot 5e47de5 and opendbc 4cae2ae.

Run as a separate process with the pristine sources on PYTHONPATH. Each
decoded tick includes the C safety result. Output is host intent before
controller and safety checks. This process has no CAN or messaging transport.
"""
import argparse
import json
import sys
from types import SimpleNamespace


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--mads", action="store_true")
  parser.add_argument("--brake-mode", type=int, choices=(0, 1, 2), default=0)
  args = parser.parse_args()

  # In-memory settings and type annotations only. No device Params or msgq.
  settings = {"Mads": args.mads, "MadsMainCruiseAllowed": True, "MadsUnifiedEngagementMode": True, "MadsSteeringMode": args.brake_mode}
  params = SimpleNamespace(get_bool=lambda key: bool(settings.get(key, False)), get=lambda key, **kwargs: settings[key])
  sys.modules["openpilot.common.params"] = SimpleNamespace(Params=lambda: params)
  sys.modules["openpilot.cereal.messaging"] = SimpleNamespace(SubMaster=object, PubMaster=object)

  from opendbc.car import structs
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.subaru.interface import CarInterface
  from openpilot.cereal import custom, log
  from openpilot.selfdrive.car.car_events import CarEvents
  from openpilot.selfdrive.selfdrived.events import Events
  from openpilot.selfdrive.selfdrived.state import StateMachine
  from openpilot.sunnypilot.mads.helpers import set_alternative_experience
  from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
  from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
  from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
  from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

  # Upstream predates the WRX. CarEvents looks up DRIVABLE_GEARS by fingerprint.
  cp = structs.CarParams(brand="subaru", carFingerprint="SUBARU_WRX_2024", pcmCruise=True, transmissionType="manual")
  interfaces[cp.carFingerprint] = CarInterface
  cp_sp = structs.CarParamsSP()
  set_alternative_experience(cp, cp_sp, params)
  panda = log.PandaState.new_message(safetyModel=structs.CarParams.SafetyModel.subaru)
  sd = SimpleNamespace(CP=cp, CP_SP=cp_sp, params=params, events=Events(), events_sp=EventsSP(), state_machine=StateMachine(),
                       initialized=True, enabled=False, active=False, CS_prev=structs.CarState(), sm={"pandaStates": [panda]})
  events, events_sp = CarEvents(cp), CarSpecificEventsSP(cp, cp_sp)
  mads = ModularAssistiveDrivingSystem(sd)
  state_type = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
  controls = SimpleNamespace(blinker_pause_lateral=BlinkerPauseLateral())
  state = log.SelfdriveState.new_message()
  state_sp = custom.SelfdriveStateSP.new_message()
  state_sp.mads.available = mads.enabled_toggle

  print(json.dumps({"alternativeExperience": cp.alternativeExperience}), flush=True)
  for line in sys.stdin:
    tick = json.loads(line)
    panda.controlsAllowedLateral = bool(tick["allowed"])
    cs = structs.CarState(canValid=bool(tick["valid"]), vEgo=tick["speed"], standstill=tick["speed"] == 0,
                          gearShifter=tick["gear"], brakePressed=bool(tick["brake"]), gasPressed=bool(tick["gas"]),
                          steerFaultPermanent=bool(tick["steer_fault"]), steeringPressed=bool(tick["steering_pressed"]),
                          steeringDisengage=bool(tick["steering_disengage"]), blockPcmEnable=bool(tick["block_pcm"]))
    cs.cruiseState.available = bool(tick["main"])
    cs.cruiseState.enabled = bool(tick["acc"])

    # Mirror SelfdriveD.step ordering. All engagement events come from the
    # upstream car events and MADS modules, including the cruise main edge.
    sd.events.clear()
    sd.events_sp.clear()
    if cs.canValid:
      sd.events.add_from_msg(events.update(cs, sd.CS_prev, structs.CarControl()).to_msg())
      sd.events_sp.add_from_msg(events_sp.update(cs, sd.events).to_msg())
      if cs.brakePressed and (not sd.CS_prev.brakePressed or not cs.standstill):
        sd.events.add(log.OnroadEvent.EventName.pedalPressed)
    else:
      sd.events.add(log.OnroadEvent.EventName.canError)
    sd.enabled, sd.active = sd.state_machine.update(sd.events)
    mads.update(cs)
    state.enabled, state.active = sd.enabled, sd.active
    state_sp.mads.enabled, state_sp.mads.active = mads.enabled, mads.active
    lat = ControlsExt._get_lat_active(controls, {"carState": cs, "selfdriveState": state, "selfdriveStateSP": state_sp})
    sd.CS_prev = cs
    print(json.dumps({"enabled": sd.enabled, "active": sd.active, "mads_enabled": mads.enabled,
                      "mads_active": mads.active, "overriding": mads.state_machine.state == state_type.overriding,
                      "lat_active": lat}), flush=True)


if __name__ == "__main__":
  main()
