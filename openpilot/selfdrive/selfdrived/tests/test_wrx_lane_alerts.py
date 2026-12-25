import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.mads.state import State as MadsState
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.state import StateMachine

E = log.OnroadEvent.EventName
NOW = 10_000_000_000


class Subscriptions(dict):
  def __init__(self, **services):
    super().__init__(services)
    self.frame = 0
    self.valid = dict.fromkeys(services, True)
    self.alive = dict.fromkeys(services, True)
    self.logMonoTime = dict.fromkeys(services, NOW)


class TestWrxLaneAlerts(unittest.TestCase):
  def setUp(self):
    cp = car.CarParams.new_message(alternativeExperience=1024, safetyConfigs=[{"safetyModel": "subaru", "safetyParam": 0x209}])
    self.ps = log.PandaState.new_message(safetyModel="subaru", safetyParam=0x209, alternativeExperience=1024,
                                         controlsAllowedLateral=True, controlsAllowedMads=True)
    self.cc = car.CarControl.new_message(latActive=True, wrxMadsMonoTime=NOW)
    self.cs = car.CarState.new_message(canValid=True, vEgo=21., wrxStandbyDrive=True)
    self.cs.cruiseState.wrxMainQualified = True
    self.sm = Subscriptions(pandaStates=[self.ps], carControl=self.cc, modelV2=log.ModelDataV2.new_message())
    mads = SimpleNamespace(valid=True, enabled=True, active=True, enabled_toggle=True, state_machine=SimpleNamespace(state=MadsState.enabled))
    self.sd = SimpleNamespace(CP=cp, sm=self.sm, mads=mads, enabled=False, active=False, is_metric=True, personality=0,
                              events=Events(), state_machine=StateMachine(), AM=AlertManager())

  def tick(self, *events):
    self.sm.frame += 1
    self.sd.events.clear()
    for event in events:
      self.sd.events.add(event)
    types = self.sd.state_machine.current_alert_types.copy()
    with patch("time.monotonic", return_value=NOW / 1e9):
      SelfdriveD.update_alerts(self.sd, self.cs)
    self.assertEqual(self.sd.events.names, sorted(events))
    self.assertEqual(self.sd.state_machine.current_alert_types, types)
    return self.sd.AM.current_alert.alert_type

  def test_only_current_lane_prompts(self):
    for event in ("preLaneChangeLeft", "laneChangeBlocked", "laneChangeRoadEdge", "preLaneChangeRight", "laneChange"):
      self.assertEqual(self.tick(getattr(E, event), E.steerSaturated), f"{event}/warning")
    self.assertEqual(self.tick(E.steerSaturated), "")
    self.assertFalse(self.sd.enabled)

  def test_blindspot_prompt_published_without_acc(self):
    published = {}
    self.sd.pm = SimpleNamespace(send=published.__setitem__)
    self.sd.events_prev = []
    self.tick(E.laneChangeBlocked)
    SelfdriveD.publish_selfdriveState(self.sd, self.cs)
    ss = published["selfdriveState"].selfdriveState
    self.assertEqual(ss.alertType, "laneChangeBlocked/warning")
    self.assertNotEqual(ss.alertSize, "none")
    self.assertEqual(ss.alertSound, "prompt")
    self.assertTrue(ss.wrxMadsEngaged)
    self.assertFalse(ss.enabled or ss.active)

  def test_preserve_existing_alerts(self):
    self.assertEqual(self.tick(E.driverDistracted1, E.laneChange), "driverDistracted1/permanent")
    self.assertEqual(self.tick(E.fcw, E.laneChangeBlocked), "fcw/permanent")
    self.assertEqual(self.tick(E.preLaneChangeLeft), "fcw/permanent")

  def test_loss_of_permission_or_freshness(self):
    self.assertEqual(self.tick(E.preLaneChangeLeft), "preLaneChangeLeft/warning")
    self.ps.controlsAllowedMads = False
    self.assertEqual(self.tick(E.preLaneChangeLeft), "")
    self.ps.controlsAllowedMads = True
    for service in self.sm:
      self.sm.logMonoTime[service] = NOW - 200_000_000
      self.assertEqual(self.tick(E.laneChange), "", service)
      self.sm.logMonoTime[service] = NOW
    self.cc.wrxMadsMonoTime = NOW - 200_000_000
    self.assertEqual(self.tick(E.laneChange), "")
    self.cc.wrxMadsMonoTime = 0
    self.assertEqual(self.tick(E.laneChange), "")
    self.cc.wrxMadsMonoTime = NOW
    self.cc.latActive = False
    self.assertEqual(self.tick(E.laneChange), "")

  def test_only_independent_enabled_state(self):
    for state in (MadsState.disabled, MadsState.overriding, MadsState.paused, MadsState.softDisabling):
      self.sd.mads.state_machine.state = state
      self.assertEqual(self.tick(E.laneChange), "")
    self.sd.mads.state_machine.state = MadsState.enabled
    self.cs.cruiseState.enabled = True
    self.assertEqual(self.tick(E.laneChange), "")
    self.cs.cruiseState.enabled = False
    self.sd.mads = None
    self.assertEqual(self.tick(E.laneChange), "")

  def test_stock_warning_expires_on_handoff(self):
    self.sd.enabled = True
    self.sd.state_machine.current_alert_types.append(ET.WARNING)
    self.assertEqual(self.tick(E.steerSaturated), "steerSaturated/warning")
    self.sd.enabled = False
    self.sd.state_machine.current_alert_types.remove(ET.WARNING)
    self.assertEqual(self.tick(E.preLaneChangeRight), "preLaneChangeRight/warning")
    self.assertEqual(self.tick(), "")
