import unittest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from openpilot.selfdrive.selfdrived.stop_alerts import StopAlerts

E = log.OnroadEvent.EventName


class TestStopAlerts(unittest.TestCase):
  def setUp(self):
    self.alerts = StopAlerts()
    self.alerts.green_light_enabled = self.alerts.lead_enabled = True
    self.cs = car.CarState.new_message(standstill=True, gearShifter="drive")
    self.lead = log.RadarState.LeadData.new_message()

  def run_for(self, seconds, path, engaged=False):
    events = []
    for _ in range(round(seconds * 20)):
      events += self.alerts.update(self.cs, engaged, [0., path], self.lead)
    return events

  def test_green_light_once_per_stop(self):
    self.assertEqual(self.run_for(5, 2.), [])
    self.assertEqual(self.run_for(3, 60.), [E.greenLight])
    self.assertEqual(self.run_for(3, 2.) + self.run_for(3, 60.), [])
    self.cs.standstill = False
    self.run_for(1, 60.)
    self.cs.standstill = True
    self.assertEqual(self.run_for(5, 2.) + self.run_for(1, 60.), [E.greenLight])

  def test_open_road_while_parked_is_not_a_green_light(self):
    self.assertEqual(self.run_for(30, 60.), [])

  def test_a_flicker_is_not_a_green_light(self):
    self.run_for(5, 2.)
    self.assertEqual(self.run_for(0.25, 60.) + self.run_for(2, 2.), [])

  def test_lead_departs(self):
    self.lead.present, self.lead.dRel = True, 5.
    self.assertEqual(self.run_for(5, 2.), [])
    self.lead.dRel = 5.8
    self.assertEqual(self.run_for(2, 60.), [])  # a lead blocks the green light alert
    self.lead.dRel = 6.5
    self.assertEqual(self.run_for(2, 60.), [E.leadDeparted])
    self.lead.dRel = 9.
    self.assertEqual(self.run_for(2, 60.), [])

  def test_distant_lead_is_ignored(self):
    self.lead.present, self.lead.dRel = True, 12.
    self.run_for(5, 2.)
    self.lead.dRel = 20.
    self.assertEqual(self.run_for(3, 60.), [])

  def test_vetoes(self):
    for key, value in (("standstill", False), ("gasPressed", True), ("parkingBrake", True), ("doorOpen", True),
                       ("gearShifter", "reverse"), ("gearShifter", "park")):
      with self.subTest(key=key, value=value):
        self.setUp()
        self.run_for(5, 2.)
        setattr(self.cs, key, value)
        self.assertEqual(self.run_for(2, 60.), [])
    self.setUp()
    self.run_for(5, 2.)
    self.assertEqual(self.run_for(2, 60., engaged=True), [])

  def test_switches_and_empty_model(self):
    self.alerts.green_light_enabled = False
    self.assertEqual(self.run_for(5, 2.) + self.run_for(2, 60.), [])
    self.assertEqual(self.alerts.update(self.cs, False, [], self.lead), [])

  def test_events_never_change_engagement(self):
    for event in (E.greenLight, E.leadDeparted):
      self.assertEqual(list(EVENTS[event]), [ET.PERMANENT])


if __name__ == "__main__":
  unittest.main()
