import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.selfdrive.ui.mici.onroad import lead_speed
from openpilot.selfdrive.ui.mici.onroad.lead_speed import LeadSpeed, format_gap, format_speed


class FakeSM(dict):
  def __init__(self, lead):
    super().__init__(radarState=SimpleNamespace(leadOne=lead), carState=SimpleNamespace(vEgo=20.0))
    self.alive, self.valid = {'radarState': True, 'carState': True}, {'radarState': True, 'carState': True}


class TestLeadSpeed(unittest.TestCase):
  def setUp(self):
    self.lead = SimpleNamespace(present=True, dRel=30.0, yRel=0.0, vLead=20.0)
    self.sm = FakeSM(self.lead)
    self.state = SimpleNamespace(sm=self.sm, lead_speed=True, lead_gap=False, is_metric=False, received_since_started=lambda _: True)
    for p in (patch.object(lead_speed, 'ui_state', self.state), patch.object(lead_speed.gui_app, 'font', lambda *_: None)):
      p.start()
      self.addCleanup(p.stop)
    self.widget = LeadSpeed(lambda d, y: (200.0, 120.0))

  def test_format(self):
    self.assertEqual(format_speed(20.0, False), "45")
    self.assertEqual(format_speed(20.0, True), "72")
    self.assertEqual(format_speed(-0.4, False), "0")  # the estimate dips below zero at a stop

  def test_gap(self):
    self.assertEqual(format_gap(30.0, 20.0), "1.5")
    self.assertEqual(format_gap(200.0, 5.0), "9.9")
    self.assertEqual(format_gap(5.0, 1.0), "")  # nearly stopped
    self.state.lead_gap = True
    self.widget._update_lead()
    self.assertEqual(self.widget._parts, [("45", "mph"), ("1.5", "sec")])
    self.state.lead_speed = False
    self.assertTrue(self.widget._update_lead())
    self.assertEqual(self.widget._parts, [("1.5", "sec")])
    self.sm['carState'].vEgo = 0.0  # nothing left to show
    self.assertFalse(self.widget._update_lead())
    self.sm['carState'].vEgo = 20.0
    self.sm.valid['carState'] = False
    self.assertFalse(self.widget._update_lead())

  def test_smooths_one_car(self):
    self.assertTrue(self.widget._update_lead())
    self.assertEqual(self.widget._parts, [("45", "mph")])
    self.lead.vLead = 22.0
    self.widget._update_lead()
    self.assertEqual(self.widget._parts, [("45", "mph")])
    for _ in range(300):
      self.widget._update_lead()
    self.assertEqual(self.widget._parts, [("49", "mph")])

  def test_new_car_starts_fresh(self):
    self.widget._update_lead()
    self.lead.dRel, self.lead.vLead = 12.0, 5.0
    self.widget._update_lead()
    self.assertEqual(self.widget._parts, [("11", "mph")])

  def test_hidden_without_usable_lead(self):
    for change in (lambda: setattr(self.state, 'lead_speed', False), lambda: setattr(self.lead, 'present', False),
                   lambda: self.sm.valid.update(radarState=False), lambda: self.sm.alive.update(radarState=False),
                   lambda: setattr(self.widget, '_project', lambda d, y: None)):
      self.setUp()
      change()
      self.assertFalse(self.widget._update_lead())


if __name__ == "__main__":
  unittest.main()
