"""WRX alert selection with passive CAN inputs and no device or messaging sockets."""
import unittest
from typing import cast
from unittest.mock import MagicMock

from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.sunnypilot.mads.tests import test_wrx_mads


class TestWrxAlerts(unittest.TestCase):
  def test_eyesight_request_supersedes_engagement(self):
    # Four observed camera requests followed ACC activation by 40 or 50 ms,
    # while the 200 ms engagement sound was still selected.
    for delay, selection_first in ((4, False), (5, False), (25, False), (4, True)):
      with self.subTest(delay=delay, selection_first=selection_first):
        policy = test_wrx_mads.TestWrxMads()
        policy.setUp()
        policy.ci.CS.update(policy.ci.can_parsers)
        # Supply update_alerts with the policy fixture instead of opening
        # the real daemon's sockets in SelfdriveD.__init__.
        sd = cast(SelfdriveD, policy.sd)
        sd.sm = MagicMock()
        sd.AM = AlertManager()
        sd.personality = log.LongitudinalPersonality.standard
        sd.is_metric = True
        takeover = 4 + delay
        for frame in range(1, takeover + 3):
          sd.sm.frame = frame
          _, batch = policy.wrx_sample(frame, main=frame >= 2, cancel=frame == 2, acc=frame >= 4, brake=False,
                                       selection=int(selection_first and frame >= takeover), camera=frame == takeover + int(selection_first))
          cs, _ = policy.ci.update([(frame * 10_000_000, batch)])
          cs.steerFaultPermanent = frame == takeover + 2
          policy.step(cs)
          SelfdriveD.update_alerts(sd, cs)
          if frame == 4:
            self.assertEqual(sd.AM.current_alert.alert_type, "pcmEnable/enable")
          elif frame in (takeover, takeover + 1):
            self.assertTrue(sd.enabled)
            self.assertFalse(policy.mads.active)
            self.assertEqual(sd.AM.current_alert.alert_type, "manualSteeringRequired/userDisable")
          elif frame == takeover + 2:
            self.assertEqual(sd.AM.current_alert.alert_type, "steerUnavailable/immediateDisable")
