import threading
from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import log, messaging
from openpilot.cereal.messaging import SubMaster, PubMaster
from openpilot.selfdrive.ui.soundd import QUIET_MODE_MUTED, SELFDRIVE_STATE_TIMEOUT, Soundd, check_selfdrive_timeout_alert

AudibleAlert = log.SelfdriveState.AudibleAlert


class TestSoundd(OpenpilotTestCase):
  def test_check_selfdrive_timeout_alert(self, mocker):
    sm = SubMaster(['selfdriveState'])
    pm = PubMaster(['selfdriveState'])

    cs = messaging.new_message('selfdriveState')
    cs.selfdriveState.enabled = True
    threading.Timer(0.01, pm.send, args=("selfdriveState", cs)).start()
    sm.update(100)
    assert sm.updated['selfdriveState']

    sm.recv_time['selfdriveState'] = 0
    clock = mocker.patch("openpilot.selfdrive.ui.soundd.time.monotonic", return_value=SELFDRIVE_STATE_TIMEOUT)
    assert not check_selfdrive_timeout_alert(sm)

    clock.return_value = SELFDRIVE_STATE_TIMEOUT + 0.1
    assert check_selfdrive_timeout_alert(sm)

    clock.return_value = SELFDRIVE_STATE_TIMEOUT + 10
    assert not check_selfdrive_timeout_alert(sm)

  def test_quiet_mode_only_mutes_routine_sounds(self):
    for name, value in AudibleAlert.schema.enumerants.items():
      for quiet in (False, True):
        played = []
        sound = SimpleNamespace(quiet_mode=quiet, update_alert=played.append)
        state = log.SelfdriveState.new_message(alertSound=name).as_reader()
        sm = type("SM", (dict, ), {"updated": {"selfdriveState": True}})(selfdriveState=state)
        Soundd.get_audible_alert(sound, sm)
        muted = quiet and name in ("engage", "disengage", "refuse")
        assert played == [AudibleAlert.none if muted else value], (name, quiet)
    assert len(QUIET_MODE_MUTED) == 3

  # TODO: add test with micd for checking that soundd actually outputs sounds
