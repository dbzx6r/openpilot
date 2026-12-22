import unittest

from opendbc.can import CANPacker
from openpilot.cereal import log
from openpilot.tools.wrx.shift_log import DB, analyze


class TestShiftLog(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DB)
    self.events = []

  def sample(self, ms, gear=0, clutch=False, neutral=False, speed=70, brake=False, direction=1, reverse=False):
    e = log.Event.new_message(valid=True, logMonoTime=1_000_000_000 + ms * 1_000_000)
    frames = (
      ("Throttle", 0, {"Neutral": neutral}), ("BodyInfo", 0, {}), ("BSD_RCTA", 0, {"WRX_Reverse": reverse}),
      ("Cruise_Status", 1, {"Clutch_Depressed": clutch, "WRX_Gear_Indicator": gear}),
      ("Wheel_Speeds", 1, dict.fromkeys(("FL", "FR", "RL", "RR"), speed)),
      ("WRX_Direction", 1, {f"State_{i}": direction for i in range(1, 5)}), ("Brake_Status", 1, {"Brake": brake}),
    )
    for f, args in zip(e.init("can", len(frames)), frames, strict=True):
      f.address, f.dat, f.src = self.packer.make_can_msg(*args)
    self.events.append(e)

  def send(self, ms, owner):
    e = log.Event.new_message(valid=True, logMonoTime=1_000_000_000 + ms * 1_000_000)
    f = e.init("sendcan", 1)[0]
    f.address, f.dat, f.src = self.packer.make_can_msg("ES_LKAS_ANGLE", 0, {"LKAS_Request": owner != "inactive"})
    f.wrxMadsRequest, f.wrxCruiseRequest = owner == "mads", owner == "cruise"
    self.events.append(e)

  def start(self):
    self.sample(0, gear=3)
    self.sample(50, gear=3)
    self.send(90, "mads")
    self.sample(100, gear=3, clutch=True)
    self.sample(150, clutch=True, neutral=True)

  def test_double_clutch_and_delayed_indicator(self):
    self.start()
    self.sample(200, neutral=True)
    self.send(210, "inactive")
    self.sample(300, clutch=True, neutral=True)
    self.sample(400, clutch=True)
    self.sample(500)
    self.sample(600)
    self.sample(700, gear=2)
    self.send(703, "inactive")
    self.send(723, "mads")
    row, = analyze(self.events)
    self.assertEqual(row["outcome"], "change")
    self.assertEqual(row["durationMs"], 600)
    self.assertIsNone(row["timerFailedMs"])
    self.assertEqual(row["timerClutchDownMs"], 300)
    self.assertEqual(row["rawMotionClutchDownMs"], 300)
    self.assertEqual(row["neutralClutchUpMs"], 100)
    self.assertEqual(row["gearWaitMs"], 200)
    self.assertEqual(row["recordedFrames"], 1)
    self.assertEqual(row["recordedActive"], 0)
    self.assertEqual(row["firstMadsAfterGearMs"], 23)

  def test_stop_shares_shift_prefix(self):
    self.start()
    self.sample(200, clutch=True, neutral=True, brake=True)
    self.sample(250, clutch=True, neutral=True)
    self.sample(300, neutral=True)
    self.sample(400, neutral=True, speed=0)
    row, = analyze(self.events)
    self.assertEqual(row["outcome"], "stop")
    self.assertEqual(row["timerClutchDownMs"], 200)
    self.assertEqual(row["rawMotionClutchDownMs"], 100)
    self.assertIsNone(row["gearWaitMs"])
    self.assertIsNone(row["firstMadsAfterGearMs"])

  def test_timeout_cannot_restart_on_second_press_or_acc(self):
    self.start()
    self.sample(200, neutral=True)
    self.sample(350, clutch=True)
    self.sample(450, gear=4)
    self.send(460, "cruise")
    self.send(480, "mads")
    row, = analyze(self.events)
    self.assertEqual(row["timerFailedMs"], 250)
    self.assertEqual(row["timerClutchDownMs"], 100)
    self.assertIsNone(row["firstMadsAfterGearMs"])

  def test_prior_braking_and_terminal_direction(self):
    self.sample(0, gear=3)
    self.sample(50, gear=3, brake=True)
    self.sample(100, clutch=True)
    self.sample(150, gear=4, direction=3)
    row, = analyze(self.events)
    self.assertTrue(row["brakeBeforeEntry"])
    self.assertFalse(row["brakeAtEntry"] or row["forwardThroughout"])
    self.assertEqual(row["rawMotionClutchDownMs"], 0)

  def test_held_clutch_timeout(self):
    self.start()
    for t in range(200, 3200, 100):
      self.sample(t, clutch=True)
    self.sample(3200, gear=4)
    row, = analyze(self.events)
    self.assertEqual(row["timerFailedMs"], 3000)
    self.assertEqual(row["timerClutchDownMs"], 3000)

  def test_incomplete_or_invalid_window(self):
    for reason in ("missing", "gap", "reverse", "checksum", "counter", "invalid"):
      with self.subTest(reason=reason):
        self.events.clear()
        self.start()
        if reason != "missing":
          self.sample(320 if reason == "gap" else 200, clutch=True, reverse=reason == "reverse")
          if reason == "checksum":
            self.events[-1].can[3].dat = bytes(8)
          elif reason == "counter":
            self.events[-1].can[3].dat = self.events[-2].can[3].dat
          elif reason == "invalid":
            self.events[-1].valid = False
          self.sample(350, gear=4)
        self.assertEqual(analyze(self.events), [])
