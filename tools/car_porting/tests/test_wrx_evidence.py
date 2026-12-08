import bz2
import tempfile
import unittest
from pathlib import Path

import zstandard
from opendbc.can.dbc import DBC
from opendbc.can.packer import CANPacker
from opendbc.car import Bus
from openpilot.cereal import log
from tools.car_porting.wrx_evidence import MEASUREMENTS, MESSAGES, STATES, SUBARU_DBC, WRX, evidence


class TestWrxEvidence(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.folder = Path(folder.name)
    self.packer = CANPacker(SUBARU_DBC[WRX][Bus.pt])

  @staticmethod
  def frames(ms, *frames, kind="can", valid=True):
    event = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid)
    for frame, (addr, dat, bus) in zip(event.init(kind, len(frames)), frames, strict=True):
      frame.address, frame.dat, frame.src = addr, dat, bus
    return event.to_bytes()

  def test_saved_segments(self):
    dbc = DBC(SUBARU_DBC[WRX][Bus.pt])
    for name in MESSAGES:
      with self.subTest(name=name):
        defined = dbc.name_to_msg[name].sigs
        assert {"CHECKSUM", *STATES.get(name, ()), *MEASUREMENTS.get(name, {})} <= defined.keys()

    msg = self.packer.make_can_msg
    first = self.folder / "first.zst"
    second = self.folder / "next.bz2"
    init = log.Event.new_message(logMonoTime=10**9)
    init.init("initData").dongleId = "private-dongle"
    params = log.Event.new_message(logMonoTime=10**9)
    cp = params.init("carParams")
    cp.carVin = "private-vin"
    cp.carFw = [
      {"ecu": "fwdCamera", "brand": "subaru", "address": 0x787, "bus": 2, "fwVersion": bytes.fromhex("252108004e0000000000")},
      {"ecu": "engine", "brand": "hyundai", "address": 0x701, "bus": 0, "fwVersion": b"private-firmware"},
      {"ecu": "eps", "brand": "subaru", "address": 0x746, "bus": 1, "fwVersion": b"12345678", "request": [b"\x22\xf1\x90"]},
    ]
    state0 = msg("ES_DashStatus", 2, {"Cruise_State": 0})
    state2 = msg("ES_DashStatus", 2, {"Cruise_State": 2})
    bad_checksum = (state0[0], bytes([state0[1][0] ^ 1]) + state0[1][1:], 2)
    signed = "ES_LKAS_ANGLE"
    first.write_bytes(zstandard.ZstdCompressor().compress(b"".join([
      init.to_bytes(), params.to_bytes(),
      self.frames(1100, state0, msg("ES_Status", 1, {"Cruise_Activated": 1})),
      self.frames(1300, state2, msg(signed, 2, {"LKAS_Request": 1, "LKAS_Output": -7.5})),
      self.frames(1200, state0, msg(signed, 2, {"LKAS_Output": 8.25}), msg("Wheel_Speeds", 1, {"FL": 11.4})),
      self.frames(1400, bad_checksum, (state0[0], b"\x01", 2), (state0[0], state0[1], 0x82)),
      self.frames(1420, state0, valid=False), self.frames(1450, state0, kind="sendcan"),
    ])))
    second.write_bytes(bz2.compress(self.frames(2300, state2)))
    lines = list(evidence([first, second]))
    report = "\n".join(lines)
    assert sum(" bus=2 ES_DashStatus " in line for line in lines) == 3
    assert "+0.100 s  bus=2 ES_DashStatus Cruise_State=0" in report
    assert "+0.300 s  bus=2 ES_DashStatus Cruise_State=2" in report
    assert "+1.300 s  bus=2 ES_DashStatus Cruise_State=2" in report
    assert "bus=1 ES_Status Cruise_Activated=1" in report
    assert "bus=2 ES_LKAS_ANGLE LKAS_Output=-7.5..8.25 deg" in report
    assert "bus=1 Wheel_Speeds FL=11.4..11.4 km/h" in report
    assert "bus=2 skipped 2 candidate frames" in report
    assert "carParams.carFw bus=2 ecu=fwdCamera address=0x787 subAddress=0 version=252108004e0000000000" in report
    assert "version=unreported (8 bytes)" in report
    assert "private" not in report and "3132333435363738" not in report and "bus=130" not in report

  def test_missing_evidence(self):
    path = self.folder / "rlog"
    empty = self.frames(100, kind="sendcan")
    path.write_bytes(empty)
    report = "\n".join(evidence([path]))
    assert "No recorded CAN RX frames" in report
    assert "No Subaru firmware entries" in report
    assert "Cruise_State=0" not in report

    path.write_bytes(self.frames(200, (0x100, bytes(8), 0)))
    report = "\n".join(evidence([path]))
    assert "bus=0 unobserved messages:" in report and "ES_DashStatus" in report
    assert "Cruise_State=0" not in report

    older = self.folder / "older"
    older.write_bytes(empty)
    with self.assertRaisesRegex(ValueError, "chronological order"):
      list(evidence([path, older]))
    with self.assertRaisesRegex(ValueError, "local, regular"):
      list(evidence([self.folder / "missing"]))
