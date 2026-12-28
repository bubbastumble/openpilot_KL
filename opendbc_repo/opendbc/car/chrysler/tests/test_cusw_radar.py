import math
import re
import unittest
from pathlib import Path

from opendbc.can import CANParser
from opendbc.car import Bus, CanData, gen_empty_fingerprint, structs
from opendbc.car.chrysler import aol_contract
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.radar_interface import RADAR_MSGS_C, RADAR_MSGS_D
from opendbc.car.chrysler.values import CAR, DBC

DBC_DIR = Path(__file__).resolve().parents[3] / "dbc"

# Real Bus 1 cycle captured from 00000066--54f41e0aac--480:
# - Track 0: LONG_DIST = 3305 * 0.0625 = 206.5625 m (>128 m), AZIMUTH_ANGLE = +1.85 deg (right), REL_SPEED = -29.5 m/s
# - Track 1: LONG_DIST = 2377 * 0.0625 = 148.5625 m, AZIMUTH_ANGLE = -7.55 deg (left), REL_SPEED = -29.5 m/s
# - Tracks 2..9: empty (LONG_DIST = 0)
SAMPLE_RADAR_CYCLE = (
  (0x2A2, "001e818a060952ad"),
  (0x2A4, "0016c18a0a0d5bea"),
  (0x2A6, "0000c0000000573b"),
  (0x2A8, "0000c0000000573b"),
  (0x2AA, "0000c0000000573b"),
  (0x2AC, "0000c0000000573b"),
  (0x2AE, "0000c0000000573b"),
  (0x2B0, "0000c0000000573b"),
  (0x2B2, "0000c0000000573b"),
  (0x2B4, "0000c0000000573b"),
  (0x2C2, "0000044a0ce95004"),
  (0x2C4, "000002d2094950dc"),
  (0x2C6, "00000000000050d4"),
  (0x2C8, "00000000000050d4"),
  (0x2CA, "00000000000050d4"),
  (0x2CC, "00000000000050d4"),
  (0x2CE, "00000000000050d4"),
  (0x2D0, "00000000000050d4"),
  (0x2D2, "00000000000050d4"),
  (0x2D4, "00000000000050d4"),
)


def _signal_bits_motorola(start_bit: int, length: int) -> set[int]:
  bits = set()
  pos = start_bit
  for _ in range(length):
    bits.add(pos)
    if pos % 8 == 0:
      pos += 15
    else:
      pos -= 1
  return bits


def _assert_no_dbc_overlaps(testcase: unittest.TestCase, dbc_path: Path):
  bo_re = re.compile(r"^BO_\s+(\d+)\s+(\S+)\s*:\s*(\d+)\s+(\S+)$")
  sg_re = re.compile(r"^\s+SG_\s+(\S+)\s*:\s*(\d+)\|(\d+)@([01])([+-])\s+\(([^,]+),([^)]+)\)\s+\[([^|]+)\|([^\]]+)\]")
  cur_msg = None
  cur_dlc = 0
  used_bits: dict[int, str] = {}
  msg_count = 0

  for line in dbc_path.read_text(encoding="utf-8").splitlines():
    bo = bo_re.match(line)
    if bo:
      cur_msg = (int(bo.group(1)), bo.group(2))
      cur_dlc = int(bo.group(3))
      used_bits = {}
      msg_count += 1
      continue
    sg = sg_re.match(line)
    if sg and cur_msg is not None:
      name, start, length, endian = sg.group(1), int(sg.group(2)), int(sg.group(3)), sg.group(4)
      testcase.assertEqual(endian, "0", f"{dbc_path.name} {cur_msg[1]}.{name} expected Motorola (@0)")
      bits = _signal_bits_motorola(start, length)
      for b in bits:
        testcase.assertTrue(0 <= b < cur_dlc * 8, f"{dbc_path.name} {cur_msg[1]}.{name} bit {b} out of bounds for DLC {cur_dlc}")
        testcase.assertNotIn(b, used_bits, f"{dbc_path.name} {cur_msg[1]} bit {b} overlaps: {used_bits.get(b)} vs {name}")
        used_bits[b] = name
  testcase.assertGreater(msg_count, 0)


class TestCuswRadar(unittest.TestCase):
  def test_dbc_syntax_and_zero_bit_overlaps(self):
    _assert_no_dbc_overlaps(self, DBC_DIR / "chrysler_cusw_private_fusion.dbc")
    _assert_no_dbc_overlaps(self, DBC_DIR / "chrysler_cusw.dbc")

  def test_cusw_radar_enabled_and_aol_qualified(self):
    cp = CarInterface.get_params(CAR.JEEP_CHEROKEE_5TH_GEN, gen_empty_fingerprint(), [], False, False, False)
    self.assertEqual(DBC[CAR.JEEP_CHEROKEE_5TH_GEN][Bus.radar], "chrysler_cusw_private_fusion")
    self.assertFalse(cp.radarUnavailable)
    self.assertTrue(aol_contract.qualified(cp))

    marked = CarInterface.get_params(CAR.JEEP_CHEROKEE_5TH_GEN, gen_empty_fingerprint(), [], False, False, False)
    marked.alternativeExperience = aol_contract.CHRYSLER_AOL_EXPERIENCE
    self.assertTrue(aol_contract.qualified(marked, marked_only=True))

  def test_pacifica_unchanged(self):
    cp = CarInterface.get_params(CAR.CHRYSLER_PACIFICA_2018_HYBRID, gen_empty_fingerprint(), [], False, False, False)
    self.assertEqual(DBC[CAR.CHRYSLER_PACIFICA_2018_HYBRID][Bus.radar], "chrysler_pacifica_2017_hybrid_private_fusion")
    self.assertTrue(cp.radarUnavailable)
    ri = CarInterface.RadarInterface(cp)
    self.assertFalse(ri.is_cusw)
    self.assertEqual(ri.rcp.message_states[RADAR_MSGS_C[0]].frequency, 20)

  def test_cusw_real_cycle_replay(self):
    cp = CarInterface.get_params(CAR.JEEP_CHEROKEE_5TH_GEN, gen_empty_fingerprint(), [], False, False, False)
    ri = CarInterface.RadarInterface(cp)
    self.assertTrue(ri.is_cusw)
    self.assertIsNotNone(ri.rcp)
    self.assertEqual(ri.rcp.message_states[RADAR_MSGS_C[0]].frequency, 25)
    self.assertEqual(ri.rcp.message_states[RADAR_MSGS_D[0]].frequency, 25)

    packets = [(0, [CanData(addr, bytes.fromhex(hx), 1) for addr, hx in SAMPLE_RADAR_CYCLE])]
    rr = ri.update(packets)
    self.assertIsNotNone(rr)
    self.assertFalse(rr.errors.canError)

    pts = {p.trackId: p for p in rr.points}
    self.assertEqual(set(pts.keys()), {0, 1})

    t0 = pts[0]
    self.assertAlmostEqual(t0.dRel, 206.5625, places=4)
    self.assertAlmostEqual(t0.yRel, -206.5625 * math.sin(math.radians(1.85)), places=4)
    self.assertLess(t0.yRel, 0.0)  # right-of-center -> negative yRel
    self.assertAlmostEqual(t0.vRel, -29.5, places=4)
    self.assertTrue(t0.deprecated.measured)

    t1 = pts[1]
    self.assertAlmostEqual(t1.dRel, 148.5625, places=4)
    self.assertAlmostEqual(t1.yRel, -148.5625 * math.sin(math.radians(-7.55)), places=4)
    self.assertGreater(t1.yRel, 0.0)  # left-of-center -> positive yRel
    self.assertAlmostEqual(t1.vRel, -29.5, places=4)
    self.assertTrue(t1.deprecated.measured)

    # Bad checksum packet must not clobber valid track 0
    bad_c1 = bytearray(bytes.fromhex("0000044a0ce95004"))
    bad_c1[7] ^= 0xFF
    bad_packets = [(40_000_000, [
      CanData(0x2C2, bytes(bad_c1), 1),
      CanData(0x2D4, bytes.fromhex("00000000000050d4"), 1),
    ])]
    self.assertAlmostEqual(ri.pts[0].dRel, 206.5625, places=4)
    _ = ri.update(bad_packets)
    self.assertAlmostEqual(ri.pts[0].dRel, 206.5625, places=4)

  def test_cusw_dbc_acc_hud_and_control_signals(self):
    cp_pt = CANParser("chrysler_cusw", [("ACC_HUD", 0), ("ACC_CONTROL", 0)], 0)
    self.assertEqual(cp_pt.dbc.name_to_msg["ACC_HUD"].size, 8)
    hud_frame = bytes([0x80, 0x64, 0x00, 0x00, 0x03, 0x50, 0x00, 0x00])
    cp_pt.update([(0, [CanData(0x3EE, hud_frame, 0)])])
    self.assertEqual(cp_pt.vl["ACC_HUD"]["ACC_STATE"], 8)

    for sig in ("BRAKE_PREFILL", "POWERTRAIN_TORQUE_ENABLE", "ACC_MAX_GEAR"):
      self.assertIn(sig, cp_pt.dbc.name_to_msg["ACC_CONTROL"].sigs)
    self.assertEqual(len(RADAR_MSGS_C), 10)
    self.assertEqual(len(RADAR_MSGS_D), 10)
    self.assertEqual(structs.RadarData.RadarPoint().deprecated.measured, False)
