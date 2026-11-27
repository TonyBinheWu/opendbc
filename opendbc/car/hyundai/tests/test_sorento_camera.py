import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.sorento_radar import DBC_NAME, SCC, TRACK_ADDRS
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP


def fingerprint(offset=0):
  fp = gen_empty_fingerprint()
  fp[offset].update({0x45: 24, 0xEA: 24, 0xFA: 32, 0x130: 16})
  fp[offset + 1].update(dict.fromkeys(TRACK_ADDRS, 24))
  fp[offset + 1][0x110] = 32  # LKAS_ALT on A-CAN is not a camera-side LKA harness
  fp[offset + 2].update({0x12A: 16, SCC: 32})
  return fp


def params(fp, car=CAR.KIA_SORENTO_2024):
  cp = CarInterface.get_params(car, fp, [], False, False, False)
  return cp, CarInterface.get_params_sp(cp, car, fp, [], False, False, False)


class TestSorentoCamera(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    self.now = 10_000_000_000
    self.cp, self.sp = params(fingerprint())
    self.radar = CarInterface.RadarInterface(self.cp, self.sp)

  def camera(self, counter, distance=45, speed=-20, bus=2):
    return self.packer.make_can_msg(SCC, bus, {"COUNTER": counter, "ACC_ObjDist": distance, "ACC_ObjRelSpd": speed})

  def sweep(self, counter, age=11, bus=1):
    return [self.packer.make_can_msg(addr, bus, {"COUNTER": counter, "VALID_CNT": age if addr == TRACK_ADDRS[0] else 0,
                                                 "LONG_DIST": 34, "LAT_DIST": -1.5, "REL_SPEED": -22})
            for addr in TRACK_ADDRS]

  def test_live_fingerprint_selects_source_and_bus_offset(self):
    for offset in (0, 4):
      fp = fingerprint(offset)
      cp, sp = params(fp)
      self.assertTrue(sp.flags & HyundaiFlagsSP.SORENTO_RADAR_TRACKS)
      ci = CarInterface(cp, sp)
      self.assertEqual((ci.CS.gear_msg_canfd, ci.can_parsers[Bus.pt].bus), ("GEAR", offset))
      radar = ci.RadarInterface(cp, sp)
      rr = radar.update([(self.now, [self.camera(1, bus=offset + 2), *self.sweep(1, bus=offset + 1)])])
      self.assertFalse(rr.errors.canError)
      self.assertEqual(rr.points[0].dRel, 34)

      del fp[offset][0x45]
      cp, sp = params(fp)
      self.assertEqual(CarInterface.CarState(cp, sp).gear_msg_canfd, "GEAR_SHIFTER")
      fp[offset][0x70] = 32
      self.assertEqual(CarInterface.CarState(*params(fp)).gear_msg_canfd, "GEAR_ALT_2")
      fp[offset].update({0x40: 32, 0x45: 24})
      self.assertEqual(CarInterface.CarState(*params(fp)).gear_msg_canfd, "GEAR_ALT")
      for bus, address, size in ((offset + 1, TRACK_ADDRS[-1], 8), (offset + 2, 0x12A, 8)):
        fp[bus][address] = size
        _, sp = params(fp)
        self.assertFalse(sp.flags & HyundaiFlagsSP.SORENTO_RADAR_TRACKS)
      fp = fingerprint(offset)
      fp[offset + 2][0x110] = 32
      self.assertFalse(params(fp)[1].flags & HyundaiFlagsSP.SORENTO_CAMERA_SCC)
    for car in (CAR.KIA_SORENTO_HEV_4TH_GEN, CAR.HYUNDAI_IONIQ_5):
      self.assertFalse(params(fingerprint(), car)[1].flags &
                       (HyundaiFlagsSP.SORENTO_CAMERA_SCC | HyundaiFlagsSP.CANFD_GEARS_69 | HyundaiFlagsSP.SORENTO_RADAR_TRACKS))

  def test_measured_tracks_and_camera_lead_keep_signed_velocity(self):
    first = self.radar.update([(self.now, [self.camera(254), *self.sweep(254)])])
    self.assertFalse(first.errors.canError)
    point = first.points[0]
    self.assertEqual((point.dRel, point.yRel, point.vRel), (34, -1.5, -22))
    for index, counter in enumerate((255, 0), start=1):
      now = self.now + index * 50_000_000
      scan = self.sweep(counter)
      self.assertIsNone(self.radar.update([(now, [self.camera(counter), *scan[:16]])]))
      report = self.radar.update([(now + 4_000_000, scan[16:])])
      self.assertFalse(report.errors.canError)
      self.assertEqual({(p.dRel, p.vRel) for p in report.points}, {(34, -22), (45, -20)})
      self.assertIn(point.trackId, [p.trackId for p in report.points])
    # A new object in a previously empty slot gets a new openpilot track ID.
    rr = self.radar.update([(self.now + 150_000_000, [self.camera(1, 204.6), *self.sweep(1, age=10)])])
    self.assertFalse(rr.errors.canError)
    self.assertFalse(rr.points)
    rr = self.radar.update([(self.now + 200_000_000, [self.camera(2), *self.sweep(2)])])
    self.assertNotEqual(rr.points[0].trackId, point.trackId)

  def test_incomplete_or_corrupt_sweeps_cannot_reuse_stale_slots(self):
    for issue in ("wrong bus", "missing", "short", "checksum", "previous sweep"):
      with self.subTest(issue=issue):
        radar = CarInterface.RadarInterface(self.cp, self.sp)
        radar.update([(self.now, [self.camera(9), *self.sweep(9)])])
        sweep = self.sweep(10)
        addr, data, bus = sweep[0]
        if issue == "wrong bus":
          sweep[0] = (addr, data, 0)
        elif issue == "missing":
          sweep.pop(0)
        elif issue == "short":
          sweep[0] = (addr, data[:-1], bus)
        elif issue == "checksum":
          sweep[0] = (addr, bytes([data[0] ^ 1]) + data[1:], bus)
        else:
          sweep[0] = self.sweep(9)[0]
        rr = radar.update([(self.now + 50_000_000, [self.camera(10), *sweep])])
        self.assertTrue(rr.errors.canError)
        self.assertFalse(rr.points)
    radar = CarInterface.RadarInterface(self.cp, self.sp)
    radar.update([(self.now, [self.camera(9), *self.sweep(9)])])
    rr = radar.update([(self.now + 110_000_000, [self.camera(10)])])
    self.assertTrue(rr.errors.canError)
    self.assertFalse(rr.points)

  def test_without_full_radar_bank_uses_camera_and_rejects_a_jumping_target(self):
    fp = fingerprint()
    del fp[1][TRACK_ADDRS[-1]]
    radar = CarInterface.RadarInterface(*params(fp))
    for i, (distance, speed, expected) in enumerate(((50, -22, False), (50.1, -22.2, True), (60, -22.2, False), (204.6, 0, False))):
      result = radar.update([(self.now + i * 20_000_000, [self.camera(i, distance, speed)])])
      self.assertEqual(bool(result.points), expected)
      self.assertFalse(result.errors.canError)
      if expected:
        self.assertAlmostEqual(result.points[0].vRel, -22.2, places=4)

  def test_transmission_and_camera_fault_have_priority_over_console_and_scc_main(self):
    ci = CarInterface(self.cp, self.sp)
    standard = CANPacker(ci.can_parsers[Bus.pt].dbc_name)
    state, _ = ci.update([(self.now, [])])
    self.assertEqual(state.gearShifter, structs.CarState.GearShifter.unknown)
    for i, (gear, expected, fault) in enumerate(((5, "drive", 0), (7, "reverse", 2), (0, "park", 0))):
      frames = [standard.make_can_msg("GEAR", 0, {"GEAR": gear}), standard.make_can_msg("GEAR_SHIFTER", 0, {"GEAR": 4}),
                standard.make_can_msg("SCC_CONTROL", 2, {"NEW_SIGNAL_1": fault, "MainMode_ACC": 1, "ACCMode": 1})]
      state, _ = ci.update([(self.now + (i + 1) * 20_000_000, frames)])
      self.assertEqual(str(state.gearShifter), expected)
      self.assertEqual(state.accFaulted, bool(fault))
      self.assertEqual(state.cruiseState.available, not fault)

  def test_camera_warnings_survive_outgoing_lfa_and_bad_frames_cannot_clear_them(self):
    ci = CarInterface(self.cp, self.sp)
    packer = CANPacker(ci.can_parsers[Bus.cam].dbc_name)
    output = CANParser(ci.can_parsers[Bus.cam].dbc_name, [("LFA", 100)], 0)
    control, control_sp = structs.CarControl().as_reader(), structs.CarControlSP()
    ci.update([(self.now - 10_000_000, [])])
    prematch = structs.CarControl(latActive=True, actuators={"torque": 1.}).as_reader()
    actuators, sends = ci.apply(prematch, control_sp, self.now - 10_000_000)
    self.assertEqual(actuators.torqueOutputCan, 0)
    self.assertNotIn(0x12A, [addr for addr, _, _ in sends])
    for i, (icon, lane, damaged, expected) in enumerate(((5, 1, False, (4, 1)), (1, 0, True, (4, 1)), (1, 0, False, (0, 0)))):
      now = self.now + i * 10_000_000
      address, data, bus = packer.make_can_msg("LFA", 2, {"LKA_SysIndReq": icon, "LKA_RHLnWrnSta": lane})
      if damaged:
        data = bytes([data[0] ^ 1]) + data[1:]
      ci.update([(now, [(address, data, bus)])])
      _, sends = ci.apply(control, control_sp, now)
      self.assertIn(address, output.update([(now, sends)]))
      msg = output.vl["LFA"]
      self.assertEqual((int(msg["LKA_SysIndReq"]) & 4, msg["LKA_RHLnWrnSta"]), expected)
      self.assertEqual((msg["StrTqReqVal"], msg["ActToiSta"]), (0, 0))
