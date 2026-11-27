"""KIA_SORENTO_2024 camera SCC and front radar as observed on carrot-wip f902de981."""

from opendbc.can import CANParser
from opendbc.car import structs
from opendbc.car.hyundai.hyundaicanfd import CanBus


DBC_NAME = "hyundai_canfd_sorento_generated"
TRACK_ADDRS = range(0x3A5, 0x3C5)
SCAN_PERIOD_NS = 50_000_000
SCC = 0x1A0


class SorentoRadar:
  def __init__(self, CP, raw_tracks):
    can = CanBus(CP)
    self.camera = CANParser(DBC_NAME, [(SCC, 50)], can.CAM)
    self.tracks = CANParser(DBC_NAME, [(addr, 20) for addr in TRACK_ADDRS], can.ACAN) if raw_tracks else None
    self.previous_lead = None
    self.last_counter = None
    self.last_report_time = None
    self.last_camera_time = 0
    self.silent_updates = 0
    self.points = {}
    self.next_id = 0

  def camera_lead(self, camera_valid):
    stamp = self.camera.ts_nanos[SCC]["COUNTER"]
    if not camera_valid or stamp == self.last_camera_time:
      self.previous_lead = None
      return None
    msg = self.camera.vl[SCC]
    distance, speed = msg["ACC_ObjDist"], msg["ACC_ObjRelSpd"]
    previous = self.previous_lead
    self.previous_lead = (distance, speed) if 0 < distance < 150 else None
    gap = stamp - self.last_camera_time
    self.last_camera_time = stamp
    if self.previous_lead and previous and 0 < gap < 2 * SCAN_PERIOD_NS and abs(distance - previous[0]) <= 3 and abs(speed - previous[1]) <= 1:
      return distance, 0., speed
    return None

  def scan(self, now):
    result = structs.RadarData()
    observations = {}
    if self.last_report_time is not None and now - self.last_report_time >= 2 * SCAN_PERIOD_NS:
      self.points.clear()
      self.previous_lead = None
      self.last_counter = None
    if self.tracks is not None:
      counter = self.tracks.vl[TRACK_ADDRS[-1]]["COUNTER"]
      if counter == self.last_counter:
        return None
      self.last_counter = counter
      # Every slot, including empty ones, shares the sweep counter. Never combine two sweeps.
      if not self.tracks.can_valid or any(self.tracks.vl[a]["COUNTER"] != counter or
                                          not 0 <= now - self.tracks.ts_nanos[a]["COUNTER"] < SCAN_PERIOD_NS for a in TRACK_ADDRS):
        result.errors.canError = True
        self.previous_lead = None
        self.points.clear()
        self.last_report_time = now
        return result
      for slot, address in enumerate(TRACK_ADDRS, start=32):
        msg = self.tracks.vl[address]
        if msg["VALID_CNT"] > 10 and 0 < msg["LONG_DIST"] < 409.55:
          observations[slot] = msg["LONG_DIST"], msg["LAT_DIST"], msg["REL_SPEED"]
    self.last_report_time = now
    stamp = self.camera.ts_nanos[SCC]["COUNTER"]
    camera_valid = bool(stamp and 0 <= now - stamp < 2 * SCAN_PERIOD_NS and self.camera.can_valid)
    lead = self.camera_lead(camera_valid)
    if lead is not None:
      observations[0] = lead
    result.errors.canError = not camera_valid
    for slot in self.points.keys() - observations.keys():
      del self.points[slot]
    for slot, (distance, lateral, speed) in observations.items():
      if slot not in self.points:
        self.points[slot] = structs.RadarData.RadarPoint(trackId=self.next_id)
        self.next_id += 1
      point = self.points[slot]
      point.dRel, point.yRel, point.vRel = distance, lateral, speed
    result.points = list(self.points.values())
    return result

  def update(self, can_strings):
    result = None
    for now, frames in can_strings:
      camera = [f for f in frames if f[2] == self.camera.bus and f[0] == SCC and len(f[1]) == 32]
      camera_updated = self.camera.update([(now, camera)])
      if self.tracks is None:
        if SCC in camera_updated:
          result = self.scan(now)
        continue

      batch = []
      for frame in frames:
        addr, data, bus = frame
        if bus == self.tracks.bus and addr in TRACK_ADDRS and len(data) == 24:
          batch.append(frame)
          if addr == TRACK_ADDRS[-1]:
            if addr in self.tracks.update([(now, batch)]):
              scan = self.scan(now)
              if scan is not None:
                result = scan
            batch = []
      if batch:
        self.tracks.update([(now, batch)])

    self.silent_updates = self.silent_updates + 1 if result is None else 0
    expired = can_strings and self.last_report_time is not None and can_strings[-1][0] - self.last_report_time >= 2 * SCAN_PERIOD_NS
    if self.silent_updates >= 10 or expired:  # card runs at 100 Hz; also report loss if there are no CAN events at all
      result = structs.RadarData()
      result.errors.canError = True
      self.previous_lead = None
      self.points.clear()
      self.last_report_time = None
      self.last_counter = None
      self.silent_updates = 0
    return result
