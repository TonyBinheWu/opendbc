"""Opt-in OEM cluster overlay, inspired by carrot-wip bc8eb4c2.

Keep original bytes, faults, sounds, object geometry and counters. Never control
steering/braking or manufacture targets. Requires matching Panda RX-sync support.
"""

import math
import time

from opendbc.can.packer import set_value
from opendbc.can.parser import get_raw_value
from opendbc.car.hyundai.hyundaicanfd import CanBus

DISPLAY_FLAG = 1 << 30
SAFETY_FLAG = 1 << 14
SORENTO_SAFETY_FLAG = 1 << 15
MESSAGES = {0x161: "CCNC_0x161", 0x162: "CCNC_0x162", 0x1E0: "LFAHDA_CLUSTER", 0x1EA: "ADRV_0x1ea", 0x200: "ADRV_0x200"}
MAX_SOURCE_AGE_NS = 150_000_000


def supported(CP):
  from opendbc.car.hyundai.values import HyundaiFlags

  return bool(
    CP.flags & HyundaiFlags.FORMOSA_CLUSTER_AVAILABLE
    and CP.flags & HyundaiFlags.CANFD
    and CP.flags & HyundaiFlags.CANFD_CAMERA_SCC
    and not CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
  )


def configure(CP, enabled):
  from opendbc.car import structs

  if CP.brand != "hyundai":
    return
  CP.flags &= ~DISPLAY_FLAG
  for cfg in CP.safetyConfigs:
    cfg.safetyParam &= ~(SAFETY_FLAG | SORENTO_SAFETY_FLAG)
  if enabled and supported(CP) and not CP.dashcamOnly and CP.safetyConfigs and CP.safetyConfigs[-1].safetyModel == structs.CarParams.SafetyModel.hyundaiCanfd:
    CP.flags |= DISPLAY_FLAG
    CP.safetyConfigs[-1].safetyParam |= SAFETY_FLAG
    if sorento_display(CP):
      CP.safetyConfigs[-1].safetyParam |= SORENTO_SAFETY_FLAG


def sorento_display(cp):
  from opendbc.car.hyundai.values import HyundaiFlags

  return cp.carFingerprint == "KIA_SORENTO_2024" and bool(cp.flags & HyundaiFlags.CCNC) and bool(cp.flags & DISPLAY_FLAG)


def sorento_hud(address, value, CP, CC, CS, context, now):
  """Display only current observations. Keep the stock traffic signs, alerts and other object classes."""
  out = CS.out
  if not out.canValid:
    return {}
  hud = context.clusterHud if context is not None else None

  def fresh(stamp, age):
    return stamp > 0 and 0 <= now - stamp <= age

  active, cruise = bool(CC.latActive), bool(CC.longActive or out.cruiseState.enabled)
  available = bool(out.cruiseState.available or cruise)
  changes = {}
  radar = hud and fresh(hud.radarTime, 300_000_000)

  def target(lead):
    if radar and lead.status and (lead.radar or lead.modelProb >= 0.5) and 0.1 <= lead.dRel <= 204.5 and -6.3 <= lead.yRel <= 6.3:
      return round(lead.dRel, 1), round(-lead.yRel, 1)
    return None

  lead = target(context.leadOne) if radar else None
  if address == 0x161:
    model = hud and fresh(hud.modelTime, 350_000_000)
    direction = hud.changing if model and active else 0
    if value("BACKGROUND") not in (4, 6):
      changes["BACKGROUND"] = 1 if cruise else 3 if active else 7
    changes.update(
      LKA_ICON=4 if active else 3 if available else 0,
      HDA_ICON=2 if active and cruise else 1 if available else 0,
      CAR_CIRCLE=1 if cruise else 0,
      LCA_LEFT_ARROW=2 if CC.leftBlinker or direction < 0 else 0,
      LCA_RIGHT_ARROW=2 if CC.rightBlinker or direction > 0 else 0,
    )
    if hud and fresh(hud.navTime, 3_000_000_000) and hud.navigating:
      changes["NAV_ICON"] = 2 if cruise else 1
    if model:
      for side, offset, blind, depart, sign in (
        ("LEFT", hud.leftLine, out.leftBlindspot, CC.hudControl.leftLaneDepart, -1),
        ("RIGHT", hud.rightLine, out.rightBlindspot, CC.hudControl.rightLaneDepart, 1),
      ):
        visible = 0.3 < sign * offset < 4.0
        changes["LANELINE_" + side] = (4 if depart or blind else 6 if direction == sign else 2) if visible else 1
        changes["LCA_" + side + "_ICON"] = (1 if blind else 2 if direction == sign else 4) if active and visible else 0
      width = hud.rightLine - hud.leftLine
      if 2.4 <= width <= 5 and hud.leftLine < 0 < hud.rightLine:
        left = max(0, min(30, round(-30 * hud.leftLine / width)))
        changes.update(LANELINE_LEFT_POSITION=left, LANELINE_RIGHT_POSITION=30 - left)
    if active and math.isfinite(out.steeringAngleDeg):
      turn = max(-15, min(15, round(out.steeringAngleDeg / 3)))
      # This DBC represents Carrot's direction bit and four magnitude bits as one signed, offset signal.
      changes["LANELINE_CURVATURE"] = 15 + turn if turn >= 0 else abs(turn) - 2
    if CP.openpilotLongitudinalControl:
      distance = lead[0] if lead else value("TARGET_DISTANCE") if value("TARGET") and 0.1 <= value("TARGET_DISTANCE") <= 204.5 else 0
      changes.update(
        TARGET=int(cruise and distance > 0),
        TARGET_DISTANCE=distance,
        DISTANCE_LEAD=(2 if cruise else 1) if distance else 0,
        DISTANCE_CAR=2 if cruise else int(available),
        DISTANCE_SPACING=int(cruise),
        SETSPEED=3 if cruise else int(available),
        SETSPEED_HUD=3 if cruise else int(available),
      )
      speed = CC.hudControl.setSpeed * (3.6 if CS.is_metric else 2.2369363)
      if available and math.isfinite(speed) and 0 < speed < 255:
        changes["SETSPEED_SPEED"] = round(speed)
  elif address == 0x162:
    second = target(context.leadTwo) if radar else None
    if lead and second and abs(lead[0] - second[0]) < 3 and abs(lead[1] - second[1]) < 1:
      second = None
    for kind, measured in (("LEAD", lead), ("LEAD_ALT", second)):
      # Stock radar knows the class of its target. Fill an empty slot only from a fresh radar/model track.
      if measured and not value(kind):
        distance, lateral = measured
        changes.update({kind: 4 if cruise else 3, kind + "_DISTANCE": distance, kind + "_LATERAL": (round(lateral * 10) % 128) / 10})
    for side in ("LEFT", "RIGHT"):
      for kind, distance, maximum in (
        ("LEAD_" + side, "LEAD_" + side + "_DISTANCE", 204.6),
        ("LEAD_" + side + "_REAR_STATUS", "LEAD_" + side + "_REAR_DISTANCE", 25.5),
      ):
        if value(kind) == 0 and 0 < value(distance) < maximum:
          changes[kind] = 3
  elif address == 0x200 and CP.openpilotLongitudinalControl and cruise:
    # On this Sorento the low three bits of byte four are the factory TauGapSet display field.
    bars = CC.hudControl.leadDistanceBars
    if 1 <= bars <= 4:
      changes["SET_ME_3A"] = (int(value("SET_ME_3A")) & 0xF8) | bars
  return changes


def checksum(dbc, address, data):
  msg = dbc.addr_to_msg[address]
  sig = msg.sigs["CHECKSUM"]
  return sig.calc_checksum(address, sig, bytearray(data))


def overlay(dbc, address, raw, changes):
  """Patch only explicitly named bits, preserving every other raw OEM bit."""
  msg = dbc.addr_to_msg[address]
  data = bytearray(raw)
  for name, value in changes.items():
    sig = msg.sigs[name]
    integer = int(math.floor((value - sig.offset) / sig.factor + 0.5))
    set_value(data, sig, integer)
  set_value(data, msg.sigs["CHECKSUM"], checksum(dbc, address, data))
  return bytes(data)


class ClusterDisplay:
  def __init__(self):
    self.counters = {}

  def messages(self, parser, CP, CC, CS, lfa_icon, now=None, context=None):
    if not CP.flags & DISPLAY_FLAG or not supported(CP):
      return []
    now = time.monotonic_ns() if now is None else now
    output = []
    for address in MESSAGES:
      item = parser.raw_messages.get(address)
      if item is None:
        continue
      received, raw = item
      msg = parser.dbc.addr_to_msg[address]
      if not 0 <= now - received < MAX_SOURCE_AGE_NS or len(raw) != msg.size:
        continue
      if int.from_bytes(raw[:2], "little") != checksum(parser.dbc, address, raw):
        continue
      # Publish each original snapshot at most once, including counter wrap.
      if self.counters.get(address) == (received, raw[2]):
        continue
      self.counters[address] = received, raw[2]

      def value(name, msg=msg, raw=raw):
        sig = msg.sigs[name]
        integer = get_raw_value(raw, sig)
        if sig.is_signed and integer & (1 << (sig.size - 1)):
          integer -= 1 << sig.size
        return integer * sig.factor + sig.offset

      changes = {}
      if address == 0x161:
        hud = CC.hudControl
        active = bool(CC.latActive)
        changes.update(
          LFA_ICON=2 if active else 1 if lfa_icon else 0,
          CENTERLINE=1 if active else 0,
          LCA_LEFT_ARROW=2 if CC.leftBlinker else 0,
          LCA_RIGHT_ARROW=2 if CC.rightBlinker else 0,
        )
        for side, visible, depart, blind in (
          ("LEFT", hud.leftLaneVisible, hud.leftLaneDepart, CS.out.leftBlindspot),
          ("RIGHT", hud.rightLaneVisible, hud.rightLaneDepart, CS.out.rightBlindspot),
        ):
          changes["LANELINE_" + side] = 4 if visible and (depart or blind) else 2 if visible else 0
        if CP.openpilotLongitudinalControl:
          enabled = bool(CC.longActive)
          changes.update(SETSPEED=3 if enabled else 1, SETSPEED_HUD=2 if enabled else 1, DISTANCE=min(4, max(0, int(hud.leadDistanceBars))))
          speed = CS.out.vCruiseCluster * (1 if CS.is_metric else 1 / 1.609344)
          if math.isfinite(speed) and 0 < speed < 255:
            changes["SETSPEED_SPEED"] = round(speed)
      elif address == 0x162:
        # Translate known box types to cars only when real OEM geometry exists.
        # Hidden objects and all existing truck/person/bicycle classes stay intact.
        for kind, distance in (
          ("LEAD", "LEAD_DISTANCE"),
          ("LEAD_ALT", "LEAD_ALT_DISTANCE"),
          ("LEAD_LEFT", "LEAD_LEFT_DISTANCE"),
          ("LEAD_RIGHT", "LEAD_RIGHT_DISTANCE"),
          ("LEAD_LEFT_REAR_STATUS", "LEAD_LEFT_REAR_DISTANCE"),
          ("LEAD_RIGHT_REAR_STATUS", "LEAD_RIGHT_REAR_DISTANCE"),
        ):
          if value(kind) in (1, 2) and 0 < value(distance) < 204.6:
            changes[kind] = value(kind) + 2
      elif address == 0x1E0:
        changes.update(LFA_ICON=2 if CC.latActive else 0)
        if CP.openpilotLongitudinalControl:
          changes["HDA_ICON"] = 1 if CC.longActive else 0
      if sorento_display(CP):
        if not CS.out.canValid:
          changes.clear()
        elif address in (0x161, 0x162, 0x200):
          changes.update(sorento_hud(address, value, CP, CC, CS, context, now))
      output.append((address, overlay(parser.dbc, address, raw, changes), CanBus(CP).ECAN))
    return output
