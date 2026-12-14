import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.volvo.values import DBC

# Delphi ESR 2.5 front radar on bus 1: 64 track slots at 0x500 - 0x53F, all sent every 50 ms
RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 64
TRACK_NAMES = [f"Target{i}" for i in range(1, RADAR_MSG_COUNT + 1)]

# CAN_TX_TRACK_STATUS: 0 = no target, 1 = new, 2 = new updated, 3 = updated, 4 = coasted, 5 = merged,
# 6 = invalid coasted, 7 = new coasted
VALID_STATUSES = (1, 2, 3, 4, 5, 7)
MEASURED_STATUSES = (1, 2, 3)
NEW_STATUSES = (1,)  # a new object took the slot; 2 and 7 are the same object later on
# Most tracks last a single sweep (61% on route15, also in our lane), so report a track only after
# it was valid for this many sweeps in a row (0.15 s), as the V60 port does
MIN_VALID_SWEEPS = 3


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None
  return CANParser(DBC[CP.carFingerprint][Bus.radar], [(name, 20) for name in TRACK_NAMES], 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.updated_messages = set()
    self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1
    self.track_id = 0
    self.valid_sweeps = [0] * RADAR_MSG_COUNT

    self.radar_off_can = CP.radarUnavailable
    self.rcp = get_radar_can_parser(CP)

  def update(self, can_strings):
    if self.radar_off_can or (self.rcp is None):
      return super().update(None)

    self.updated_messages.update(self.rcp.update(can_strings))

    # publish once per full sweep
    if self.trigger_msg not in self.updated_messages:
      return None

    rr = self._update(self.updated_messages)
    self.updated_messages.clear()
    return rr

  def _update(self, updated_messages):
    ret = structs.RadarData()
    if not self.rcp.can_valid:
      ret.errors.canError = True

    for i, name in enumerate(TRACK_NAMES):
      addr = RADAR_START_ADDR + i
      msg = self.rcp.vl[name]
      status = int(msg['CAN_TX_TRACK_STATUS'])
      # bridges and overhead signs are flagged by the radar; never report them as leads
      valid = status in VALID_STATUSES and msg['CAN_TX_TRACK_RANGE'] > 0.5 and not msg['CAN_TX_TRACK_BRIDGE_OBJECT']

      self.valid_sweeps[i] = self.valid_sweeps[i] + 1 if valid else 0

      if self.valid_sweeps[i] >= MIN_VALID_SWEEPS:
        if addr not in self.pts or status in NEW_STATUSES:
          self.pts[addr] = structs.RadarData.RadarPoint()
          self.pts[addr].trackId = self.track_id
          self.track_id += 1

        # On the V40, a positive CAN_TX_TRACK_ANGLE is to the RIGHT while yRel is left-positive: flip it.
        # Oncoming traffic on the left (Taiwan drives on the right) had yRel < 0 in 98% of samples before
        # the flip (routes 19 - 22, 2026-12).
        # Checked against the vision lead on route15: same side in 146 of 151 off-center samples.
        azimuth = math.radians(msg['CAN_TX_TRACK_ANGLE'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['CAN_TX_TRACK_RANGE']
        self.pts[addr].yRel = -math.sin(azimuth) * msg['CAN_TX_TRACK_RANGE']
        self.pts[addr].vRel = msg['CAN_TX_TRACK_RANGE_RATE']
        self.pts[addr].aRel = float('nan')
        self.pts[addr].yvRel = float('nan')
        self.pts[addr].measured = status in MEASURED_STATUSES
      elif addr in self.pts:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret
