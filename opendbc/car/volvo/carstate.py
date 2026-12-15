import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.volvo.values import DBC


def cluster_set_speed(can_kph: float) -> float:
  """Set speed shown on the cluster from SpeedTargetACC, which reads 1 - 2 km/h above it (47 at 45, 52 at 50,
  56.5 to 81.5 at 55 to 80, 96 at 95, 106 at 105). The + and - buttons step through multiples of 5, so take
  the multiple of 5 in that range when there is one."""
  if can_kph <= 2.:
    return 0.
  step = math.ceil((can_kph - 2.) / 5.) * 5.
  return step if step <= can_kph - 1. else float(round(can_kph - 1.5))


GAS_PRESSED_THRESHOLD = 5.0  # %, matches safety raw threshold of 50 (0.1 %/bit)

ButtonType = structs.CarState.ButtonEvent.Type
# Steering wheel cruise buttons in CCButtons, all confirmed on the V40 2018
BUTTONS = {
  "ACCOnOffBtn": ButtonType.mainCruise,
  "ACCSetBtn": ButtonType.accelCruise,
  "ACCMinusBtn": ButtonType.decelCruise,
  "ACCResumeBtn": ButtonType.resumeCruise,
  "TimeGapIncreaseBtn": ButtonType.gapAdjustCruise,
  "TimeGapDecreaseBtn": ButtonType.gapAdjustCruise,
}

# PSCM1.LKAActive while the EPS is following FSM1 requests (13 when idle)
EPS_LKA_ACTIVE = 15
# After a long driver override the EPS can silently stop applying torque: LKAActive stays at 15 but
# LKATorque reads exactly 0 until the request is dropped and re-armed. While steering, exact zeros
# last at most 3 PSCM1 frames (60 ms) on the road; the dropouts seen lasted 15+ s. PSCM1 is 50 Hz, counted per
# received frame. The EPS also gives zero torque while the driver pushes the wheel (parking turns, lane
# changes, 0.4 - 1.4 s), which looked like a dropout: 0.5 s and 1 s raised 25 and then 12 false faults on
# routes 19 - 31, 1.5 s none. 2 s keeps a margin and still catches route4's two real dropouts.
EPS_DROPOUT_FRAMES = 100
# Only frames where the EPS should be pushing count: with the wheel within ~1 deg of the request the EPS
# often outputs exactly 0 for 0.5 s on its own (route18: 33 km/h, 0.6 - 1.4 deg off), which raised a false
# "take control" alert. The real dropouts were 13 - 17 deg off on average.
EPS_DROPOUT_MIN_ERROR_DEG = 2.0

# No driver torque signal is known, so detect the driver by how far the wheel is from our last angle request.
# Normal tracking stays within ~1.5 deg (p90); in tight curves the EPS saturates and lags by up to ~6 deg at
# 55-60 deg requests, hence the relative term. Driver nudges and lane changes reached 3.3-48 deg.
DRIVER_OVERRIDE_MIN_DEG = 3.0
DRIVER_OVERRIDE_REL = 0.15
DRIVER_OVERRIDE_FRAMES = 30  # 0.3 s at 100 Hz


class CarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["TCM0"]["GearShifter"]

    self.pscm1 = {}
    self.pscm1_valid = False
    self.cc_buttons = {}
    self.cc_buttons_valid = False
    self.eps_zero_torque_frames = 0
    self.driver_override_frames = 0

    # Written by the CarController after each FSM1 request, read on the next update
    self.steer_req_angle = 0.
    self.steer_req_active = False

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Speed: same source as safety (VehicleSpeed0, 0x130)
    ret.vEgoRaw = cp.vl["VehicleSpeed0"]["VehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw < 0.01

    # Pedals
    ret.gasPressed = cp.vl["PedalandBrake"]["AccPedal"] > GAS_PRESSED_THRESHOLD
    ret.brakePressed = bool(cp.vl["PedalandBrake"]["BrakePedalActive2"])

    # Steering
    ret.steeringAngleDeg = cp.vl["PSCM1"]["SteeringAngleServo"]
    ret.steeringTorqueEps = cp.vl["PSCM1"]["LKATorque"]

    # Driver override: the wheel stays away from our request. steeringTorque carries the direction
    # (positive = driver steering left), which is all openpilot uses it for here (lane change nudge).
    steer_dev = ret.steeringAngleDeg - self.steer_req_angle
    deviating = abs(steer_dev) > max(DRIVER_OVERRIDE_MIN_DEG, DRIVER_OVERRIDE_REL * abs(self.steer_req_angle))
    self.driver_override_frames = self.driver_override_frames + 1 if self.steer_req_active and deviating else 0
    ret.steeringPressed = self.driver_override_frames >= DRIVER_OVERRIDE_FRAMES
    ret.steeringTorque = steer_dev if ret.steeringPressed else 0.

    # Report a dropout as a temporary fault: controlsd stops lateral, the EPS returns to idle and
    # the fault clears, so the request is re-armed. The driver gets a "take control" alert.
    pscm1 = cp.vl_all["PSCM1"]
    for lka_active, torque, angle in zip(pscm1["LKAActive"], pscm1["LKATorque"], pscm1["SteeringAngleServo"], strict=True):
      if lka_active == EPS_LKA_ACTIVE and torque == 0:
        # near the request, zero torque is not a dropout yet: hold the count without adding to it
        if abs(angle - self.steer_req_angle) > EPS_DROPOUT_MIN_ERROR_DEG:
          self.eps_zero_torque_frames += 1
      else:
        self.eps_zero_torque_frames = 0
    ret.steerFaultTemporary = self.eps_zero_torque_frames > EPS_DROPOUT_FRAMES

    # Gear
    can_gear = int(cp.vl["TCM0"]["GearShifter"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    # Body
    ret.leftBlinker = cp.vl["MiscCarInfo"]["TurnSignal"] == 1
    ret.rightBlinker = cp.vl["MiscCarInfo"]["TurnSignal"] == 3
    ret.seatbeltUnlatched = cp.vl["SRS1"]["DriverSeatBelt"] == 0
    ret.doorOpen = not cp.vl["DIM1"]["DriverDoorClosed"]
    ret.parkingBrake = bool(cp.vl["MiscCarInfo"]["ParkingBrakeOn"])
    ret.espDisabled = bool(cp.vl["DSTC"]["DSTCOff"])

    # Stock ACC state comes from the camera (FSM), on bus 2 once the relay is closed
    ret.cruiseState.available = bool(cp_cam.vl["FSM0"]["ACCStatusOnOff"])
    ret.cruiseState.enabled = bool(cp_cam.vl["FSM0"]["ACCStatusActive"])
    # Red collision warning light and chime from the camera
    ret.stockFcw = cp_cam.vl["FSM0"]["FCWSomething"] != 0
    ret.cruiseState.speed = cp.vl["ACC"]["SpeedTargetACC"] * CV.KPH_TO_MS
    ret.cruiseState.speedCluster = cluster_set_speed(cp.vl["ACC"]["SpeedTargetACC"]) * CV.KPH_TO_MS

    # Traffic sign recognition from the camera: the last speed limit sign seen, held until the next one (0 = none)
    ret_sp.speedLimit = cp_cam.vl["FSM5"]["SpeedSign"] * CV.KPH_TO_MS

    # Stock messages the controller forwards or modifies
    self.pscm1 = copy.copy(cp.vl["PSCM1"])
    self.pscm1_valid = cp.ts_nanos["PSCM1"]["SteeringAngleServo"] > 0
    ret.buttonEvents = [ev for sig, btn in BUTTONS.items()
                        for ev in create_button_events(int(cp.vl["CCButtons"][sig]), int(self.cc_buttons.get(sig, 0)), {1: btn})]
    self.cc_buttons = copy.copy(cp.vl["CCButtons"])
    self.cc_buttons_valid = cp.ts_nanos["CCButtons"]["byte0"] > 0

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
