import copy

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.volvo.values import DBC

GAS_PRESSED_THRESHOLD = 5.0  # %, matches safety raw threshold of 50 (0.1 %/bit)


class CarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["TCM0"]["GearShifter"]

    self.pscm1 = {}
    self.pscm1_valid = False
    self.cc_buttons = {}
    self.cc_buttons_valid = False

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

    # Steering. There is no known driver torque signal; the EPS handles driver override itself.
    ret.steeringAngleDeg = cp.vl["PSCM1"]["SteeringAngleServo"]
    ret.steeringTorqueEps = cp.vl["PSCM1"]["LKATorque"]
    ret.steeringPressed = False

    # Gear
    can_gear = int(cp.vl["TCM0"]["GearShifter"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    # Body
    ret.leftBlinker = cp.vl["MiscCarInfo"]["TurnSignal"] == 1
    ret.rightBlinker = cp.vl["MiscCarInfo"]["TurnSignal"] == 3
    ret.seatbeltUnlatched = cp.vl["SRS1"]["DriverSeatBelt"] == 0
    ret.doorOpen = False  # no door signal known

    # Stock ACC state comes from the camera (FSM), on bus 2 once the relay is closed
    ret.cruiseState.available = bool(cp_cam.vl["FSM0"]["ACCStatusOnOff"])
    ret.cruiseState.enabled = bool(cp_cam.vl["FSM0"]["ACCStatusActive"])
    ret.cruiseState.speed = cp.vl["ACC"]["SpeedTargetACC"] * CV.KPH_TO_MS

    # Stock messages the controller forwards or modifies
    self.pscm1 = copy.copy(cp.vl["PSCM1"])
    self.pscm1_valid = cp.ts_nanos["PSCM1"]["SteeringAngleServo"] > 0
    self.cc_buttons = copy.copy(cp.vl["CCButtons"])
    self.cc_buttons_valid = cp.ts_nanos["CCButtons"]["byte0"] > 0

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
