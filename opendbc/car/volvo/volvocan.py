from opendbc.car.volvo.values import CarControllerParams


def fsm1_checksum(dat: bytes) -> int:
  # Inverted sum of TrqLim, LKASteerDirection and both bytes of the raw LKAAngleReq, carry ignored.
  # Verified against every stock FSM1 frame of a V40 2018 drive.
  angle_raw = ((dat[4] & 0x3F) << 8) | dat[5]
  s = (dat[3] + (dat[7] & 0x03) + angle_raw + (angle_raw >> 8)) & 0xFF
  return s ^ 0xFF


def create_steering_control(packer, apply_angle: float, trq_lim: int, lat_active: bool):
  values = {
    "LKAAngleReq": apply_angle,
    "LKASteerDirection": CarControllerParams.STEER if lat_active else CarControllerParams.STEER_NO,
    "TrqLim": trq_lim if lat_active else 0,
    # constants observed in stock FSM1 frames
    "SET_X_E3": 0xE3,
    "SET_X_B4": 0xB4,
    "SET_X_08": 0x08,
    "SET_X_02": 0x02,
    "SET_X_25": 0x25,
  }

  dat = packer.make_can_msg("FSM1", 0, values)[1]
  values["Checksum"] = fsm1_checksum(dat)
  return packer.make_can_msg("FSM1", 0, values)


def create_pscm_to_camera(packer, pscm1: dict):
  # Panda blocks PSCM1 from reaching the camera (FSM). Forward a copy with the LKA feedback cleared,
  # otherwise the FSM sees torque it didn't request and faults.
  values = {s: pscm1[s] for s in ("byte0", "byte3", "byte4", "byte7", "SteeringAngleServo")}
  values["LKATorque"] = 0
  values["LKAActive"] = int(pscm1["LKAActive"]) & 0xFD
  return packer.make_can_msg("PSCM1", 2, values)


# The buttons in CCButtons. The other bits carry state (byte 6 bit 7, the washer, ...) and are copied as the CEM sends them.
BUTTON_SIGNALS = ("ACCOnOffBtn", "ACCSetBtn", "ACCStopBtn", "ACCResumeBtn", "ACCMinusBtn", "TimeGapIncreaseBtn", "TimeGapDecreaseBtn")


def create_button(packer, cc_buttons: dict, button: str):
  # Copy the stock frame and press one button. Safety allows ACCStopBtn, and ACCSetBtn (+) or ACCMinusBtn (-)
  # only while the stock ACC is engaged. Keeping the state bits makes ours match the CEM's frames.
  values = {s: v for s, v in cc_buttons.items() if s not in BUTTON_SIGNALS}
  values[button] = 1
  return packer.make_can_msg("CCButtons", 0, values)


def create_acc_cancel(packer, cc_buttons: dict):
  return create_button(packer, cc_buttons, "ACCStopBtn")
