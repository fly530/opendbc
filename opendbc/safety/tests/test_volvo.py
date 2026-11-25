#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerPanda


class TestVolvoC1Safety(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  TX_MSGS = [
    [0x30, 0], [0xd0, 0], [0x160, 0], [0x270, 0], [0x280, 0],
    [0x10, 0], [0xe0, 2], [0x125, 2],
    [0x764, 2], [0x730, 0], [0x726, 0], [0x793, 0], [0x7df, 0], [0x7df, 2],
  ]
  FWD_BUS_LOOKUP = {0: 2, 2: 0}
  FWD_BLACKLISTED_ADDRS = {0: [0x125], 2: [0xd0]}
  STANDSTILL_THRESHOLD = 0.1
  GAS_PRESSED_THRESHOLD = 50

  # Angle steering limits (from modes/volvo.h)
  DEG_TO_CAN = 1.0 / 0.04395
  ANGLE_RATE_BP = [7.0, 17.0, 36.0]
  ANGLE_RATE_UP = [2.0, 0.25, 0.1]
  ANGLE_RATE_DOWN = [2.0, 0.25, 0.1]

  def setUp(self):
    self.packer = CANPackerPanda("volvo_v40_2017_pt")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvoC1, 0)
    self.safety.init_tests()

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"LKAAngleRequest": angle, "LKADirection": 1 if enabled else 0}
    return self.packer.make_can_msg_panda("FSM1", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"SteeringAngleServo": angle}
    return self.packer.make_can_msg_panda("PSCM1", 0, values)

  def _user_brake_msg(self, brake: bool):
    return self.packer.make_can_msg_panda("FSM0", 2, {})

  def _speed_msg(self, speed: float):
    values = {"VehicleSpeed": speed * 3.6}
    return self.packer.make_can_msg_panda("VehicleSpeed", 0, values)

  def _user_gas_msg(self, gas: float):
    values = {"AccPedal": gas}
    return self.packer.make_can_msg_panda("AccPedal", 0, values)

  def _pcm_status_msg(self, enable: bool):
    values = {"ACCStatus": 1 if enable else 0}
    return self.packer.make_can_msg_panda("FSM0", 2, values)


class TestVolvoEucdSafety(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  TX_MSGS = [
    [0x51, 0], [0x260, 0], [0x262, 0], [0x270, 0], [0x31a, 0], [0x3fd, 0],
    [0x246, 2], [0x127, 0],
    [0x764, 2], [0x730, 0], [0x726, 0], [0x793, 0], [0x7df, 0], [0x7df, 2],
  ]
  FWD_BUS_LOOKUP = {0: 2, 2: 0}
  FWD_BLACKLISTED_ADDRS = {0: [0x246], 2: [0x262]}
  GAS_PRESSED_THRESHOLD = 100

  DEG_TO_CAN = 1.0 / 0.04395
  ANGLE_RATE_BP = [7.0, 17.0, 36.0]
  ANGLE_RATE_UP = [2.0, 0.25, 0.1]
  ANGLE_RATE_DOWN = [2.0, 0.25, 0.1]

  def setUp(self):
    self.packer = CANPackerPanda("volvo_v60_2015_pt")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvoEucd, 0)
    self.safety.init_tests()

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"LKAAngleRequest": angle, "LKADirection": 1 if enabled else 0}
    return self.packer.make_can_msg_panda("FSM2", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"SteeringAngleServo": angle}
    return self.packer.make_can_msg_panda("PSCM1", 0, values)

  def _user_brake_msg(self, brake: bool):
    return self.packer.make_can_msg_panda("FSM0", 2, {})

  def _speed_msg(self, speed: float):
    return self.packer.make_can_msg_panda("PSCM1", 0, {})

  def _user_gas_msg(self, gas: float):
    values = {"AccPedal": gas}
    return self.packer.make_can_msg_panda("AccPedal", 0, values)

  def _pcm_status_msg(self, enable: bool):
    values = {"ACCStatus": 6 if enable else 0}
    return self.packer.make_can_msg_panda("FSM0", 2, values)


if __name__ == "__main__":
  unittest.main()
