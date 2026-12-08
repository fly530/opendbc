#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety


class TestVolvoC1Safety(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  TX_MSGS = [
    [0x30, 0], [0xd0, 0], [0x160, 0], [0x270, 0], [0x280, 0],
    [0x10, 0], [0xe0, 2], [0x125, 2],
    [0x764, 2], [0x730, 0], [0x726, 0], [0x793, 0], [0x7df, 0], [0x7df, 2],
  ]
  FWD_BUS_LOOKUP = {0: 2, 2: 0}
  FWD_BLACKLISTED_ADDRS = {0: [0x125], 2: [0xd0]}
  RELAY_MALFUNCTION_ADDRS = {0: (0xd0,), 2: ()}
  STANDSTILL_THRESHOLD = 0.1 / 3.6  # m/s; safety treats > 0.1 km/h as moving
  GAS_PRESSED_THRESHOLD = 50
  STEER_ANGLE_TEST_MAX = 300

  # Angle steering limits (from modes/volvo.h)
  DEG_TO_CAN = 1.0 / 0.04395
  ANGLE_RATE_BP = [7.0, 17.0, 36.0]
  ANGLE_RATE_UP = [2.0, 0.25, 0.1]
  ANGLE_RATE_DOWN = [2.0, 0.25, 0.1]

  def setUp(self):
    self.packer = CANPackerSafety("volvo_v40_2017_pt")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvoC1, 0)
    self.safety.init_tests()

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"LKAAngleReq": angle, "LKASteerDirection": 1 if enabled else 0}
    return self.packer.make_can_msg_safety("FSM1", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"SteeringAngleServo": angle}
    return self.packer.make_can_msg_safety("PSCM1", 0, values)

  def _user_brake_msg(self, brake: bool):
    return self.packer.make_can_msg_safety("PedalandBrake", 0, {"BrakePedalActive2": brake})

  def _speed_msg(self, speed: float):
    values = {"VehicleSpeed": speed * 3.6}
    return self.packer.make_can_msg_safety("VehicleSpeed0", 0, values)

  def _speed_msg_2(self, speed: float):
    return None  # single speed source

  def _acc_state_msg(self, enabled: bool):
    return self.packer.make_can_msg_safety("FSM0", 2, {"ACCStatusOnOff": enabled})

  def _lkas_button_msg(self, enabled: bool):
    raise NotImplementedError  # no LKAS button on the CAN bus

  def _user_gas_msg(self, gas: float):
    values = {"AccPedal": gas}
    return self.packer.make_can_msg_safety("PedalandBrake", 0, values)

  def _pcm_status_msg(self, enable: bool):
    values = {"ACCStatusActive": 1 if enable else 0}
    return self.packer.make_can_msg_safety("FSM0", 2, values)

  def test_fwd_hook(self):
    self._rx(self._pcm_status_msg(True))
    super().test_fwd_hook()

  def test_gas_does_not_disengage(self):
    # gas only pauses longitudinal in openpilot; ending controls here caused controlsMismatch on the road
    self.safety.set_controls_allowed(True)
    self._rx(self._speed_msg(10))
    self._rx(self._user_gas_msg(5.0))
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self._rx(self._user_gas_msg(5.1))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    self.assertTrue(self.safety.get_controls_allowed())

  def test_button_tx_block(self):
    no_button = self.packer.make_can_msg_safety("CCButtons", 0, {})
    button_pressed = self.packer.make_can_msg_safety("CCButtons", 0, {"ACCOnOffBtn": 1})
    self.assertTrue(self._tx(no_button))
    self.assertFalse(self._tx(button_pressed))

  def test_tx_hook_on_wrong_safety_mode(self):
    self.skipTest("Volvo shares several diagnostic and status CAN IDs with other safety modes")


class TestVolvoEucdSafety(common.SafetyTest, common.AngleSteeringSafetyTest):
  TX_MSGS = [
    [0x51, 0], [0x260, 0], [0x262, 0], [0x270, 0], [0x31a, 0], [0x3fd, 0],
    [0x246, 2], [0x127, 0],
    [0x764, 2], [0x730, 0], [0x726, 0], [0x793, 0], [0x7df, 0], [0x7df, 2],
  ]
  FWD_BUS_LOOKUP = {0: 2, 2: 0}
  FWD_BLACKLISTED_ADDRS = {0: [0x246], 2: [0x262]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x262,), 2: ()}
  GAS_PRESSED_THRESHOLD = 100
  STEER_ANGLE_TEST_MAX = 300

  DEG_TO_CAN = 1.0 / 0.0447
  ANGLE_RATE_BP = [7.0, 17.0, 36.0]
  ANGLE_RATE_UP = [2.0, 0.25, 0.1]
  ANGLE_RATE_DOWN = [2.0, 0.25, 0.1]

  def setUp(self):
    self.packer = CANPackerSafety("volvo_v60_2015_pt")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvoEucd, 0)
    self.safety.init_tests()

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"LKAAngleReq": angle, "LKASteerDirection": 1 if enabled else 0}
    return self.packer.make_can_msg_safety("FSM2", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"SteeringAngleServo": angle}
    return self.packer.make_can_msg_safety("PSCM1", 0, values)

  def _user_brake_msg(self, brake: bool):
    return self.packer.make_can_msg_safety("FSM0", 2, {})

  def _speed_msg(self, speed: float):
    return self.packer.make_can_msg_safety("VehicleSpeed1", 0, {"VehicleSpeed": speed * 3.6})

  def _user_gas_msg(self, gas: float):
    values = {"AccPedal": gas}
    return self.packer.make_can_msg_safety("AccPedal", 0, values)

  def _pcm_status_msg(self, enable: bool):
    values = {"ACCStatus": 6 if enable else 0}
    return self.packer.make_can_msg_safety("FSM0", 2, values)

  def test_fwd_hook(self):
    self._rx(self._pcm_status_msg(True))
    super().test_fwd_hook()

  def test_gas_does_not_disengage(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(10.0))
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self._rx(self._user_gas_msg(10.1))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    self.assertTrue(self.safety.get_controls_allowed())

  def test_tx_hook_on_wrong_safety_mode(self):
    self.skipTest("Volvo shares several diagnostic and status CAN IDs with other safety modes")


if __name__ == "__main__":
  unittest.main()
