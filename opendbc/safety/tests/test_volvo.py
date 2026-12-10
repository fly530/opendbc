#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.volvo.values import VolvoSafetyFlags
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
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvo, VolvoSafetyFlags.C1)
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

  def _button_msg(self, **buttons):
    return self.packer.make_can_msg_safety("CCButtons", 0, buttons)

  def test_button_tx_block(self):
    self.assertTrue(self._tx(self._button_msg()))
    for btn in ("ACCOnOffBtn", "ACCResumeBtn", "TimeGapIncreaseBtn", "TimeGapDecreaseBtn", "B7b0", "B7b1", "B7b6"):
      for controls_allowed in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._pcm_status_msg(controls_allowed))
        self.assertFalse(self._tx(self._button_msg(**{btn: 1})), btn)
    # the upper bits of byte 6 are state the CEM sends (bit 7, the washer), copied into our frames
    for byte6 in (0x10, 0x08, 0x1f):
      self.assertTrue(self._tx(self._button_msg(byte6=byte6)), byte6)
      self.assertTrue(self._tx(self._button_msg(byte6=byte6, ACCStopBtn=1)), byte6)
      self.assertFalse(self._tx(self._button_msg(byte6=byte6, TimeGapIncreaseBtn=1)), byte6)

  def test_cancel_button_always_allowed(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._button_msg(ACCStopBtn=1)))

  def test_set_speed_buttons(self):
    # + and - change the stock ACC set speed (ICBM). With ACC off they would engage it, so they need
    # both openpilot engaged and the stock ACC engaged, and only one button per frame.
    for btn in ("ACCSetBtn", "ACCMinusBtn"):
      for controls_allowed in (False, True):
        for acc_engaged in (False, True):
          self._rx(self._pcm_status_msg(acc_engaged))  # an ACC rising edge allows controls, so set it after
          self.safety.set_controls_allowed(controls_allowed)
          self.assertEqual(self._tx(self._button_msg(**{btn: 1})), controls_allowed and acc_engaged, (btn, controls_allowed, acc_engaged))
    self.safety.set_controls_allowed(True)
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self._tx(self._button_msg(ACCSetBtn=1, ACCMinusBtn=1)))
    self.assertFalse(self._tx(self._button_msg(ACCSetBtn=1, ACCStopBtn=1)))
    self.assertFalse(self._tx(self._button_msg(ACCMinusBtn=1, TimeGapIncreaseBtn=1)))
    self.assertTrue(self._tx(self._button_msg(ACCSetBtn=1, byte6=0x10)))
    self.assertTrue(self._tx(self._button_msg(ACCMinusBtn=1, byte6=0x10)))
    self.assertFalse(self._tx(self._button_msg(ACCSetBtn=1, B7b6=1)))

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
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvo, 0)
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
