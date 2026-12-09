from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.volvo import volvocan
from opendbc.car.volvo.values import CarControllerParams
from opendbc.sunnypilot.car.volvo.icbm import IntelligentCruiseButtonManagementInterface


class CarController(CarControllerBase, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.apply_angle_last = 0.
    self.cancel_burst_start = -CarControllerParams.CANCEL_RETRY_FRAMES

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    if self.frame % CarControllerParams.STEER_STEP == 0:
      # Rate limits are per 50Hz FSM1 frame, matching safety. When inactive this returns the
      # measured angle (clipped to +-359.9), which safety requires while LKASteerDirection is 0.
      self.apply_angle_last = apply_std_steer_angle_limits(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                           CS.out.steeringAngleDeg, CC.latActive, CarControllerParams.ANGLE_LIMITS)

      # TrqLim tells the EPS which way to push, as the stock camera does
      trq_lim = CarControllerParams.TRQ_LIM_MAX if self.apply_angle_last > CS.out.steeringAngleDeg else -CarControllerParams.TRQ_LIM_MAX
      can_sends.append(volvocan.create_steering_control(self.packer, self.apply_angle_last, trq_lim, CC.latActive))
      CS.steer_req_angle = self.apply_angle_last
      CS.steer_req_active = CC.latActive

      # Must be sent continuously: panda never forwards the real PSCM1 to the camera
      if CS.pscm1_valid:
        can_sends.append(volvocan.create_pscm_to_camera(self.packer, CS.pscm1))

    # Cancel in short bursts: our CCButtons shares its ID with the CEM's, and sending it continuously
    # caused collisions (error frames) on bus 0. A single burst cancelled ACC within 0.3s on the road.
    if CC.cruiseControl.cancel and CS.cc_buttons_valid:
      if self.frame - self.cancel_burst_start >= CarControllerParams.CANCEL_RETRY_FRAMES:
        self.cancel_burst_start = self.frame
      if self.frame - self.cancel_burst_start < CarControllerParams.CANCEL_BURST_FRAMES:
        can_sends.append(volvocan.create_acc_cancel(self.packer, CS.cc_buttons))

    # Stock ACC set speed from sunnypilot (ICBM); never together with a cancel
    if not self.CP_SP.pcmCruiseSpeed:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update(self, CC_SP, CS, self.packer, self.frame,
                                                                         CC.cruiseControl.cancel))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
