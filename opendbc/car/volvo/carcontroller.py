from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, Bus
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
    self.low_speed_pause = False
    self.low_speed_resume_frames = 0

  def update_low_speed_pause(self, CS, target_angle: float) -> bool:
    P = CarControllerParams
    angle = max(abs(CS.out.steeringAngleDeg), abs(target_angle))
    if CS.out.vEgoRaw >= P.LOW_SPEED_PAUSE_SPEED:
      self.low_speed_pause = False
    elif angle > P.LOW_SPEED_PAUSE_ANGLE:
      self.low_speed_pause = True
      self.low_speed_resume_frames = 0
    elif self.low_speed_pause and angle < P.LOW_SPEED_RESUME_ANGLE:
      # called once per FSM1 frame
      self.low_speed_resume_frames += 1
      if self.low_speed_resume_frames * P.STEER_STEP * DT_CTRL >= P.LOW_SPEED_RESUME_TIME:
        self.low_speed_pause = False
    else:
      self.low_speed_resume_frames = 0
    return self.low_speed_pause

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    if self.frame % CarControllerParams.STEER_STEP == 0:
      lat_active = CC.latActive and not self.update_low_speed_pause(CS, actuators.steeringAngleDeg)

      # Rate limits are per 50Hz FSM1 frame, matching safety. When inactive this returns the
      # measured angle (clipped to +-359.9), which safety requires while LKASteerDirection is 0.
      self.apply_angle_last = apply_std_steer_angle_limits(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                           CS.out.steeringAngleDeg, lat_active, CarControllerParams.ANGLE_LIMITS)

      # TrqLim tells the EPS which way to push, as the stock camera does
      trq_lim = CarControllerParams.TRQ_LIM_MAX if self.apply_angle_last > CS.out.steeringAngleDeg else -CarControllerParams.TRQ_LIM_MAX
      can_sends.append(volvocan.create_steering_control(self.packer, self.apply_angle_last, trq_lim, lat_active))
      CS.steer_req_angle = self.apply_angle_last
      CS.steer_req_active = lat_active

      # Must be sent continuously: panda never forwards the real PSCM1 to the camera
      if CS.pscm1_valid:
        can_sends.append(volvocan.create_pscm_to_camera(self.packer, CS.pscm1))

    # Cancel in short bursts: our CCButtons shares its ID with the CEM's, and sending it continuously
    # caused collisions (error frames) on bus 0. A single burst cancelled ACC within 0.3s on the road.
    # Not while braking: the brake pedal already cancels the stock ACC.
    if CC.cruiseControl.cancel and CS.cc_buttons_valid and not CS.out.brakePressed:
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
