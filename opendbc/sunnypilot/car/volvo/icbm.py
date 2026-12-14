"""
Intelligent Cruise Button Management for Volvo C1: moves the stock ACC set speed with the + and - buttons.

The stock ACC moves the set speed in 5 km/h steps: the first press goes to the next multiple of 5, every
press after that 5 more. So the target is approached from below: + only while the next step still fits
under the target, - while the set speed is above it. The set speed then rests on the highest step not
above the target instead of hunting around it.

Our CCButtons frames share their ID with the CEM's, which keeps sending the real (released) buttons, so
a press is a short burst like a real one, then a pause until the ACC has applied it. With one frame of
ours per CEM frame the ACC took about 1 press in 10 on the road, so each frame goes out several times. Presses are at least
MIN_PRESS_INTERVAL apart. The next press is
decided from the set speed the car reports, which also corrects a burst the ACC counted twice.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volvo import volvocan
from opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base import IntelligentCruiseButtonManagementInterfaceBase

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

SET_SPEED_STEP = 5      # km/h
PRESS_TIME = 0.15       # s, a real press lasts 0.1 - 0.2 s
SETTLE_TIME = 0.35      # s after a press before the next; the set speed changed within 0.2 s on the road
COPIES = 3              # frames per 10 ms while pressing, against the CEM's one released frame
# At most one press per this time. Every press is 45 frames on a bus where the CEM sends the same ID, and
# about 1 press in 5 collided with it (CAN error frames; route25 2026-12-12: 13 of 64 presses). The panda's
# transmit error counter drops back to 0 within about 0.6 s, but presses less than a second apart piled up
# until CAN0 went bus-off for the rest of the drive (route25 669 s). Fewer copies would collide less, but
# the ACC then took only 1 press in 10.
MIN_PRESS_INTERVAL = 2.0  # s


def next_step_up(set_speed: int) -> int:
  return (set_speed // SET_SPEED_STEP + 1) * SET_SPEED_STEP


def choose_button(send_button, set_speed: int, target: int) -> str | None:
  """Button to press now, given what ICBM asks for, the set speed shown on the cluster and the target (km/h)."""
  if send_button == SendButtonState.increase and next_step_up(set_speed) <= target:
    return "ACCSetBtn"
  if send_button == SendButtonState.decrease and set_speed > target:
    return "ACCMinusBtn"
  return None


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.press_button: str | None = None
    self.press_frames_left = 0
    self.next_press_frame = 0

  def update(self, CC_SP, CS, packer, frame, cancel_requested: bool) -> list[CanData]:
    can_sends = []
    self.ICBM = CC_SP.intelligentCruiseButtonManagement

    if cancel_requested or not CS.cc_buttons_valid:
      self.press_frames_left = 0
      return can_sends

    if self.press_frames_left == 0 and frame >= self.next_press_frame:
      set_speed = round(CS.out.cruiseState.speedCluster * CV.MS_TO_KPH)
      self.press_button = choose_button(self.ICBM.sendButton, set_speed, round(self.ICBM.vTarget))
      if self.press_button is not None:
        self.press_frames_left = round(PRESS_TIME / DT_CTRL)
        self.next_press_frame = frame + round(max(PRESS_TIME + SETTLE_TIME, MIN_PRESS_INTERVAL) / DT_CTRL)

    if self.press_frames_left > 0:
      self.press_frames_left -= 1
      can_sends.extend([volvocan.create_button(packer, CS.cc_buttons, self.press_button)] * COPIES)

    return can_sends
