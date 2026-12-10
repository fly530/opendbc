from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimits
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts, SupportType


class VolvoSafetyFlags(IntFlag):
  C1 = 1  # VOLVO_PARAM_C1 in opendbc/safety/modes/volvo.h; without it safety runs the EUCD platform


class CarControllerParams:
  # FSM1 (LKA angle request) is sent at 50Hz
  STEER_STEP = 2

  # Must match VOLVO_C1_STEERING_LIMITS in opendbc/safety/modes/volvo.h.
  # Safety max_angle is 8189 CAN units * 0.04395 deg = 359.907 deg; the FSM1 signal saturates at +-360.
  ANGLE_LIMITS: AngleSteeringLimits = AngleSteeringLimits(
    359.9,  # deg
    ([7., 17., 36.], [2.0, 0.25, 0.1]),  # deg per 50Hz frame, wind up
    ([7., 17., 36.], [2.0, 0.25, 0.1]),  # deg per 50Hz frame, unwind
  )

  # FSM1.LKASteerDirection
  STEER_NO = 0
  STEER = 3

  # FSM1.TrqLim (physical value); FSM direction hint used by the stock camera
  TRQ_LIM_MAX = 127

  # Below this speed, steering pauses while the wheel or the request is past PAUSE_ANGLE (U-turns, parking lots, tight
  # corners): there the driver steers and the request swung by hundreds of deg/s, fighting the driver. It resumes
  # once both have stayed under RESUME_ANGLE for RESUME_TIME (the wheel passes through center between turns), or
  # the car is faster.
  LOW_SPEED_PAUSE_SPEED = 20. / 3.6  # m/s
  LOW_SPEED_PAUSE_ANGLE = 90.  # deg
  LOW_SPEED_RESUME_ANGLE = 60.  # deg
  LOW_SPEED_RESUME_TIME = 1.  # s

  # ACC cancel (CCButtons.ACCStopBtn) at 100Hz: 0.5s bursts, retried every 3s while still requested
  CANCEL_BURST_FRAMES = 50
  CANCEL_RETRY_FRAMES = 300

  def __init__(self, CP):
    pass


@dataclass
class VolvoCarDocs(CarDocs):
  package: str = "Pilot Assist"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))
  support_type: SupportType = SupportType.COMMUNITY
  support_link: str | None = "#community"


@dataclass(frozen=True)
class VolvoCarSpecs(CarSpecs):
  centerToFrontRatio: float = 0.44


@dataclass
class VolvoPlatformConfig(PlatformConfig):
  # Bus.radar: Delphi ESR 2.5 front radar on bus 1
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'volvo_v40_2017_pt', Bus.radar: 'ESR'})


class CAR(Platforms):
  # Platform C1. Specs carried over from the legacy port (commaai/openpilot#1970).
  VOLVO_V40 = VolvoPlatformConfig(
    [VolvoCarDocs("Volvo V40 2017-18")],
    VolvoCarSpecs(mass=1610, wheelbase=2.647, steerRatio=14.7),
  )


DBC = CAR.create_dbc_map()
