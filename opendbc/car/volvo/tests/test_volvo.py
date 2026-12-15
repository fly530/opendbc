import math
import unittest

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volvo import carstate as CarState
from opendbc.car.volvo.values import CAR, DBC, CarControllerParams, VolvoSafetyFlags
from opendbc.car.volvo.volvocan import fsm1_checksum

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState
from opendbc.safety.tests.libsafety import libsafety_py

# Stock FSM1 frames from a V40 2018 drive
STOCK_FSM1 = ['e3b40880a0005f94', 'e314088020005f00', 'e3b40885a0005a94', 'e314088520005a00',
              'e3b40886a0005994', 'e3b40887a0005894', 'e314088720005800', 'e3b40888a0005794']


class TestVolvoCarController(unittest.TestCase):
  def test_fsm1_checksum(self):
    for frame in STOCK_FSM1:
      dat = bytes.fromhex(frame)
      self.assertEqual(fsm1_checksum(dat), dat[6], frame)

  def _setup(self):
    self.packer = CANPacker(DBC[CAR.VOLVO_V40]['pt'])
    CarInterface = interfaces[CAR.VOLVO_V40]
    CP = CarInterface.get_non_essential_params(CAR.VOLVO_V40)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.VOLVO_V40)
    self.CI = CarInterface(CP, CP_SP)

    self.safety = libsafety_py.libsafety
    self.assertEqual(self.safety.set_safety_hooks(structs.CarParams.SafetyModel.volvo, VolvoSafetyFlags.C1), 0)
    self.safety.init_tests()

  def _step(self, frame, speed, angle, lat_active, target, cancel=False, set_speed_kph=0., icbm=None, brake=False):
    # car side on bus 0, camera on bus 2 (relay closed)
    rx = [
      self.packer.make_can_msg("VehicleSpeed0", 0, {"VehicleSpeed": speed * CV.MS_TO_KPH}),
      self.packer.make_can_msg("PSCM1", 0, {"SteeringAngleServo": angle, "LKAActive": 0xD}),
      self.packer.make_can_msg("PedalandBrake", 0, {"BrakePedalActive2": int(brake)}),
      self.packer.make_can_msg("CCButtons", 0, {"byte0": 248, "byte1": 161, "byte2": 192, "byte3": 103, "byte6": 0x10}),
      self.packer.make_can_msg("FSM0", 2, {"ACCStatusOnOff": 1, "ACCStatusActive": 1}),
      self.packer.make_can_msg("ACC", 0, {"SpeedTargetACC": set_speed_kph}),
    ]
    for addr, dat, bus in rx:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    self.CI.update([(int(frame * DT_CTRL * 1e9), [CanData(addr, dat, bus) for addr, dat, bus in rx])])

    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = target
    CC.cruiseControl.cancel = cancel
    self.safety.set_controls_allowed(lat_active)
    CC_SP = structs.CarControlSP()
    if icbm is not None:
      CC_SP.intelligentCruiseButtonManagement.sendButton, CC_SP.intelligentCruiseButtonManagement.vTarget = icbm
    _, sends = self.CI.apply(CC.as_reader(), CC_SP, int(frame * DT_CTRL * 1e9))
    return sends

  def test_steering_respects_safety(self):
    # openpilot's angle limits must never exceed safety's, at any speed
    for speed in (0., 3., 7., 10., 17., 25., 36., 45.):
      with self.subTest(speed=speed):
        self._setup()
        for frame in range(600):
          angle = 30. * math.sin(frame / 80.)
          # below the low speed pause speed, stay under the pause angle so steering stays active
          big = 200. if speed >= CarControllerParams.LOW_SPEED_PAUSE_SPEED else 85.
          target = big if (frame // 50) % 2 else -big
          for addr, dat, bus in self._step(frame, speed, angle, True, target):
            self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)),
                            f"blocked {hex(addr)} bus {bus} at frame {frame}")

  def test_low_speed_pause(self):
    # Slow and past the pause angle (wheel or request): steering pauses, with hysteresis
    def steering(frames, speed, angle, target):
      fsm1 = [dat for frame in frames for addr, dat, bus in self._step(frame, speed, angle, True, target) if addr == 0xd0]
      return (fsm1[-1][7] & 0x03) != 0, fsm1[-1]

    self._setup()
    P = CarControllerParams
    slow = P.LOW_SPEED_PAUSE_SPEED - 0.5
    self.assertTrue(steering(range(10), slow, 50., 50.)[0])
    self.assertFalse(steering(range(10, 20), slow, 100., 50.)[0])     # driver turned the wheel far
    self.assertFalse(steering(range(20, 30), slow, 70., 70.)[0])      # between the two angles: still paused
    resume = round(P.LOW_SPEED_RESUME_TIME / DT_CTRL)
    self.assertFalse(steering(range(30, 30 + resume - 4), slow, 50., 50.)[0])  # under the resume angle, not long enough
    self.assertTrue(steering(range(30 + resume - 4, 40 + resume), slow, 50., 50.)[0])
    self.assertFalse(steering(range(40 + resume, 50 + resume), slow, 0., -120.)[0])  # request far: paused
    active, dat = steering(range(50 + resume, 60 + resume), slow, 0., -120.)
    self.assertEqual(((dat[4] & 0x3f) << 8 | dat[5]) - 8192, 0)       # paused request follows the wheel
    self.assertTrue(steering(range(60 + resume, 70 + resume), P.LOW_SPEED_PAUSE_SPEED + 0.5, 100., 100.)[0])  # faster: steers
    self.assertFalse(self.CI.CS.out.steeringPressed)

  def test_inactive_beyond_signal_range(self):
    # stock steering angle reaches about +-480 deg, FSM1 can only carry +-360
    self._setup()
    for frame in range(200):
      angle = 480. * math.sin(frame / 30.)
      for addr, dat, bus in self._step(frame, 10., angle, False, 0.):
        self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)),
                        f"blocked {hex(addr)} bus {bus} at frame {frame}")

  def test_pscm1_forwarded_without_lka_feedback(self):
    self._setup()
    sends = [s for frame in range(4) for s in self._step(frame, 10., 12.3, False, 0.)]
    pscm = [s for s in sends if s[0] == 0x125]
    self.assertGreater(len(pscm), 0)
    self.assertEqual(pscm[0][2], 2)
    dat = pscm[0][1]
    self.assertEqual(((dat[1] & 0x0F) << 8) | dat[2], 2000)  # LKATorque = 0
    self.assertEqual(dat[1] >> 4, 0xD & 0xFD)                # LKAActive bit 1 cleared

  def test_driver_override_detection(self):
    # No driver torque signal: the driver is detected by the wheel staying away from our request
    self._setup()
    frame = 0

    def run(n, angle, target, lat_active=True, speed=3.):
      nonlocal frame
      out = []
      for _ in range(n):
        self._step(frame, speed, angle, lat_active, target)
        out.append(self.CI.CS.out)
        frame += 1
      return out

    run(200, 0., 0.)                           # settle with wheel on target
    out = run(100, 0., 0.)
    self.assertFalse(any(cs.steeringPressed for cs in out))

    out = run(20, 6., 0.)                      # short bump (0.2 s): not an override
    self.assertFalse(any(cs.steeringPressed for cs in out))
    run(10, 0., 0.)

    out = run(60, 6., 0.)                      # driver holds the wheel 6 deg left of the request
    pressed = [cs.steeringPressed for cs in out]
    self.assertFalse(any(pressed[:CarState.DRIVER_OVERRIDE_FRAMES - 1]))
    self.assertTrue(all(pressed[CarState.DRIVER_OVERRIDE_FRAMES + 2:]))
    self.assertGreater(out[-1].steeringTorque, 0)  # left
    out = run(60, -6., 0.)
    self.assertLess(out[-1].steeringTorque, 0)     # right
    out = run(5, 0., 0.)
    self.assertFalse(out[-1].steeringPressed)

    out = run(60, 6., 0., lat_active=False)    # not steering: never an override
    self.assertFalse(any(cs.steeringPressed for cs in out))

    run(100, 55., 60.)                         # tight curve, EPS saturated 5 deg short: not an override
    out = run(100, 55., 60.)
    self.assertFalse(any(cs.steeringPressed for cs in out))

  def test_cancel_sent_in_bursts(self):
    # continuous CCButtons spam collides with the CEM's frames on bus 0, so cancel must be bursty
    self._setup()
    sent = []
    for frame in range(1000):
      for addr, dat, bus in self._step(frame, 15., 0., False, 0., cancel=True):
        if addr == 0x10:
          sent.append(frame)
          self.assertEqual(bus, 0)
          self.assertEqual(dat[7], 0x10)  # only ACCStopBtn
          self.assertEqual(dat[:4], bytes([248, 161, 192, 103]))  # stock bytes copied
          self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
    P = CarControllerParams
    # the first frame has no stock CCButtons to copy yet, so the first burst starts one frame later
    expected = [f for f in range(1, 1000) if (f - 1) % P.CANCEL_RETRY_FRAMES < P.CANCEL_BURST_FRAMES]
    self.assertEqual(sent, expected)

    # braking already cancels the stock ACC: no cancel frames meanwhile
    sends = [s for frame in range(1000, 1400) for s in self._step(frame, 15., 0., False, 0., cancel=True, brake=True)]
    self.assertFalse(any(addr == 0x10 for addr, _, _ in sends))

  def test_icbm_step_rule(self):
    # the stock ACC steps the set speed in 5 km/h: approach the target from below, never hunt around it
    from opendbc.sunnypilot.car.volvo.icbm import choose_button
    inc, dec, none = SendButtonState.increase, SendButtonState.decrease, SendButtonState.none
    for send, set_speed, target, expected in (
        (inc, 75, 83, "ACCSetBtn"), (inc, 80, 83, None), (inc, 77, 80, "ACCSetBtn"), (inc, 80, 85, "ACCSetBtn"),
        (dec, 90, 83, "ACCMinusBtn"), (dec, 85, 83, "ACCMinusBtn"), (dec, 80, 83, None), (dec, 83, 83, None),
        (none, 75, 100, None), (none, 100, 60, None)):
      self.assertEqual(choose_button(send, set_speed, target), expected, (send, set_speed, target))

  def test_icbm_presses(self):
    # +/- go out as short bursts (shared ID with the CEM), several copies per frame, with a pause for the
    # ACC to apply each press, only one button with the CEM's state bits, accepted by safety, and never
    # while a cancel is requested
    from opendbc.sunnypilot.car.volvo import icbm
    self._setup()
    self.CI.CC.CP_SP.pcmCruiseSpeed = False
    press = round(icbm.PRESS_TIME / DT_CTRL)
    period = round(max(icbm.PRESS_TIME + icbm.SETTLE_TIME, icbm.MIN_PRESS_INTERVAL) / DT_CTRL)
    for send, target, set_speed, byte6, byte7 in ((SendButtonState.decrease, 60, 91., 0x81, 0x00),
                                                  (SendButtonState.increase, 100, 81.5, 0x80, 0x80)):
      self.CI.CC.next_press_frame = 0
      sent = []
      for frame in range(1, 300):
        for addr, dat, bus in self._step(frame, 25., 0., True, 0., set_speed_kph=set_speed, icbm=(send, target)):
          if addr == 0x10:
            sent.append(frame)
            self.assertEqual((dat[6], dat[7]), (byte6, byte7))
            self.assertEqual(dat[:4], bytes([248, 161, 192, 103]))  # stock bytes copied
            self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
      # starts as soon as the stock CCButtons and the set speed are known (second frame of the first run)
      start = sent[0]
      self.assertLessEqual(start, 2)
      expected = [f for f in range(start, 300) if (f - start) % period < press]
      self.assertEqual(sent, [f for f in expected for _ in range(icbm.COPIES)], send)

    # set speed already at the target step, or a cancel requested: nothing
    for kwargs in ({"set_speed_kph": 81.5, "icbm": (SendButtonState.increase, 83)},
                   {"set_speed_kph": 91., "icbm": (SendButtonState.decrease, 60), "cancel": True}):
      self.CI.CC.next_press_frame = 0
      for frame in range(300, 400):
        sends = self._step(frame, 25., 0., True, 0., **kwargs)
        self.assertFalse(any(addr == 0x10 and dat[7] != 0x10 for addr, dat, bus in sends), kwargs)

  def test_cluster_set_speed(self):
    # SpeedTargetACC reads 1 - 2 km/h above the set speed on the cluster, as seen on the road
    self._setup()
    cases = ((47., 45), (52., 50), (56.5, 55), (61.5, 60), (66.5, 65), (71.5, 70), (76.5, 75), (81.5, 80),
             (86., 85), (96., 95), (106., 105), (62.5, 61), (0., 0))
    for frame, (can_kph, cluster_kph) in enumerate(cases):
      for f in (2 * frame + 1, 2 * frame + 2):  # a new value is decoded on the next frame
        self._step(f, 25., 0., False, 0., set_speed_kph=can_kph)
      cs = self.CI.CS.out
      self.assertEqual(round(cs.cruiseState.speedCluster * CV.MS_TO_KPH), cluster_kph, can_kph)


class TestVolvoCarState(unittest.TestCase):
  def test_body_signals_and_buttons(self):
    # Door, parking brake, stability control and cruise buttons, as captured on a V40 2018
    packer = CANPacker(DBC[CAR.VOLVO_V40]['pt'])
    CarInterface = interfaces[CAR.VOLVO_V40]
    CP = CarInterface.get_non_essential_params(CAR.VOLVO_V40)
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.VOLVO_V40))
    frame = 0

    def step(door_closed=1, parking_brake=0, dstc_off=0, buttons=None):
      nonlocal frame
      msgs = [packer.make_can_msg("DIM1", 0, {"DriverDoorClosed": door_closed}),
              packer.make_can_msg("MiscCarInfo", 0, {"ParkingBrakeOn": parking_brake}),
              packer.make_can_msg("DSTC", 0, {"DSTCOff": dstc_off, "DSTCOn": 1 - dstc_off}),
              packer.make_can_msg("CCButtons", 0, buttons or {})]
      frame += 1
      return CI.update([(int(frame * DT_CTRL * 1e9), [CanData(*m) for m in msgs])])[0]

    for _ in range(3):
      cs = step()
    self.assertFalse(cs.doorOpen or cs.parkingBrake or cs.espDisabled)
    self.assertTrue(step(door_closed=0).doorOpen)
    self.assertTrue(step(parking_brake=1).parkingBrake)
    self.assertTrue(step(dstc_off=1).espDisabled)

    ButtonType = structs.CarState.ButtonEvent.Type
    for sig, btn in (("ACCSetBtn", ButtonType.accelCruise), ("ACCMinusBtn", ButtonType.decelCruise),
                     ("ACCResumeBtn", ButtonType.resumeCruise), ("ACCOnOffBtn", ButtonType.mainCruise),
                     ("TimeGapIncreaseBtn", ButtonType.gapAdjustCruise)):
      evs = step(buttons={sig: 1}).buttonEvents
      self.assertEqual([(e.type, e.pressed) for e in evs], [(btn, True)], sig)
      self.assertEqual(len(step(buttons={sig: 1}).buttonEvents), 0)  # held: no new event
      evs = step().buttonEvents
      self.assertEqual([(e.type, e.pressed) for e in evs], [(btn, False)], sig)

  def test_speed_limit_sign(self):
    # The camera's recognised speed limit sign (FSM5 on bus 2) feeds sunnypilot's car speed limit source
    packer = CANPacker(DBC[CAR.VOLVO_V40]['pt'])
    CarInterface = interfaces[CAR.VOLVO_V40]
    CP = CarInterface.get_non_essential_params(CAR.VOLVO_V40)
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.VOLVO_V40))
    for frame, kph in enumerate((0, 50, 30, 60, 0), start=1):
      msg = packer.make_can_msg("FSM5", 2, {"SpeedSign": kph})
      cs_sp = CI.update([(int(frame * DT_CTRL * 1e9), [CanData(*msg)])])[1]
      self.assertAlmostEqual(cs_sp.speedLimit, kph * CV.KPH_TO_MS, places=3)

  def test_stock_fcw(self):
    # The camera's collision warning (FSM0 on bus 2); the yellow distance alert must not trigger it
    packer = CANPacker(DBC[CAR.VOLVO_V40]['pt'])
    CarInterface = interfaces[CAR.VOLVO_V40]
    CP = CarInterface.get_non_essential_params(CAR.VOLVO_V40)
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.VOLVO_V40))
    for frame, (fcw, distance_alert, expected) in enumerate(((0, 0, False), (0, 1, False), (7, 0, True), (1, 1, True), (0, 0, False)), start=1):
      msg = packer.make_can_msg("FSM0", 2, {"FCWSomething": fcw, "DistanceAlert": distance_alert})
      self.assertEqual(CI.update([(int(frame * DT_CTRL * 1e9), [CanData(*msg)])])[0].stockFcw, expected)

  def test_eps_dropout_fault(self):
    # On the road the EPS sometimes stops applying torque after a long driver override while still
    # reporting LKAActive=15; it must surface as a temporary fault that clears once the EPS idles.
    packer = CANPacker(DBC[CAR.VOLVO_V40]['pt'])
    CarInterface = interfaces[CAR.VOLVO_V40]
    CP = CarInterface.get_non_essential_params(CAR.VOLVO_V40)
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, CAR.VOLVO_V40))
    frame = 0

    CI.CS.steer_req_angle = 0.

    def step(lka_active, torque, angle=10.):
      nonlocal frame
      msg = packer.make_can_msg("PSCM1", 0, {"LKAActive": lka_active, "LKATorque": torque, "SteeringAngleServo": angle})
      frame += 1
      return CI.update([(int(frame * DT_CTRL * 1e9), [CanData(*msg)])])[0].steerFaultTemporary

    faults = [step(15, 0) for _ in range(5)] + [step(15, 80)]  # brief zeros while steering are normal
    self.assertFalse(any(faults))
    faults = [step(15, 0, angle=1.) for _ in range(200)]  # wheel on the request: the EPS rests, not a dropout
    self.assertFalse(any(faults))
    step(15, 80)
    faults = [step(15, 0) for _ in range(CarState.EPS_DROPOUT_FRAMES)]
    # PSCM1 is 50 Hz and carState 100 Hz: updates without a new PSCM1 frame don't count
    for _ in range(50):
      frame += 1
      faults.append(CI.update([(int(frame * DT_CTRL * 1e9), [])])[0].steerFaultTemporary)
    self.assertFalse(any(faults))
    step(15, 80)
    faults = [step(15, 0) for _ in range(CarState.EPS_DROPOUT_FRAMES + 50)]
    self.assertFalse(any(faults[:CarState.EPS_DROPOUT_FRAMES]))
    self.assertTrue(all(faults[CarState.EPS_DROPOUT_FRAMES + 1:]))
    self.assertFalse(step(13, 0))  # lateral released, EPS idle: fault clears so the request re-arms
    self.assertFalse(step(15, 80))


class TestVolvoRadar(unittest.TestCase):
  def test_tracks(self):
    from opendbc.car.volvo.radar_interface import RADAR_MSG_COUNT, RADAR_START_ADDR
    CarInterface = interfaces[CAR.VOLVO_V40]
    CP = CarInterface.get_non_essential_params(CAR.VOLVO_V40)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.VOLVO_V40)
    self.assertFalse(CP.radarUnavailable)
    RI = CarInterface.RadarInterface(CP, CP_SP)
    packer = CANPacker('ESR')
    tracks = {
      1: {"CAN_TX_TRACK_STATUS": 3, "CAN_TX_TRACK_RANGE": 30., "CAN_TX_TRACK_ANGLE": 2., "CAN_TX_TRACK_RANGE_RATE": -1.5},
      2: {"CAN_TX_TRACK_STATUS": 3, "CAN_TX_TRACK_RANGE": 60., "CAN_TX_TRACK_BRIDGE_OBJECT": 1},  # overhead bridge
      3: {"CAN_TX_TRACK_STATUS": 6, "CAN_TX_TRACK_RANGE": 40.},                                 # invalid coasted
    }
    rd = None
    for sweep in range(2):
      msgs = [packer.make_can_msg(f"Target{i + 1}", 1, tracks.get(i + 1, {})) for i in range(RADAR_MSG_COUNT)]
      out = RI.update([(int((sweep + 1) * 0.05 * 1e9), [CanData(a, d, b) for a, d, b in msgs])])
      self.assertEqual(len(out.points), 0)  # not reported before 3 sweeps in a row
    for sweep in range(2, 4):
      msgs = [packer.make_can_msg(f"Target{i + 1}", 1, tracks.get(i + 1, {})) for i in range(RADAR_MSG_COUNT)]
      out = RI.update([(int((sweep + 1) * 0.05 * 1e9), [CanData(a, d, b) for a, d, b in msgs])])
      rd = out if out is not None else rd
    self.assertIsNotNone(rd)
    self.assertFalse(rd.errors.canError)
    self.assertEqual(len(rd.points), 1)
    pt = rd.points[0]
    self.assertAlmostEqual(pt.dRel, 30. * math.cos(math.radians(2.)), places=1)
    self.assertLess(pt.yRel, 0.)  # positive angle is to the right on the V40; yRel is left-positive
    self.assertAlmostEqual(pt.vRel, -1.5, places=2)
    self.assertEqual(RADAR_START_ADDR + RADAR_MSG_COUNT - 1, 0x53F)


if __name__ == "__main__":
  unittest.main()
