# Volvo V40 2018 porting notes

## Scope and confidence

The 2017 V40 DBC is the working reference for the 2018 V40. It is not yet verified against a 2018 vehicle capture. Do not create a separate 2018 DBC or treat this car as supported until its CAN traffic and equipment are confirmed.

The EUCD entries below use the 2015 V60 DBC as a separate comparison platform. They are not evidence that a 2018 V40 uses EUCD.

## C1 working reference

DBC: `opendbc/dbc/volvo_v40_2017_pt.dbc`

| Function | DBC message | Current safety assumption | DBC signal details | Status |
|---|---|---|---|---|
| ACC state | `FSM0`, `0x30` | RX on bus 2 enables camera forwarding and updates cruise state; RX on bus 0 clears forwarding | `ACCStatusActive` is byte 7 bit 2; `ACCStatusTracking` and `ACCStatusOnOff` are adjacent status bits | Encoding matches the DBC fixture; bus roles and message rates need a 2018 capture |
| Steering command | `FSM1`, `0xD0` | TX on bus 0; relay check enabled | `LKAAngleReq`: 14-bit, scale 0.04395, offset -360.0384; `LKASteerDirection` | DBC-based parser test passes; confirm actual command encoding and active states |
| Steering angle | `PSCM1`, `0x125` | RX on bus 0 | `SteeringAngleServo`: scale 0.04395, offset -1440.1536 | DBC-based measurement test passes; confirm raw zero and direction on the car |
| Accelerator | `PedalandBrake`, `0x55` | RX on bus 0; a rising raw value over 50 disengages controls while moving | `AccPedal`: 10-bit, scale 0.1; brake-related signals are also present | The raw threshold corresponds to about 5% by this DBC; validate intended threshold and inspect brake signals |
| Vehicle speed | `VehicleSpeed0`, `0x130` | RX on bus 0; scale to m/s and update moving state | `VehicleSpeed`: scale 0.01 km/h | DBC-based speed test passes; confirm this is the safety-relevant speed source |
| Stock status on bus 0 | `FSM0`, `0x30` | RX check added so the forwarding state can clear | Same status message as bus 2 | Actual bus 0 traffic and frequency remain unverified |

The C1 TX allowlist also includes several status, button, and diagnostic messages. Their bus directions and whether they need to be transmitted should be checked against a captured route before enabling a car interface.

## EUCD comparison reference

DBC: `opendbc/dbc/volvo_v60_2015_pt.dbc`

| Function | DBC message | Current safety assumption | DBC signal details | Status |
|---|---|---|---|---|
| ACC state | `FSM0`, `0x51` | RX on bus 2 updates cruise state; bus 0 clears forwarding | `ACCStatus`: 3-bit field beginning at bit 18 | Fixture only; not established for V40 2018 |
| Steering command | `FSM2`, `0x262` | TX on bus 0; relay check enabled | `LKAAngleReq`: scale 0.04, offset -327.68; `LKASteerDirection` | Fixture only; not established for V40 2018 |
| Steering angle | `PSCM1`, `0x246` | RX on bus 0 | `SteeringAngleServo`: scale 0.0447, offset -1464.8 | DBC-based measurement test passes; raw zero calibration needs capture |
| Accelerator | `AccPedal`, `0x20` | RX on bus 0; raw value over 100 disengages controls | `AccPedal`: scale 0.1 | Fixture only; validate threshold and platform |
| Vehicle speed | `VehicleSpeed1`, `0x148` | RX on bus 0 | `VehicleSpeed`: scale 0.01 km/h | Added for safety tests; validate source and frequency |

## Capture checklist

When hardware is available, capture all CAN buses and record:

- Ignition start and stop, including the first messages after startup.
- ACC off, standby, active, cancel, and resume states.
- LKA enabled/disabled and any stock steering command traffic.
- Steering angle across both directions and with the wheel centered.
- Accelerator and brake signals at rest and during driver input.
- Vehicle speed at standstill and several driving speeds.
- Message IDs, bus numbers, lengths, periodic rates, counters, and checksums.
- The forwarding path before, during, and after camera/FSM handoff.

## Known safety-test coverage

`opendbc/safety/tests/test_volvo.py` validates the C1 behavior against the 2017 V40 DBC and EUCD behavior against the 2015 V60 DBC. Passing these fixture-based tests does not confirm compatibility with a 2018 V40. The cross-mode TX test is skipped because Volvo shares status and diagnostic IDs with other safety modes; revisit that skip after the actual V40 TX list is confirmed.
