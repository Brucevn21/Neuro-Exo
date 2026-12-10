# Software safety tests on the built arm (2026-12-04)

Built arm, nobody attached. Laptop → Bluetooth → Nano → I2C → Teensy → motor (the BeagleBone was not in the path).
Firmware: the committed I2C build (f275661) plus the new gains and the 1.5° Assistive/Resistive target tolerance (`production_firmware.patch`).
Faults that can't safely be caused for real were injected with a temporary build (`safety_test_build.patch`): same trip limits, plus USB commands to fake a fault or accept targets past the limits so the arm could reach the angle stops. That build also capped calibration and Assistive speed at 15°/s.
Script: `safety_test.py <stage>`; raw data: `data/`.

## Round 2: edge tolerance and Nano timeout (current firmware)
After round 1, two things were added: a 0.5° tolerance on the 0° and 90° angle stops, and a Teensy timeout that cuts the motor if the Nano stops polling it for 250 ms during a move. The patches in `NeuroExoFirmware/tools/safety_test/` are the round 2 versions.

| Safety | How it was tested | Result |
|---|---|---|
| Lower angle stop | Real: driven past 0° at 3, 7 and 15°/s | 8/8. Tripped at -0.5°, furthest -2.0° (at 15°/s) |
| Upper angle stop | Real: driven past 90° at 3, 7 and 15°/s | 8/8. Tripped at 90.5°, furthest 91.0° (at 15°/s) |
| Coming back in from just outside | Real: after each of those trips, at 3°/s | 16/16, no false trips |
| Nano timeout | Teensy made to ignore the Nano's polls mid-move | 5/5. Motor off after 242-251 ms |
| False timeouts | Longest gap between polls during moves | 15 ms (limit 250 ms) |

The normal build was then reflashed and passed target rejection (2/2), Stop (2/2), and home followed by a Neutral move to 40°. The other stops were not retested in round 2; their code did not change.

## Round 1: all stops

| Safety | How it was tested | Result |
|---|---|---|
| Upper angle stop (90°) | Real: driven past 90° at 3, 7 and 15°/s | 7/7. Tripped at 90.0°, furthest 90.5° |
| Lower angle stop (0°) | Real: driven past 0° at 3, 7 and 15°/s | 7/7. Tripped at -0.1°, furthest -1.2° |
| Target limits (0–80°) | Real: targets 81, 90, 120, -1, -10 | 5/5 rejected, no motion |
| Stop command mid-move | Real, Slow and High | 9/9. Motor off within 49 ms, at most 1.0° further travel |
| Bluetooth lost, laptop radio switched off | Real | 3/3. Motor off within 52 ms |
| Bluetooth lost, normal disconnect | Real | Stopped 6/6, but after 1.8–2.4 s (5.6–7.3° at Slow); **missed the 1.5 s limit set for the test** |
| Tracking error (10°) | Motor current forced to 0 so the arm stayed still | 3/3. Tripped at 9.9–10.0° |
| Overspeed (300°/s) | Injected 310°/s reading | 3/3, within 1.5 ms |
| Encoder fault | Injected bad readings | 3/3, within 0.8 ms |
| Invalid number | Injected NaN angle | 3/3, within 1.7 ms |
| Time limit | Motor current forced to 0 on a 5° move | 2/2, at the expected 6.5 and 6.8 s |
| Patient resisting (Assistive) | Injected about 3.3 N·m of opposing torque | 3/3, after about 0.8 s |
| E-stop latch | New move sent after each type of latched trip | 5/5 blocked until a Stop |
| Second move during a trial; corrupted command | Real | Both ignored |
| **Overcurrent** | Injected 10 A reading | **FAIL: no trip.** Disabled in the firmware (limit 1e9 A) |

The normal build was then reflashed and passed target rejection (2/2), Stop (2/2) and a normal 40° move.

## Problems found in round 1
1. **Overcurrent protection is off.** The current sensor isn't connected.
2. **False trips at the edges (fixed in round 2).** A move that starts just outside 0–90° often trips the angle stop as it comes back in, because one encoder step (0.09°) of jitter counts as leaving again. Seen 7 times here (6 while positioning, 1 in the "return inward" test, which failed), sometimes 3 in a row. Homing from above ended inside the range and did not trip (3/3).
3. **Backup speed sensor reads wrong.** With the arm still, the ESCON speed signal reads about 64°/s, and it read 108°/s during an encoder fault. The firmware uses it for about 50 ms after any single rejected encoder reading, which could cause a brief jolt. Found from the log and the code; the jolt itself was not tested.
4. **A normal Bluetooth disconnect takes about 2 s to stop the arm.** The delay is the laptop closing the link; the Teensy stops about 2 ms after the Nano sees it. The app sends a Stop before disconnecting.

## Not tested
Arm out of Bluetooth range, really unplugging or freezing the Nano mid-move (the timeout was tested by making the Teensy ignore it), the BeagleBone path, the Nano's power-relay cutoff, mechanical hard stops, and anything with a load or a person. The app's own safety logic passed its 21 tests with a simulated device only.

## Calibration check (2026-12-04, normal firmware, nobody attached)
Home, then Calibrate from 0° (`CAL="60" safety_test.py cal`; traces in `data/cal_*.json`).

| Sweep | Passed |
|---|---|
| 0-60° | 5/5 (plus 1 run through the app's own control code) |
| 0-50°, 0-80° | 2/2 each |
| 0-40°, 0-30°, 0-20° | 0/1 each: too little of the 20°/s pass is at full speed (40° also had 3 jams, limit 2) |

- **Fixed:** Calibrate was refused when the arm rested slightly below 0° (for example -0.08° after homing). It now accepts up to 0.5° outside and sweeps from the edge.
- The failed calibration in the app at 17:40 was run with the motor supply off. Calibrate has no "motor not responding" check, so the trial only ends on Stop or its time limit (47 s for 60°).
- Passing runs had 0-2 "jams" (more than 2 rejects the calibration). They happen near the ends of the fast passes as the arm slows down.
