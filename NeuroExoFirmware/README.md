# NeuroExo Firmware

Firmware for the NeuroExo joint controller. The system uses a Nano 33 BLE as a bridge between the BeagleBone Black and a Teensy 4.1 motor controller.

## Communication overview

Control commands travel from the BeagleBone to the Nano over BLE, then from the Nano to the Teensy over I2C (Nano A4 → Teensy 18 SDA, Nano A5 → Teensy 19 SCL, common GND; Teensy slave address 0x08). Telemetry travels from the Teensy to the Nano over I2C and is forwarded to the BeagleBone over BLE.

Messages use framed binary packets with start/stop markers, payload length, and CRC-8 validation. Control frames are 9 bytes; telemetry frames are 12 bytes; stop frames are 5 bytes. See the detailed [communication protocol documentation](lib/commProtocol/README.md).

How the Teensy turns a trial into motor current (control laws per mode, calibration, patient-effort estimate, safety layers, all gains) is in the [control algorithm documentation](docs/CONTROL_ALGORITHM.md).

## Example packets

Write one packet once to the BLE command characteristic `2A56` (ideally as a write with response) to start a trial; it runs until the joint reaches the target or a stop packet arrives. A start packet sent while a trial is running is ignored. The fifth byte is the speed or level and the second-to-last byte is the CRC, which changes with it, so copy whole packets rather than editing a single byte. See the [protocol documentation](lib/commProtocol/README.md#trials) for how each mode behaves.

**Calibrate first.** Assistive and Resistive trials are refused until a calibration covers their range. With the patient relaxed, send a Calibrate packet whose target is the far end of the range you'll use (the sweep goes from the current angle to it and back, twice). Repeat after a Teensy reset.

| Calibrate to | Packet |
| --- | --- |
| 60° | `02 10 04 03 00 00 3C 9F 03` |
| -40° | `02 10 04 03 00 FF D8 FA 03` |

**Stop** (any mode): `02 12 00 7D 03`

### Demo and Home

Demo sweeps the arm 0° → 70° → 0° with **no one attached** (moving to 0° first if needed). Home moves the arm to 0°. Both ignore the target angle and, like other trials, are ignored while a trial is running, so send Stop first.

| Speed | Demo | Home |
| --- | --- | --- |
| Slow (3 °/s) | `02 10 04 04 00 00 00 49 03` | `02 10 04 05 00 00 00 5F 03` |
| Medium (7 °/s) | `02 10 04 04 01 00 00 22 03` | `02 10 04 05 01 00 00 34 03` |
| High (15 °/s) | `02 10 04 04 02 00 00 9F 03` | `02 10 04 05 02 00 00 89 03` |

### Assistive (patient-driven)

| Level | 60° | 0° | -40° |
| --- | --- | --- | --- |
| 1 (Low) | `02 10 04 01 01 00 3C D8 03` | `02 10 04 01 01 00 00 6C 03` | `02 10 04 01 01 FF D8 BD 03` |
| 2 (Medium) | `02 10 04 01 02 00 3C 65 03` | `02 10 04 01 02 00 00 D1 03` | `02 10 04 01 02 FF D8 00 03` |
| 3 (High) | `02 10 04 01 03 00 3C 0E 03` | `02 10 04 01 03 00 00 BA 03` | `02 10 04 01 03 FF D8 6B 03` |

### Resistive (patient pushes against the motion)

| Level | 60° | 0° | -40° |
| --- | --- | --- | --- |
| 1 (Low) | `02 10 04 00 01 00 3C CE 03` | `02 10 04 00 01 00 00 7A 03` | `02 10 04 00 01 FF D8 AB 03` |
| 2 (Medium) | `02 10 04 00 02 00 3C 73 03` | `02 10 04 00 02 00 00 C7 03` | `02 10 04 00 02 FF D8 16 03` |
| 3 (High) | `02 10 04 00 03 00 3C 18 03` | `02 10 04 00 03 00 00 AC 03` | `02 10 04 00 03 FF D8 7D 03` |

### Neutral (robot-driven constant-speed move)

| Speed | 60° | 0° | -40° |
| --- | --- | --- | --- |
| Slow (3 °/s) | `02 10 04 02 00 00 3C 89 03` | `02 10 04 02 00 00 00 3D 03` | `02 10 04 02 00 FF D8 EC 03` |
| Medium (7 °/s) | `02 10 04 02 01 00 3C E2 03` | `02 10 04 02 01 00 00 56 03` | `02 10 04 02 01 FF D8 87 03` |
| High (15 °/s) | `02 10 04 02 02 00 3C 5F 03` | `02 10 04 02 02 00 00 EB 03` | `02 10 04 02 02 FF D8 3A 03` |

## Desktop and mobile arm-control app

The [Arm Control app](tools/arm_app/README.md) provides a Windows Python desktop
interface and a phone-friendly web interface over local Wi-Fi. It includes a
rotatable 3D arm, an assistance/resistance level (Low / Medium / High) selector, target and speed controls,
Start / End / Stop / Demo / Home / Calibrate commands, and trial CSV export.
Both interfaces share the computer's BLE connection to the Nano 33 BLE. A
simulated device supports testing without hardware.

On Windows, double-click `tools/arm_app/run_windows.bat`; see its README for
setup, phone access, and data-channel limitations.

## Serial debug output

The Teensy prints on its USB serial port at 115200 baud:

- Event lines such as `[Teensy] Trial started`, `[Teensy] Stop received - trial ended` and `[Teensy] Ignored: ...`.
- `JOINT,...` CSV lines at 50 Hz for the [live visualizer](tools/visualizer/README.md).
- A `[Teensy Telemetry]` line once per second: target, angle, measured and commanded current, patient effort, `Enc rejects: N (parity/status: M)` (encoder readings rejected in the last second), and the E-stop reason when one is latched (0 tracking, 1 invalid input, 2 overspeed, 3 overcurrent, 4 angle stop).

## Software angle stop

During any trial, the control interrupt (every 2 ms) cuts the motor and latches an E-stop (reason 4) as soon as the joint angle is below -5° or more than 0.5° above 90° (`ANGLE_STOP_MIN_DEG` / `ANGLE_STOP_MAX_DEG` / `ANGLE_STOP_TOLERANCE_DEG` in `main.cpp`; the tolerance keeps encoder jitter at the edge from tripping it), and prints `[Teensy] SOFTWARE STOP ...`. Send a stop to clear it.

If the joint is already outside that range when a trial starts, the trial may only bring it back: the stop trips if the joint gets more than 0.5° further out than the furthest-in point it has reached. Calibrate is refused more than 0.5° outside the range (below -5° or above 90.5°); within that it sweeps from the edge. Targets for every mode must be within 0° to 80° (`motorLimit`); others are ignored. A dead encoder that reads all zeros sits at about -65°, so it now trips this stop too.

## Nano timeout

The Nano polls the Teensy for telemetry every 10-20 ms while its Bluetooth link is up. If the polls stop for 250 ms during a trial (Nano frozen or unplugged), the control interrupt cuts the motor and ends the trial (`CommandTimeout` status bit, `[Teensy] Trial aborted - Nano stopped responding`). It does not latch an E-stop.

## Temporary bench-testing changes

The overcurrent trip is disabled and the debug line has an extra `TEMP enc raw ... status 0b...` encoder print. Both must be reverted before the device is used on a person. See [Temporary Bench-Testing Changes](../README.md#temporary-bench-testing-changes) in the repository README for why, the risks, and how to restore them.

## Wiring

Pin assignments and board-to-board connections for the Teensy 4.1 and Nano 33 BLE are in the [connection map](lib/pinMap/README.md).

## Build

This is a PlatformIO project with separate environments for the Teensy 4.1 and Nano 33 BLE:

```bash
pio run -e teensy41
pio run -e nano33ble
```
