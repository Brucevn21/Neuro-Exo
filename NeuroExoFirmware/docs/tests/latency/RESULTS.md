# End-to-end latency: results

Command path: laptop (TP-Link USB BLE dongle) → BLE → BeagleBone Black Wireless (`bbb_relay.py`) → BLE → Nano 33 BLE → I2C → Teensy 4.1 → motor. Telemetry returns along the same path. Measured 2026-11-28 with `run_latency_test.py`. All times are on the laptop clock.

## Metrics
| Metric | Meaning |
|---|---|
| `rx_ms` | Command sent → Teensy logs "Command received" (outbound path only) |
| `move_ms` | Command sent → Teensy encoder has moved 0.3° toward the target |
| `return_ms` | Command sent → laptop receives BLE telemetry showing the motion |
| `back_ms` | Telemetry return path alone (`return_ms` minus Teensy seeing the same rounded-angle change) |

`motion_ms` (the rounded angle changes by 1°) is in the CSV, but don't compare it between runs. It depends on how close to a rounding boundary the arm happens to rest, which varied by up to 0.3° (≈100 ms at Slow speed) between sessions.

## Results (Neutral mode, Slow 3°/s, alternating 5° ↔ 15°)

| ms, median / p95 / max | Baseline (20 trials) | Optimized (100 trials) |
|---|---|---|
| `rx_ms` | 87 / 140 / 140 | **18 / 28 / 43** |
| `move_ms` | 156 / 226 / 226 | **81 / 120 / 152** |
| `return_ms` | 299 / 400 / 400 | **88 / 110 / 198** |
| `back_ms` | 58 / 124 / 124 | **18 / 29 / 39** |

In the 100-trial run, all 103 Stop and 101 Move commands reached the Nano. There were no relay errors, safety stops or I2C errors. Most of the remaining `move_ms` (about 60 ms) is the arm following the Slow 3°/s trajectory, not communication.

## What changed

1. **Connection interval, laptop ↔ BBB link: 50 ms → 10 ms.** The BBB stores the bonded laptop's connection interval (24–40 = 50 ms) in its pairing record, and that overrides the debugfs defaults. The relay therefore sets the interval with an LE Connection Update (`hcitool lecup`) after the link is up. The Nano link goes from 13.75 ms to 10 ms the same way.
2. **Relay forwards over BlueZ sockets** (`AcquireNotify`/`AcquireWrite`) instead of one D-Bus call or signal per frame. This also removes a failure mode: D-Bus Write Requests to the Nano sometimes never completed and blocked every later command until bluetoothd was restarted.
3. **Nano firmware** ([nano_head_i2c_latency.patch](../../../tools/latency_test/nano_head_i2c_latency.patch), applied on top of the committed I2C build):
   - Each write is handled in a `BLEWritten` callback. Polling `written()` sees only the latest value, so two commands in one connection event could silently lose a Stop.
   - Commands are forwarded to the Teensy before being printed to USB serial.
   - Telemetry is polled every 10 ms instead of 20.
   - I2C runs at 400 kHz.
4. **Robustness fixes in the relay and runner:**
   - The relay resets the BBB Bluetooth chip and stack on start.
   - Socket writes are non-blocking, and commands are never dropped.
   - The relay exits when a link drops.
   - The runner aborts when telemetry stops for more than 2 s, or when the relay dies.

Things tried that didn't help:
- **Write-with-response for telemetry:** slower return path.
- **15 ms laptop link alongside the Nano's 13.75 ms:** the laptop link dropped repeatedly.
- **7.5 ms on both links:** about as fast as 10 ms, but stalled or dropped the Nano link in 2 of 4 runs.

## ⚠️ Stability caveat
The 10 ms dual-link setup is **not reliable enough for patient use yet**. 7 of 13 sessions were clean. In the other 6, the BBB's TI radio either came up degraded (`rx_ms` around 60 ms) or dropped a link within minutes. One earlier 100-trial attempt lost the Nano link 10 s after setup. When a link drops, the Nano sends the Teensy a Stop, as designed. At the default intervals (50 ms / 13.75 ms), no link drops were seen in 5 sessions. Next steps:
- Try 20 ms Nano telemetry with 10 ms links.
- Try 10 ms on the laptop link only.
- Consider a second radio on the BBB (a USB dongle), so each link has its own controller.

## Reproduce
```sh
python3 run_latency_test.py --trials 100 --serial-log log.txt --out results.csv
python3 run_latency_test.py --burst-test 50 --serial-log burst.txt   # command integrity check
python3 run_latency_test.py --relay-args="--dbus --laptop-interval 0 --nano-interval 0"   # baseline relay path
```
Defaults are the optimized settings. Flash the Nano with the committed I2C firmware plus `nano_head_i2c_latency.patch`. The same changes have been ported to the working-tree (BitBus) firmware; it compiles but has not been tested on hardware.
