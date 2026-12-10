# Test 2: BeagleBone → Nano start command

Checks that a single command packet sent from the BeagleBone starts a trial every time. Each trial the BBB relay sends one Neutral (Slow) start command to the Nano over BLE (taken from the relay's stdin, so it originates on the BBB). The Nano forwards it over I2C, and the trial passes if the Teensy logs "Command received" and its encoder moves 0.3° toward the target. Targets alternate 15° and 5°, with a Stop and 1 s pause before each command. Normal Nano firmware (I2C build + `nano_head_i2c_latency.patch`). Script: `python3 ble_comm_test.py command --links default|fast`.

**Pass criterion:** every start command delivered and the arm moves (no lost commands).

| Link setting | Trials | Teensy received | Arm moved | Passed | Median receive time* | Safety stops | Result |
|---|---|---|---|---|---|---|---|
| default intervals (laptop link 50 ms, Nano link 13.75 ms) | 100 / 100 | 100 | 100 | 100 | 19 ms | 0 | **PASS** |
| optimized (both links 10 ms) | 100 / 100 | 99 | 98 | 98 | 14 ms | 0 | **FAIL** |

Link drops during the run (the relay was restarted and the remaining trials continued): default intervals (laptop link 50 ms, Nano link 13.75 ms) 0, optimized (both links 10 ms) 0.

\* From the laptop writing the command to the relay's stdin (over ssh) to the Teensy's log line, so it includes the ssh hop; not a latency measurement.

Run date: default 2026-11-28, fast 2026-11-28.

Failed trials:

- optimized (both links 10 ms), trial 1 (target 15°): relay sent=True, Teensy received=False, moved=False
- optimized (both links 10 ms), trial 2 (target 5°): relay sent=True, Teensy received=True, moved=False

### Notes on the failures
- **Optimized, trial 1:** a real loss. The relay wrote the start command (Move to 15°) to its BLE socket, but the Nano never logged it. This was about 6 s after both links were switched to 10 ms.
- **Optimized, trial 2:** a side effect of trial 1, not a second lost command. The Teensy received this command (Move to 5°), but the arm was still at 5° because trial 1 never moved it, so it could not move 0.3° toward the target.
