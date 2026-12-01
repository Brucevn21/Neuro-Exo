# Test 3: BeagleBone → laptop telemetry at 50 Hz

Checks that the BeagleBone relay can forward 50 Hz telemetry to the laptop over BLE for extended trials. Loss = frames the BBB received from the Nano that never reached the laptop, so Nano → BBB losses (test 1) are not counted again. The relay drops a frame rather than block when the laptop link's send buffer is full; such drops count as loss.

Method: the Nano runs the sequence-test firmware (`TELEMETRY_SEQ_TEST`), sending telemetry frames at 50 Hz that carry a 32-bit counter. A trial is 1,500 consecutive counters (30 s at 50 Hz), after a 5 s warm-up. Both BLE links (laptop ↔ BBB, BBB ↔ Nano) are up during the test, as in normal use. Script: `python3 ble_comm_test.py telemetry --links default|fast` (tests 1 and 3 run together on the same frames).

**Pass criterion:** every trial loses less than 5 % of its frames.

| Link setting | Trials | Frames expected | Frames lost | Overall loss | Worst trial | Trials ≥ 5 % | Unexpected frames | Result |
|---|---|---|---|---|---|---|---|---|
| default intervals (laptop link 50 ms, Nano link 13.75 ms) | 50 / 50 | 75000 | 0 | 0.00 % | 0.00 % | 0 | 0 | **PASS** |
| optimized (both links 10 ms) | 50 / 50 | 75000 | 0 | 0.00 % | 0.00 % | 0 | 0 | **PASS** |

Link drops during the run (each one restarts the relay; the trial it interrupted counts its missing frames as lost and is marked ✱ below): default intervals (laptop link 50 ms, Nano link 13.75 ms) 0, optimized (both links 10 ms) 0.

Run date: default 2026-11-28, fast 2026-11-28.

## Per-trial loss (BBB → laptop)

| Trial | default intervals (laptop link 50 ms, Nano link 13.75 ms) | optimized (both links 10 ms) |
|---|---|---|
| 1 | 0.00 % | 0.00 % |
| 2 | 0.00 % | 0.00 % |
| 3 | 0.00 % | 0.00 % |
| 4 | 0.00 % | 0.00 % |
| 5 | 0.00 % | 0.00 % |
| 6 | 0.00 % | 0.00 % |
| 7 | 0.00 % | 0.00 % |
| 8 | 0.00 % | 0.00 % |
| 9 | 0.00 % | 0.00 % |
| 10 | 0.00 % | 0.00 % |
| 11 | 0.00 % | 0.00 % |
| 12 | 0.00 % | 0.00 % |
| 13 | 0.00 % | 0.00 % |
| 14 | 0.00 % | 0.00 % |
| 15 | 0.00 % | 0.00 % |
| 16 | 0.00 % | 0.00 % |
| 17 | 0.00 % | 0.00 % |
| 18 | 0.00 % | 0.00 % |
| 19 | 0.00 % | 0.00 % |
| 20 | 0.00 % | 0.00 % |
| 21 | 0.00 % | 0.00 % |
| 22 | 0.00 % | 0.00 % |
| 23 | 0.00 % | 0.00 % |
| 24 | 0.00 % | 0.00 % |
| 25 | 0.00 % | 0.00 % |
| 26 | 0.00 % | 0.00 % |
| 27 | 0.00 % | 0.00 % |
| 28 | 0.00 % | 0.00 % |
| 29 | 0.00 % | 0.00 % |
| 30 | 0.00 % | 0.00 % |
| 31 | 0.00 % | 0.00 % |
| 32 | 0.00 % | 0.00 % |
| 33 | 0.00 % | 0.00 % |
| 34 | 0.00 % | 0.00 % |
| 35 | 0.00 % | 0.00 % |
| 36 | 0.00 % | 0.00 % |
| 37 | 0.00 % | 0.00 % |
| 38 | 0.00 % | 0.00 % |
| 39 | 0.00 % | 0.00 % |
| 40 | 0.00 % | 0.00 % |
| 41 | 0.00 % | 0.00 % |
| 42 | 0.00 % | 0.00 % |
| 43 | 0.00 % | 0.00 % |
| 44 | 0.00 % | 0.00 % |
| 45 | 0.00 % | 0.00 % |
| 46 | 0.00 % | 0.00 % |
| 47 | 0.00 % | 0.00 % |
| 48 | 0.00 % | 0.00 % |
| 49 | 0.00 % | 0.00 % |
| 50 | 0.00 % | 0.00 % |
