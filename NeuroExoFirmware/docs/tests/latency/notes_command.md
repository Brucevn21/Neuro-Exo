### Notes on the failures
- **Optimized, trial 1:** a real loss. The relay wrote the start command (Move to 15°) to its BLE socket, but the Nano never logged it. This was about 6 s after both links were switched to 10 ms.
- **Optimized, trial 2:** a side effect of trial 1, not a second lost command. The Teensy received this command (Move to 5°), but the arm was still at 5° because trial 1 never moved it, so it could not move 0.3° toward the target.
