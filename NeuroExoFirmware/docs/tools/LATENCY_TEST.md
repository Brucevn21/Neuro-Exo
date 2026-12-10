# End-to-end response time test

Code: [`NeuroExoFirmware/tools/latency_test/`](../../tools/latency_test/). Commands below run from that folder.

Laptop USB BLE dongle -> (BLE) -> BeagleBone Black Wireless -> (BLE) -> Nano -> (I2C, Nano A4/A5 -> Teensy 18/19) -> Teensy -> motor.
Telemetry takes the same path back. Each trial sends one Neutral move command (alternating 15 and 5 deg) and reports:

- `rx_ms`: command sent -> Teensy logs "Command received" (outbound path only)
- `motion_ms`: command sent -> the Teensy's USB serial `JOINT` line shows the rounded angle 1 deg closer to the target
- `return_ms`: command sent -> BLE telemetry showing that same motion reaches the laptop (the Teensy sends `lround(angle)`, so it is the same event)
- `back_ms`: `return_ms - motion_ms`, the telemetry return path

All times are on the laptop clock. Results and what was optimized: [RESULTS.md](../tests/latency/RESULTS.md).

`motion_ms` depends on how close to a rounding boundary the arm rests, so compare runs with `rx_ms`, `back_ms`, or the time to a fixed 0.3 deg move from the `--serial-log`, not with `motion_ms`.

## Files
- `run_latency_test.py`: runner on the laptop. It is the BLE peripheral, copies `bbb_relay.py` to the BBB over ssh and starts it there.
- `bbb_relay.py`: relay on the BBB.
- `test_relay_socket_writer.py`: self-check for the relay's write queue (`python3 test_relay_socket_writer.py`).
- `nano_head_i2c_latency.patch`: Nano firmware changes used for the results, on top of the committed I2C build. Build with `-DTELEMETRY_SEQ_TEST=1` (e.g. `PLATFORMIO_BUILD_FLAGS="-DTELEMETRY_SEQ_TEST=1" pio run -e nano33ble -t upload`) to get the sequence-numbered 50 Hz telemetry used by the comm tests.
- `ble_comm_test.py`: BLE communication tests (50 Hz telemetry Nano → BBB → laptop, and BBB → Nano start commands). Results are in [tests/](../../tools/latency_test/tests), with raw data in `tests/data/`. `test_ble_comm_analysis.py` is its self-check.

## BLE roles
The BBB's TI radio can't advertise while connected to the Nano, so the BBB is **central on both links**. The laptop adapter (picked by address with `--adapter`, default `CC:BA:BD:CA:FC:B0` = TP-Link UB500; hciN numbering changes across reboots) is a GATT peripheral. It sends commands as notifications and receives telemetry as writes without response. The data still flows laptop -> BBB -> Nano.

## Setup
1. Flash the Teensy, and the Nano with the I2C firmware plus `nano_head_i2c_latency.patch`. Wire Nano A4->Teensy 18 (SDA), A5->Teensy 19 (SCL), common GND. The Teensy's USB serial must be connected to the laptop (used for `rx_ms` and `motion_ms`).
2. BBB: `ssh-copy-id debian@192.168.7.2` (password `temppwd`); `sudo apt install python3-dbus python3-gi`. Laptop: system `python3` with `dbus` and `gi`.
3. Close the arm app/visualizer (they hold the Nano's BLE link). The arm needs ~15 deg of free travel.

```sh
python3 run_latency_test.py --trials 20 --serial-log log.txt     # latency trials
python3 run_latency_test.py --burst-test 50 --serial-log b.txt   # command integrity: back-to-back Stops must all reach the Nano
```
Output: `latency_results.csv`, min/mean/median/p95/max for each time, and a stability line (relay errors, Teensy safety stops, trials with a missing time). Other options: `--speed 0|1|2` (Slow/Medium/High), `--tel-write request` (telemetry with response), `--relay-args="..."`.

## Tuning (relay defaults)
- **Connection interval 10 ms on both links** (`--laptop-interval 8 --nano-interval 8`, in 1.25 ms units; 0 leaves a link as negotiated). The relay applies it with `hcitool lecup` once both links are up, Nano first. Debugfs `conn_min/max_interval` does not work for the laptop link: BlueZ stores per-device `[ConnectionParameters]` (24-40 = 50 ms) in the bond file `/var/lib/bluetooth/C8:FD:19:AD:0C:2D/CC:BA:BD:CA:FC:B0/info`, and those override it. Nothing persists: the relay sets the interval on every start.
- **Socket forwarding**: AcquireNotify/AcquireWrite fds instead of one D-Bus call per frame. `--dbus` restores the old path (to reproduce the baseline: `--relay-args="--dbus --laptop-interval 0 --nano-interval 0"`).
- **Stack reset on start**: the relay restarts `bb-wl18xx-bluetooth` (pulses the chip's BT-enable pin and reloads its firmware; the first attempt usually times out and the retry works) and bluetoothd. Bonds stay on disk. This takes 15-20 s.

⚠️ 10 ms on both links was clean in only 7 of 13 sessions (see [RESULTS.md](../tests/latency/RESULTS.md)). For stability over speed, use `--relay-args="--laptop-interval 0 --nano-interval 0"`.

## Gotchas found while setting this up
- The laptop and BBB are bonded (the laptop asks for encryption). Never `remove` one side's bond without the other, or pairing fails with "Authentication requirements" and the link drops. To reset, remove the bond on both: `bluetoothctl remove C8:FD:19:AD:0C:2D` (laptop) and `bluetoothctl remove CC:BA:BD:CA:FC:B0` (BBB).
- The laptop's GATT handles are fixed (`SVC_HANDLE`) because the bonded BBB caches them. If you change the service, delete `/var/lib/bluetooth/C8:FD:19:AD:0C:2D/cache/CC:BA:BD:CA:FC:B0` on the BBB with bluetoothd stopped.
- BlueZ 5.50 on the BBB ignores WriteValue's `type` option. It sends a Write Request whenever the characteristic allows `write`, so the characteristic's flags decide how frames are sent.
- D-Bus Write Requests to the Nano sometimes never complete and block every later write ("In Progress") until bluetoothd restarts. The socket path avoids this.
- The BBB auto-reconnects the bonded laptop. `Connect()` on a dual-mode device whose LE link is already up tries BR/EDR ("Protocol not available"); the relay takes the existing LE link instead.
- The laptop link must come up before the Nano's; otherwise the laptop's GATT discovery never finishes. The relay handles this ordering.
- If the relay is killed with SIGKILL, links stay up. The next start's stack reset clears them. On a clean stop (SIGTERM) the relay drops both links, and the Nano then sends the Teensy a Stop.

## Caveats
- `JOINT` lines stream every 20 ms, so `motion_ms` can be up to 20 ms late and `back_ms` up to 20 ms short (occasionally slightly negative).
- When a link drops, the relay exits and the runner exits at once, with no report. If telemetry stops for 2 s while the relay is still up, the runner stops and reports the trials completed so far.
- Pass relay flags as `--relay-args="..."` (with `=`), or the runner's parser takes them for its own flags.
