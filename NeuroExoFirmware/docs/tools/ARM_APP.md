# NeuroExo Arm Control

Code: [`NeuroExoFirmware/tools/arm_app/`](../../tools/arm_app/). Commands below run from that folder.

A Windows Python desktop app and a responsive mobile web app for the
`ProtocolDemo` firmware. Both interfaces use the **same controller, Bluetooth
connection, and trial library** on the computer. The phone works in Android or
iPhone browsers; it does not need Web Bluetooth or an app-store installation.
Everything runs locally.

## Windows quick start

1. Install Python 3.10 or newer with the Python launcher and Tcl/Tk support
   (included in the standard python.org Windows installer).
2. Double-click `run_windows.bat` in `NeuroExoFirmware/tools/arm_app/`. On first launch it creates a
   local virtual environment and installs the Bluetooth dependency, `bleak`.
3. The desktop app opens. To try it without hardware, select **simulation**,
   click **Connect**, choose **Neutral**, and click **Start trial**.
4. For phone control, put the phone and computer on the same Wi-Fi network.
   Open the complete **Phone access** link displayed in the desktop app or
   printed in the terminal, including the text after `#`.
   If Windows Firewall prompts, allow Python on your **private network**.

Manual PowerShell setup from `NeuroExoFirmware/tools/arm_app/`:

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe arm_app.py --mobile
```

Without phone access, run `arm_app.py` without `--mobile`.
To use just the browser UI on the computer, run `arm_app.py --headless`.
To use only the phone/browser interface over Wi-Fi, run
`arm_app.py --headless --mobile`.
On Linux/macOS, use `python3` and `.venv/bin/python` in the manual commands.
Some Linux distributions require installing `python3-tk` for the desktop UI.
The simulator, 3D views, CSV recording, and web server need only the Python
standard library; `bleak` is needed only for real Bluetooth.

## Connect to hardware

Select **bluetooth** / **Nano 33 BLE**, leave the address blank, and connect.
The app scans for `Nano33BLE_Master` advertising service `180C`. An explicit
BLE address (or macOS device UUID) can be supplied when auto-discovery is not
appropriate. Another central, including the BeagleBone bridge, must release
the Nano before this app connects.

The device chain is:

```text
Windows desktop UI ─┐
                   ├─ Python controller ─ BLE ─ Nano 33 BLE ─ I2C ─ Teensy
Phone browser ──────┘
       local Wi-Fi
```

Uses the current framed/CRC-8 protocol: service `180C`, command `2A56`,
telemetry `2A57`. Control and stop frames use GATT writes **with response**,
then the app checks the telemetry `MotionActive` bit for confirmation.
No firmware changes or old `BrowserApp` packets are used. Bluetooth API usage
follows the [Bleak client documentation](https://bleak.readthedocs.io/en/latest/api/client.html).

The firmware currently contains temporary bench-testing changes, including a
disabled overcurrent trip and unconnected current feedback. Read the
[firmware bench-testing notes](../firmware/OVERVIEW.md#temporary-bench-testing-changes)
before attaching a person. The displayed and exported current is the reported
value; it is not a validated current measurement in that configuration.

## Controls and trial behavior

| Control | Behavior |
| --- | --- |
| Mode | Assistive, Resistive, or Neutral. |
| Target angle | Whole encoder degrees from −150° to 80°, matching current firmware limits. |
| Assistive (bicep workout) | Fixed-pace curl toward the target. With no push the arm creeps at 1°/s; a push of about 1 N·m brings it up to full pace (5°/s). If the patient gets ahead of that pace the motor brakes them (about 5 N·m per degree ahead), capped at 0.6 / 3 / 6 N·m for Low / Medium / High: below the cap the pace is held, above it the patient moves faster against that steady load. It never pulls the arm back when they let go. Pushing against the motion aborts the trial. Needs calibration. |
| Assistance / resistance | Low / Medium / High, mapped to firmware levels 1–3: Resistive pushes against the patient with up to 10 % / 50 % / 100 % of the motor's maximum torque; Assistive brakes with up to 0.6 / 3 / 6 N·m (see above). Applied to the next trial; settings are locked during motion. |
| Speed | Slow / Medium / High for Neutral, Demo, and Home (3 / 7 / 15° per second). |
| Start trial | Sends one command. Recording begins when active motion is reported, not when the button is clicked. |
| End trial & save | Sends Stop and retains the CSV with result `operator_ended`. |
| STOP | Sends Stop immediately, without waiting for a CSV export or a start request. Also clears the firmware's latched fault. Data is retained with result `operator_stop`. |
| Demo | Commands the actual 0° → 70° → 0° hardware sweep, moving to 0° first if needed. Intended for demonstrating the device with no one attached. |
| Home | Commands a move to 0°. |
| Calibrate to target | Homes the arm to 0° first (skipped if already there; Stop or a failed home cancels the calibration), then runs the firmware's relaxed-arm calibration from 0° to the selected target and back twice. Range must be at least 10°; below about 50° the fast passes are too short and it usually fails. The app reports `Calibration complete` or `Calibration failed` with the reason. |
| Export CSV | Desktop: select a saved trial and choose a destination. Phone: tap the trial's export button to download its CSV. |

Assistive and Resistive require calibration covering the whole trial range.
Bluetooth telemetry does not report calibration bounds, so the app remembers
the range of the last calibration it ran to completion and refuses a trial
outside it with a message naming that range. Firmware remains the authority
for range coverage (for example after a calibration run before the app opened). If a start is not confirmed within 3 seconds, the app requests Stop
and reports the failure. Recalibrate after a Teensy reset.

Automatic completion, safety faults, timeouts, and patient resistance retain
the data and the reported end reason. An ordinary stop is confirmed only
after an inactive notification following completion of the stop write.
New starts are blocked while a command is awaiting confirmation. Loss of
device telemetry for 1.5 seconds triggers a stop request; if Stop remains
unconfirmed for 3 seconds, the app disconnects. The Nano firmware also sends
Stop on a Bluetooth central disconnect. The app reports unconfirmed stops
explicitly rather than claiming the device stopped.

Closing the desktop app, quitting the headless server with Ctrl+C, or clicking
Disconnect attempts Stop before releasing Bluetooth. Closing a phone tab does
not end the shared computer session. Both interfaces can control the same
session; a second simultaneous start is rejected by the controller.

## 3D view

The 3D arm is the CAD assembly (`CAD/Neuro-Exo Arm Assembly.step`), simplified
to `web/arm_model.json`: the base, motor and upper-arm parts stay fixed and the
forearm parts rotate about the motor axis. It follows encoder angles
continuously, including idle telemetry; 0° is the CAD pose (arm straight).
After changing the CAD, export a new STEP from Fusion 360 over the old one and
run `CAD/step_to_arm_model.py` (see its header) to regenerate the model.

Drag to orbit; mouse wheel zooms. On a phone, drag with one finger and use
**Reset view** to return to the default camera. The dashed amber line shows
the requested final target, when known. Demo has no target line because its
current waypoint is not transmitted over Bluetooth. The chart retains the
latest 1,500 trial samples; the CSV retains every recorded sample.

## Files and export

By default, CSVs and JSON summary sidecars are saved in `telemetry_data/`
in `NeuroExoFirmware/tools/arm_app/`. Use `--log-dir PATH` to select another directory.
Each trial gets a timestamp and unique filename; files are never rotated or
deleted. Each row is flushed to disk as it arrives. Completed trials reappear
after restarting the app. A CSV left without a summary after a crash is
recovered as `recovered_unfinished`.

| CSV column | Meaning |
| --- | --- |
| `elapsed_ms` | Monotonic computer time since first active notification; not device time. |
| `host_timestamp_utc` | Computer's UTC receipt timestamp. |
| `current_position_deg` | Reported encoder position (BLE has integer-degree resolution). |
| `current_A` | Reported current, converted from mA. See bench-testing note above. |
| `patient_effort_Nm` | Reported estimated patient effort, converted from centi-N·m. |
| `status` | Raw status bit field, including motion, fault, completion and calibration flags. |
| `requested_mode` | Command selected in this app; `unknown` if motion was started externally. |
| `requested_setting` | Requested level or speed, not an echoed device value. |
| `requested_target_deg` | Requested endpoint; ignored by Demo/Home firmware. Not a measured trajectory. |
| `source` | `bluetooth` or `simulation`. |

The first active sample and final inactive sample are included. The JSON
sidecar records the end reason and row count. An unexpected link loss retains
all samples received up to the disconnect. If storage fails during motion,
the app requests Stop and preserves whatever has already been written.

Bluetooth does **not** provide measured velocity, acceleration, device time,
moving setpoint, or the current Demo waypoint. Those fields are deliberately
absent rather than fabricated. Use the existing
[USB visualizer](VISUALIZER.md) when those channels are required.

## Mobile access

`--mobile` explicitly binds the server to all computer interfaces. Otherwise,
`--headless` listens only on `127.0.0.1`. Override with `--host` and `--port`
(default 8765). If automatic IP detection lists multiple links, choose the
computer's Wi-Fi IPv4 address (`ipconfig` on Windows). Guest Wi-Fi and client
isolation may prevent phone-to-computer connections.

The link contains a random per-launch access token. The browser keeps it in
session storage and sends it in an authorization header; API calls and CSV
downloads require it. Requests from unrelated websites are not granted CORS
access. No external scripts, fonts, CDNs, or cloud services are used.

Keep the link private: it grants movement commands and trial download access.
The local server uses HTTP, so use a trusted private network. Do not forward
this port to the Internet. If the phone loses Wi-Fi, its display becomes
offline; use the computer to control the ongoing session.

## BeagleBone and phone-app tools

The same controller is reused outside the desktop app:

- **`brain_bridge.py`**: lets the BeagleBone's EEG app (Brain-eNet, C++) drive the arm with
  one-line requests on `127.0.0.1:12000` (`CONNECT`, `START <mode> <setting> <target>`, `STOP`,
  `STATUS`; full syntax in the file's header). It runs the same `Controller`, so the safety
  checks, home-before-calibrate and CSV logging all apply. On the BeagleBone it is deployed to
  `~/neuroexo_arm/` with `controller.py`, `devices.py` and `protocol.py`, and runs as the
  systemd service `neuroexo-arm-bridge`. Copy all four files again after changing any of them.
  It can also run on the laptop with the port tunnelled to the BeagleBone
  (`ssh -R 127.0.0.1:12000:127.0.0.1:12000 debian@192.168.7.2`).
- **`arm_app.py --bridge [PORT]`**: the arm app plays the bridge itself (same protocol, default
  port 12000) and adds an **Intent to move** button: the fake EEG intent for a Testing session.
  The BeagleBone asks `INTENT` each trial-loop tick while `INTENT_FROM_EEG` is `false` in
  `Testing_SVM.cpp`; a press counts once (reading clears it), STOP clears a pending press, and the button reads
  "no BeagleBone trial in Imagine" when the board hasn't asked for 2 s (a press only counts in a
  Testing session started from the phone / browser app). `demo_laptop.sh` runs it this way.
- **`phone_sim.py`**: a laptop stand-in for the phone app. It connects over BLE to the
  BeagleBone (`beagleboneBLE`), sends the app's exact command strings (`SEND_SETTINGS:…`,
  `START_IMP`, `START_SEQUENCE`, `EMERGENCY_STOP`, …) and prints the BeagleBone's `key=value`
  updates. Type `settings`, `imp`, `next`, `run`, `stop` or `q`; see the file's header.
- **`NEUROEXO_BT_ADAPTER`**: selects the Bluetooth adapter Bleak uses: `hciN`, or `usb` for the
  first USB adapter. The BeagleBone's built-in radio cannot be connected to the phone and the
  Nano at the same time, so the bridge uses a USB adapter there.

See [CONTEXT.md](../CONTEXT.md) for how these fit into the whole system.

## Checks

From `NeuroExoFirmware/tools/arm_app/`:

```powershell
py -3 -m unittest discover -s tests -v
```

The checks (including `tests/test_brain_bridge.py` for the bridge's line protocol) exercise protocol reference vectors, corrupt telemetry, command
gating, recording, Stop confirmation, interrupted-trial recovery, simulator
behavior, mobile authentication, and the HTTP start/stop/CSV download flow.
They require permission to bind a temporary localhost socket, and do not
connect to hardware. The desktop was smoke-tested on Linux; Windows, actual
Android/iPhone devices, and real Nano/Teensy Bluetooth operation still need
hardware validation.
