# NeuroExo: system context for AI-assisted development

Read this first. It explains what each folder is, which code runs on which device, and how
commands and data move through the system. Detailed specs live in the files it links to; when this
file and the code disagree, the code wins (and please fix this file).

Last full review: 2026-12-09.

## 1. What the system is

A powered elbow exoskeleton for stroke rehabilitation (University of Houston senior design). A
patient wears an EEG cap; an EEG app on a BeagleBone Black predicts when the patient intends to
move, and the arm then runs a trial (robot-driven, assistive or resistive). A clinician runs the
session from a phone app.

## 2. Devices and the full information flow

```text
 Phone app (React Native / Expo, NeuroExo_Web_App)
   │  BLE GATT, text commands + key=value updates
   │  service 12345678-1234-1234-1234-123456789abc
   │  write ef125678-…654321 (app → BBB), notify abcd1234-…abcdef123456 (BBB → app)
   ▼
 BeagleBone Black Wireless ("beagleboneBLE", Debian 10, BlueZ 5.50, Python 3.7)
   ├─ neuroexoserver.service (root) → startMain.sh → neuroexo_server.py   [BLE peripheral via D-Bus]
   │     • spawns the C++ EEG app ./main (Brain-eNet_v4) and writes digits to its stdin
   │     • localhost TCP with ./main:
   │         65432 position/impedance lines from C++ → forwarded to phone
   │         65433 settings string Python → C++ (after SEND_SETTINGS)
   │         65435 C++ sendUpdateToPython() key=value updates → phone notifications
   │         65434 test commands, 65436/65437 CSV directory / file transfer
   ├─ ./main (C++, Brain-eNet_v4): reads EEG/EOG amplifier + IMU over SPI/I2C, filters,
   │     runs calibration collection (Training) or SVM prediction (Testing), and drives the arm
   │     (Testing intent: SVM, or the arm app's "Intent to move" button while
   │      INTENT_FROM_EEG = false in Testing_SVM.cpp — currently false, the EEG cap is unreliable)
   │     through Hardware_Interface::arm*() → TCP 127.0.0.1:12000
   └─ neuroexo-arm-bridge.service (user debian) → ~/neuroexo_arm/brain_bridge.py   [BLE central]
         line protocol on 127.0.0.1:12000 (CONNECT / START / STOP / STATUS / INTENT, see §4.3);
         reuses the arm app's Controller (safety checks, home-before-calibrate, CSV logs)
   │
   │  BLE GATT, binary frames (service 180C: command 2A56 write-with-response, telemetry 2A57 notify)
   ▼
 Arduino Nano 33 BLE ("Nano33BLE_Master"), NeuroExoFirmware/src/Nano33BLEFirmware.ino
   • BLE peripheral ↔ I2C master bridge; validates frames before forwarding
   • polls Teensy telemetry every 10 ms (100 Hz); sends a stop frame on BLE disconnect
   • also the Power Management System: rail voltage on A3, relay on D5 (UV 22 V / OV cutoff, hysteresis)
   │
   │  I2C, same binary frames (Nano A4→Teensy 18 SDA, A5→Teensy 19 SCL, common GND, Teensy addr 0x08)
   ▼
 Teensy 4.1, NeuroExoFirmware/src/main.cpp + ControlAlgorithm.* + BaselineCalibration.*
   • 2 ms control interrupt: PD position control + friction compensation, trial state machine,
     safety latches (over-speed, tracking error, invalid encoder, angle stop, time limit)
   • AS5045 magnetic encoder (12-bit) for joint angle
   • ESCON motor controller in current mode (analog command; current feedback pin NOT wired yet)
   • USB serial 115200: event lines, JOINT,… CSV at 50 Hz, [Teensy Telemetry] once a second
   ▼
 Motor + gearbox → elbow joint (0° = arm straight, software angle stop below -5° / above 90.5°)
```

Return path: Teensy telemetry frame → (I2C read by Nano) → BLE notify 2A57 → brain_bridge
(`STATUS` reply) → ./main → port 65435/65432 → neuroexo_server.py → BLE notify → phone
(`position=`, `effort=`, `arm_state=`, `arm_error=`, `trial_end=` …).

### A session, end to end

1. Phone connects to `beagleboneBLE`, sends `SEND_SETTINGS:<Procedure=…,Mode=…,Level=…,…>`.
   neuroexo_server stores it, starts ./main if needed, writes `1` to its stdin; ./main connects to
   :65433 and reads the settings into `globalVariables` (gV.MODE, gV.LEVEL, gV.PROCEDURE…).
2. `START_IMP` / `STOP_IMP` → stdin `2` / `3`: impedance check; values stream back through :65432.
3. `START_SEQUENCE` → stdin `4`: ./main runs Calibration_Collection (Procedure=Training) or
   Testing_SVM (Procedure=Testing). Per trial: home/fixate → the arm moves to the start position
   (`armMoveTo`) → on the MOVE cue (Training) or intent (Testing: SVM, or the fake-intent button) it starts the patient's
   trial (`armTrial(mode, level, target)`) → polls `armStatus()` until the trial ends and forwards
   `effort` to the phone.
4. `EMERGENCY_STOP`, `END_STAGE`, `ARM_STOP`, `ARM_HOME`, `CLEAR_FAULT`, `ARM_CHECK`, `DEBUG_ARM`,
   `DEBUG_EEG`, `SEND_ALL_FILES` are handled by neuroexo_server.py (deployed copy; see §3).
   Phone "Mode" values map to firmware modes; "Position Follow" = Neutral move. "Free" = no motor
   (decided by the user, even though the firmware docs say the joint is not back-drivable).

## 3. Repository map

The top-level folder is one git repo (`main`, github Brucevn21/Neuro-Exo). It also holds two
nested, separately-cloned repos owned by the other team (`NeuroExo_Firmware/`, `NeuroExo_Web_App/`);
they are git-ignored here. Our changes to the EEG app live in the tracked fork `NeuroExo_Firmware_Fork/`.

| Path | What it is | Runs on |
|---|---|---|
| `NeuroExoFirmware/` | **Our firmware + tools (PlatformIO).** Primary codebase. | Teensy, Nano, laptop, BBB |
| `NeuroExoFirmware/src/main.cpp` | Teensy app: I2C slave, control interrupt, trials, serial output | Teensy 4.1 |
| `NeuroExoFirmware/src/ControlAlgorithm.*` | Trial modes, PD + friction comp, assistive/resistive laws, safety. **Docs: `docs/firmware/CONTROL_ALGORITHM.md`** | Teensy |
| `NeuroExoFirmware/src/BaselineCalibration.*` | Relaxed-arm torque vs angle table (needed for Assistive/Resistive) | Teensy |
| `NeuroExoFirmware/src/Nano33BLEFirmware.ino` | BLE↔I2C bridge + PMS; test modes via build flags | Nano 33 BLE |
| `NeuroExoFirmware/lib/commProtocol/` | Frame encoder/parser shared by Teensy and Nano. **Spec: `docs/firmware/PROTOCOL.md`** | both MCUs |
| `NeuroExoFirmware/lib/{AS5045,encoder_utils,motorDriver,pinMap,luu_utils}` | Encoder, ESCON driver, pin map (wiring: `docs/firmware/PIN_MAP.md`) | Teensy |
| `NeuroExoFirmware/lib/bitBus` | Old transport before I2C; not used by current builds | — |
| `NeuroExoFirmware/platformio.ini` | Envs: `teensy41`, `nano33ble`, `*_latency`, `nano33ble_rx_only` | laptop |
| `NeuroExoFirmware/tools/arm_app/` | Python arm controller: desktop Tk UI, phone web UI over Wi-Fi, simulator, CSV trial logs. `controller.py` (state, gating, recording), `devices.py` (Bleak BLE + `SimulatedDevice`, `NEUROEXO_BT_ADAPTER`), `protocol.py` (Python frame codec), `server.py` + `web/` (mobile UI), `scene.py`/`web/arm_model.json` (3D arm) | laptop / BBB |
| `tools/arm_app/brain_bridge.py` | TCP line bridge for the EEG app (deployed to BBB `~/neuroexo_arm`) | BBB (or laptop) |
| `tools/arm_app/phone_sim.py` | Laptop stand-in for the phone app over BLE to `beagleboneBLE` (`--web`: browser mimic of the phone app) | laptop |
| `tools/arm_app/demo_laptop.sh` | Laptop demo: browser app on the built-in radio, `arm_app.py --bridge` (Nano link + Intent button) on the TP-Link dongle, SSH tunnel so the BBB uses it | laptop |
| `tools/arm_app/tests/` | `python -m unittest discover -s tests` (no hardware) | laptop |
| `tools/visualizer/` | Live matplotlib plot of Teensy USB `JOINT,` lines + trial CSV logger | laptop |
| `tools/latency_test/` | End-to-end BLE/I2C latency measurement (docs: `docs/tools/LATENCY_TEST.md`, results: `docs/tests/latency/`) | laptop + BBB |
| `tools/safety_test/` | Safety tests on the built arm, fault-injection patch, results | laptop |
| `tools/flash_and_run.sh` | Build + flash Teensy and Nano, launch arm app + visualizer (Ctrl+Shift+B) | Linux laptop |
| `CAD/` | Arm STEP assembly + `step_to_arm_model.py` → `arm_app/web/arm_model.json` | laptop |
| `H_Robotics_Files/` | Earlier BBB-side C++/Python BLE clients, BlueZ benchmarks, protocol notes. Partly **stale** (says 10-byte telemetry; now 12). Reference only | BBB |
| `NeuroExo_Firmware_Fork/` | **Our fork** of liannesr/NeuroExo_Firmware (Brain-eNet EEG C++ app + `neuroexo_server.py`) with the arm integration, as deployed on the BBB, plus `deploy/` systemd units. First commit = upstream `bc20c32` unchanged; `git log -p -- NeuroExo_Firmware_Fork` shows our changes. `docs/beaglebone/EEG_APP_FORK.md` lists them and how to deploy | BBB |
| `NeuroExo_Firmware/` | Untracked clone of the upstream repo, for pulling their updates into the fork | — |
| `NeuroExo_Web_App/` | **Other team's repo** (liannesr/NeuroExo_Web_App): Expo 52 React Native app, `react-native-ble-plx`, BLE in `contexts/BLEContext.jsx`, screens under `app/`. Our changes are on local branch `arm-integration` (d10ceb3, not pushed) | phone |
| `NeuroExoFirmware/docs/` | **All documentation** (index: `docs/README.md`) | — |

### Where things live on the BeagleBone

The deployed EEG app matches `NeuroExo_Firmware_Fork/` (as of 2026-12-09):

- `~/Brain-eNet_v4/` — modified `Hardware_Interface.{cpp,hpp}` (arm* functions talking to
  :12000, replacing the old robot on 192.168.0.120:11999), `Calibration_Collection.cpp`,
  `Testing_SVM.cpp`, rebuilt `main`; originals saved as `*.orig`. `neuroexo_server.py` is also
  modified (arm commands/updates, radio selection); older copies `neuroexo_server.py.prev*`.
- `~/Brain-eNet_v4_arm/` — build copy (full g++ build ≈ 11 min on the BBB).
- `~/neuroexo_arm/` — `brain_bridge.py`, `controller.py`, `devices.py`, `protocol.py` copied from
  `tools/arm_app/`; systemd drop-in `radio.conf` sets `NEUROEXO_BT_ADAPTER=usb`.
- Laptop backups: `~/BBB_backups/Brain-eNet_v4_20261206-165902.tar.gz` (pre-change).

If you change `tools/arm_app/{brain_bridge,controller,devices,protocol}.py`, copy them to the BBB
and restart `neuroexo-arm-bridge`. Make EEG-app changes in `NeuroExo_Firmware_Fork/` and deploy
from there (see `docs/beaglebone/EEG_APP_FORK.md`); if anyone edits on the BBB directly, copy the files back into the fork.

## 4. Interfaces (the contracts between layers)

### 4.1 Binary arm protocol (BBB/laptop ↔ Nano ↔ Teensy)

Spec: `NeuroExoFirmware/docs/firmware/PROTOCOL.md`. Summary:
`STX 02 | TYPE | LEN | PAYLOAD | CRC8 (poly 0x07 over TYPE..PAYLOAD) | ETX 03`, int16 big-endian.

- Control `0x10`, 9 bytes: MODE (0 Resistive, 1 Assistive, 2 Neutral, 3 Calibrate, 4 Demo,
  5 Home), SETTING (speed 0–2 or level 1–3; Calibrate 0 = sweep to target, 1 = patient max
  first), target angle int16.
- Stop `0x12`, 5 bytes `02 12 00 7D 03`: ends a trial and clears a latched fault.
- Telemetry `0x11`, 12 bytes: angle, current mA, status bits (MotionActive, CommandTimeout,
  InvalidCommand, SafetyFault, TargetReached, TrialTimeout, Calibrated, PatientResisting),
  patient effort (0.01 N·m).
- One control frame starts a trial; others are ignored while one runs. Confirm with MotionActive.

**Implemented three times, must stay byte-identical:** `lib/commProtocol/src/commProtocol.*`
(C++), `tools/arm_app/protocol.py` (Python), and the old `H_Robotics_Files/neuroexo_protocol.py`.
Change the spec (`docs/firmware/PROTOCOL.md`), both live codecs, the arm_app tests and the packet tables in `docs/firmware/OVERVIEW.md` together.

### 4.2 Phone ↔ BBB (text over BLE)

App → BBB: `SEND_SETTINGS:<k=v,…>`, `START_IMP`, `STOP_IMP`, `START_SEQUENCE`, `END_STAGE`,
`EMERGENCY_STOP`, `STOP`, `STOP_ARM`, `ARM_HOME`, `ARM_STOP`, `CLEAR_FAULT`, `ARM_CHECK`,
`DEBUG_ARM`, `DEBUG_EEG`, `SEND_ALL_FILES`. BBB → app: `key=value` strings (`position=`,
`effort=`, `arm_state=`, `arm_error=`, `trial_end=`, impedance `…;…`, trial-phase keys such as
`END_OF_TRIAL`, `TRIAL_NUMBER`, `HOME`, `FIXATE`, `MOVE`). Settings keys (clinician screen):
Random, Blockspd, FixationPeriod, Procedure (Training/Testing), Mode, Level, Task, Hand.
`phone_sim.py` sends exactly these strings. Change app, server and phone_sim together.

### 4.3 EEG app ↔ arm bridge (TCP 127.0.0.1:12000, one line in, one line out)

```
CONNECT [sim|AA:BB:…]            -> OK | ERR <reason>
START <mode> <setting> <target>  -> OK | ERR <reason>
STOP                             -> OK | ERR <reason>
STATUS -> OK <angle> <active> <calibrated> <fault> <fresh> <busy> <cal_top> <effort> <result> <message>
INTENT -> OK 1 | OK 0   (fake EEG intent: "Intent to move" pressed since the last INTENT; reading clears it)
```
`INTENT` is only `OK 1` when `arm_app.py --bridge` is the bridge (its button sets it); the BBB's own
bridge always answers `OK 0`. Testing_SVM asks it every trial-loop tick in Imagine while
`INTENT_FROM_EEG` is false; set it true and rebuild once the EEG cap is reliable.
Defined in `brain_bridge.py`; consumed by `Hardware_Interface::armRequest/armStatus` on the BBB.

### 4.4 Teensy USB serial

`JOINT,<enc>,<setpoint>,<target>,<V>,<vel>,<active>,<accel>,<A>,<ms>,<effortNm>,<mode>,<setting>`
at 50 Hz (format in `docs/tools/VISUALIZER.md`), plus `[Teensy] …` events and a 1 Hz
`[Teensy Telemetry]` line. Only USB gives velocity, acceleration, setpoint and device time;
BLE telemetry does not.

## 5. Bluetooth / radio facts (hard-won)

- The BBB's built-in radio is a TI WL1835 on UART (`ttyS3`). Its LE supported-states mask is
  `FF FF FF 1F 00…`: it can be central to several devices, but **cannot be central and
  peripheral at once**. So one radio cannot serve the phone (BBB = peripheral) and the Nano
  (BBB = central) together. Both BBBs we own have the identical chip and firmware.
- Fix options: a second, USB radio on the BBB (CSR8510 dongle, e.g. TP-Link UB400; the UB500 /
  RTL8761B does not work on kernel 4.19), or split the phone and Nano links across two BBBs.
  `neuroexo_server.py` picks the non-USB radio; the bridge picks the USB one (`NEUROEXO_BT_ADAPTER=usb`).
- Workaround in use (2026-12-09): run the arm bridge on the laptop and tunnel it with
  `ssh -R 127.0.0.1:12000:127.0.0.1:12000 debian@192.168.7.2`; BBB bridge service stopped, not disabled.
- The phone app (`react-native-ble-plx`) is BLE-only, so moving the phone to Bluetooth Classic is not an option.
- Board A runs BlueZ LE-only (`ControllerMode = le`, original in `/etc/bluetooth/main.conf.dual.bak`);
  in dual mode the laptop connected over Classic and got `br-connection-refused`.
- Killing a BLE client with SIGKILL leaves a hidden link (`hcitool con` shows it) and the Nano stops
  advertising: `sudo hcitool ledc <handle>`. The first CONNECT after a disconnect often times out; retry.
  If every CONNECT returns `org.bluez.Error.InProgress`, restart `neuroexo-arm-bridge`.
- Only one central can hold the Nano: close the arm app / bridge before connecting another.
- Laptop and Board A are bonded; when unpairing, remove the bond on both sides.

## 6. Access and operations

- BBBs: user `debian`, default password. Over USB, the first board is 192.168.7.2 (laptop 192.168.7.1)
  / 192.168.6.2. A second board on the same laptop gets no IPv4 (same subnet); reach it at its
  IPv6 link-local address: `ping -6 ff02::1%<iface>`, then `ssh debian@fe80::…%<iface>`.
- Services on the BBB: `neuroexoserver` (phone server + EEG app), `neuroexo-arm-bridge`.
- Firmware: `pio run -e teensy41 -t upload`, `pio run -e nano33ble -t upload`, or `tools/flash_and_run.sh`.
- Arm app: `tools/arm_app/arm_app.py` (`--headless`, `--mobile`); simulator needs no hardware.

## 7. Safety and temporary state (read before touching a person)

- **Overcurrent trip disabled** (`cfg.overcurrentTripA = 1.0e9f`, marked `TEMP` in `main.cpp`):
  the ESCON current-feedback pin (AN1 → Teensy 21) is not wired, so current readings (~1.5 A
  idle) are meaningless. Run with no one attached until it is wired and the trip is restored to 3 A.
- TEMP encoder status debug print in the Teensy's 1 Hz line; the encoder magnet is out of range.
- Calibration is lost on a Teensy reset; Assistive/Resistive refuse targets outside the calibrated range.
- Safety latches clear only with a stop frame (phone: `CLEAR_FAULT`, confirmed by a person).
- `tools/safety_test/production_firmware.patch` holds tuned gains not yet in the committed build;
  check `git status` before assuming the committed firmware is what is on the board.

## 8. Rules for changes

- Change a wire format → update every implementation and the tests in the same change (§4).
- Keep the firmware docs (`docs/firmware/OVERVIEW.md`, `docs/firmware/PROTOCOL.md`, `docs/firmware/CONTROL_ALGORITHM.md`) in step
  with behaviour; they contain ready-to-send packet tables whose CRCs must be recomputed.
- Don't commit `NeuroExo_Firmware/` or `NeuroExo_Web_App/` into this repo (git-ignored); they have
  their own remotes. EEG-app changes go in `NeuroExo_Firmware_Fork/`, one commit per change.
- Mirror BBB deployments in `tools/arm_app/` and keep `*.orig` backups before editing on the BBB.
