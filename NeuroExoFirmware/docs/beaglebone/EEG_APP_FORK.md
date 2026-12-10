# NeuroExo_Firmware fork (BeagleBone EEG app + phone server)

Fork of the other team's repo [liannesr/NeuroExo_Firmware](https://github.com/liannesr/NeuroExo_Firmware)
at commit `bc20c32` (2026-04-28): the Brain-eNet EEG app (`./main`, C++) and the phone BLE server
(`neuroexo_server.py`) that run on the BeagleBone Black as `~/Brain-eNet_v4`.

Code: [`NeuroExo_Firmware_Fork/`](../../../NeuroExo_Firmware_Fork/). The first commit adding that folder is that upstream snapshot unchanged (minus compiled binaries,
object files and the FIR test audio). Every later commit touching that folder is our change, so
`git log -p -- NeuroExo_Firmware_Fork` shows exactly what we did to their code.

The local clone `../NeuroExo_Firmware/` (untracked) is the upstream repo itself; keep it for pulling
their updates and merge them in here by hand.

## Our changes (arm integration, deployed on the BeagleBone 2026-12-06 to 12-09)

| File | Change |
|---|---|
| `Hardware_Interface.{hpp,cpp}` | The old robot (TCP 192.168.0.120:11999) is replaced by the NeuroExo arm: `armRequest/armStatus/armIntent/armStart/armMoveTo/armTrial/armStop/...` send one-line requests to `brain_bridge.py` on `127.0.0.1:12000` (in `NeuroExoFirmware/tools/arm_app/`), which owns the BLE link to the Nano and the safety checks. `ArmStatus` mirrors its `STATUS` reply |
| `Calibration_Collection.cpp` | Training: robot-driven move to the start position while fixating, the patient's arm trial starts on the MOVE cue, the trial ends when the arm trial ends; live `effort` updates to the phone |
| `Testing_SVM.cpp` | Testing: the same, but the arm trial starts when the SVM predicts movement; the old robot's measure-mode switch is removed. `const bool INTENT_FROM_EEG = false;` at the top: while false, intent comes from the arm app's **Intent to move** button (bridge request `INTENT`) instead of the SVM; set it to true (and rebuild) once the EEG cap is reliable |
| `globalVariables.cpp` | Settings from the app are lower-cased (`Tracking`, `Assistive`, `Low`...); "Free move" → `free` |
| `neuroexo_server.py` | Arm Check screen: commands `ARM_CHECK`/`ARM_CHECK_END`, `ARM_HOME`, `ARM_DEMO`, `ARM_CALIBRATE`, `ARM_STOP`, `CLEAR_FAULT` go to `brain_bridge.py` over one persistent connection (refused while a therapy session runs); ~10 Hz updates `position=` (% of calibrated range), `arm_state=`, `arm_msg=`, `arm_error=`, `arm_fault=`. Serves the phone on the built-in radio (non-USB adapter first) and re-advertises after the phone disconnects. `trial_end=` / `effort=` come from the C++ app |
| `deploy/` | systemd units as installed: `neuroexoserver.service`, `neuroexo-arm-bridge.service` and its drop-in `radio.conf` (`NEUROEXO_BT_ADAPTER=usb`); `neuroexoserver.any-adapter.conf` (drop-in: start once any Bluetooth adapter exists); `bluetooth.no-midi.conf` (drop-in for `bluetooth.service`: `bluetoothd -P midi`, so a connecting laptop's MIDI service doesn't trigger pairing and stop advertising). Also on the board: `ControllerMode = le` in `/etc/bluetooth/main.conf` |

## Deploying to the BeagleBone

Copy the changed files to `~/Brain-eNet_v4/` (keep the originals as `*.orig`), rebuild `./main` with
the `Makefile` (full g++ build takes about 11 min on the BeagleBone), and copy `brain_bridge.py`,
`controller.py`, `devices.py` and `protocol.py` from `NeuroExoFirmware/tools/arm_app/` to
`~/neuroexo_arm/`. Then `sudo systemctl restart neuroexo-arm-bridge neuroexoserver`.
See [CONTEXT.md](../CONTEXT.md) for the whole system.
