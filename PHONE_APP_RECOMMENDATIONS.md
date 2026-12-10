# Phone app: recommended changes for the arm

Implemented on branch **`arm-integration`** of the phone app repo
(`NeuroExo_Web_App`, commit `d10ceb3`, local until pushed). They rely on the BeagleBone
side (`neuroexoserver` + `brain_bridge.py`) and the Teensy's Calibrate setting 1.

| Change | Why |
|---|---|
| App-wide arm error banner (`arm_error=`), safety-fault banner with confirmed **Clear fault** | Arm failures were invisible; a latched fault must be cleared by a person |
| Trial end reasons (`trial_end=`): target reached, pushed against the arm, safety stop, timeout, link lost | Every ending looked the same |
| Bigger STOP that is never disabled; stop is sent before leaving the screen | It greyed out while other commands were sending |
| Calibration stages: homing (`prepareForMax`), "bend as far as you can" (`max`), "relax" (`calibrating`) | The arm now measures the patient's max, then calibrates that range |
| Live patient effort (`effort=`, N·m) during the move stage | Feedback on how hard the patient pushes |
| Arm Check: status lights, arm message, Home / Calibrate / Demo (confirmed), STOP ARM | Check the arm without starting a session |
| Auto-reconnect with a "Reconnecting" banner | BLE drops needed a manual reconnect |
| One-line description of the selected mode and level in settings | Levels now mean specific torques |

Not done: consistent mode/level capitalisation (the BeagleBone accepts either), and a
"Retry" action on the error banner. The per-patient range setting was dropped: the
calibration now measures it.
