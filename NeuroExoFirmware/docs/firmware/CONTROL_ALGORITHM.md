# NeuroExo joint control algorithm

How the Teensy 4.1 turns a trial command into motor current. Covers every mode, the safety
layers, calibration, patient-effort estimation and all tuning values.

| File | Role |
|---|---|
| `src/main.cpp` | Sensors, the 2 ms control interrupt, trial start/stop, timeouts, angle stop, the config values (`makeControlConfig()`), telemetry |
| `src/ControlAlgorithm.{h,cpp}` | The controller (`ArmAssistController`): torque laws for each mode, output limits, controller-level safety |
| `src/BaselineCalibration.{h,cpp}` | `CalibrationSweep` (sequences the 4 calibration passes) and `BaselineTable` (relaxed-arm torque vs angle, direction and speed) |
| [`PROTOCOL.md`](PROTOCOL.md) | What the BLE/I2C packets mean, mode list, status bits, trial end rules |

Values below are the ones in the working tree as of 2026-12-09. When you change one, change it
here too.

## 1. Hardware model

```text
I2C command ─▶ main.cpp trial logic ─▶ ControlAlgorithm (torque, N·m) ─▶ current (A)
                                                                           │
   AS5045 encoder (angle) ◀── joint ◀── gearbox 160:1 ◀── motor ◀── ESCON (current mode, PWM 10–90 %)
```

- **Torque ↔ current:** joint torque = Kt · I · N · η = 0.0404 N·m/A · 160 · 0.849
  ≈ **5.49 N·m per amp**. ESCON full scale 3.29 A ≈ **18 N·m** at the joint (`maxTorqueNm = 18`).
- **Command:** `Vc = (I / 3.29 A) · 3.3 V`, sign selects the DIR pin; the ESCON maps |Vc| onto
  10–90 % PWM duty. Motor is disabled whenever no trial runs (the gearbox holds the arm).
- **Angle:** AS5045 12-bit magnetic encoder (0.088° steps), degrees, 0° = arm straight,
  flexion positive. Zero is `encOffset` in `main.cpp` (re-zeroed 2026-12-10 at the arm's lowest point:
  new offset = old offset + the angle it read there). Readings that fail parity/overflow or jump > 5° are rejected; 5 rejects
  in a row re-seed the encoder and latch an E-stop if a trial is running.
- **Velocity:** encoder difference over a 50 ms window (25 samples × 2 ms). Falls back to the
  ESCON speed monitor (AN2) right after encoder rejects or before the window fills.
  Acceleration: first-order filter, α = 0.1 (~9 Hz).
- **Current feedback:** ESCON AN1 → Teensy pin 21. **Not wired**: reads ~1.5 A at rest, so the
  overcurrent trip is disabled (see §7). Patient effort never uses measured current anyway:
  in current mode the ESCON makes measured current follow the command.
- **Back-drivability:** the arm can be back-driven by the patient. Calibrate setting 1 relies on
  this (motor off, patient moves the arm) and so does Assistive's brake. Older comments and docs
  that say the joint "isn't back-drivable" date from before that was established; the effort
  estimate still works the same way (it never needed the encoder to see the push at rest).

## 2. Control loop timing

| Where | Rate | Does |
|---|---|---|
| `motorControlISR()` (IntervalTimer) | 500 Hz (2 ms, `CONTROL_DT_S`) | setpoint interpolation, target/timeout/angle-stop checks, controller step, motor output |
| `loop()` | free-running | encoder read + filtering, I2C command decoding, trial time limit, Calibrate phase changes, telemetry frame, serial output |
| I2C `receiveEvent` / `requestEvent` | on bus traffic | copy bytes in / serve the double-buffered telemetry frame; update `lastBusMs` |
| Nano poll | 100 Hz | the Nano reads telemetry every 10 ms |

## 3. Modes

The command's MODE byte selects one of two controller paths:

| Protocol mode | Controller path | `AssistMode` | Needs calibration |
|---|---|---|---|
| Neutral (2), Demo (4), Home (5) | **Timed move**: `ControlAlgorithm_Update()` | `Track` | no |
| Assistive (1) | **Effort trial**: `ControlAlgorithm_UpdateEffort()` | `PatientAssist` | yes, covering start→target |
| Resistive (0) | Effort trial | `PatientResist` | yes |
| Calibrate (3) | Effort trial | `Calibrate` | no (it makes one) |

Levels: SETTING 1/2/3 (Low/Medium/High) → `EFFORT_LEVELS` = **0.1 / 0.5 / 1.0**.
Speeds: SETTING 0/1/2 (Slow/Medium/High) → **3 / 7 / 15 °/s**.

### 3.1 Timed moves: Neutral, Demo, Home (`Track`)

`main.cpp` interpolates a setpoint from the start angle toward the target at the selected speed
(one step per 2 ms tick), then holds it on the target. Demo runs waypoints 0° → 70° → 0° (skips the
first if already within 1° of 0°); Home targets 0°.

The controller computes, with `assistance = 1.0` (robot does all the work):

```text
e          = setpoint − angle
frictionDir= sign(setpoint velocity)            while the setpoint moves
           = clamp(e / frictionRampRad, −1, 1)  once it stops (ramps in, no chatter at rest)
breakaway  = (frictionStatic − frictionComp) · exp(−vel² / stribeck²)   only when behind the setpoint
τ_track    = assistance · (Kp·e + Kd·(setpointVel − vel) + (frictionComp + breakaway)·frictionDir)
τ_track    = 0 if it would push away from the final target
τ          = τ_track + assistance · τ_gravity       (gravity comp is off: massKg = 0)
τ         −= overspeedDamping · (|vel| − softVelocityLimit) · sign(vel)   above the soft limit
```

The current limit is scaled by speed (`maxEffortScaleForSpeed`): Slow 70 %, Medium 85 %,
High 100 % of 3.29 A. Slow still clears the ~1.6 A the joint needs to break free.

**Ends:** within 1° of the target (`TargetReached`). **Faults:** tracking error > 10° latches an
E-stop (timed moves only).

### 3.2 Effort trials: the moving reference

The patient-driven modes and Calibrate share one structure. The robot always holds the joint on
a **moving reference** `ref`; the mode only decides how fast `ref` moves. Each tick:

1. **Advance the reference:** `ref += dir · refSpeed · dt`, never past the end of the motion.
2. **Leash:** `ref` stays within `trackLeashRad` (3°) of the joint. In Assistive the leash is
   one-sided: `ref` is not dragged forward when the patient gets ahead.
3. **Stuck detection:** lead ≥ 80 % of the leash means the joint is stuck (latched until the lead
   falls to 30 %). While stuck, `refSpeed` may not increase. On breaking free, `ref` snaps back to
   30 % of the leash ahead so the joint doesn't surge to make up the lag.
4. **Torque:**
   ```text
   τ = dir · baseline(angle, dir, refSpeed) + Kp_t·(ref − angle) + Kd_t·(dir·refSpeed − vel) + I
   ```
   `baseline()` is the calibrated relaxed-arm torque (feedforward; 0 while calibrating).
   `I` is clamped to ±maxTorque and bleeds off quickly (20 ms) if the joint overruns the
   reference by > 30 % of the leash (stick-slip breakaway), so it doesn't fling the arm.
5. **Mode-specific shaping** (below), then the shared output limits (§6).
6. **Patient effort** (not during Calibrate), low-passed at 3 Hz:
   ```text
   effort = relaxedNeed − dir · τ_commanded
   relaxedNeed = baseline(angle, dir, refSpeed)     while moving
               = staticNeed(angle, dir)             while stuck (breakaway torque)
   ```
   Positive = the patient is helping toward the target; negative = resisting. This is what the
   telemetry reports as `patientEffortCentiNm`.
7. **Next reference speed:** mode target speed, but never more than `approachGain · remaining`
   (2/s, i.e. 20 °/s at 10° away) and never below the 1 °/s creep; changes are rate-limited to
   `refAccel` (60 °/s²).

**Ends:** at or past the target within 1.5° (`TargetReached`).

### 3.3 Assistive: "bicep workout" (`PatientAssist`)

A fixed-pace curl. The patient sets the pace up to a cap, and the robot brakes them if they go faster.

- **Pace:** `speed = creep + clamp(effort / workoutPushNm, 0, 1) · (workoutSpeed − creep)`:
  no push → 1 °/s creep, a ~1 N·m push → full pace 5 °/s (same at every level).
- **Patient ahead of the reference** (lead < 0): forward feedforward fades out over the first
  1° ahead, the integral is frozen and bleeds off (0.2 s), and a stiff spring brakes them:
  `brake = workoutBrakeKp · (degrees ahead)` ≈ 5 N·m per degree.
- **Brake cap:** total backward torque ≤ `level · workoutMaxBrakeNm` → **0.6 / 3 / 6 N·m**
  (Low/Medium/High). Below the cap the pace holds; a stronger patient moves faster against a
  steady load.
- **Let go:** if the arm moves backward faster than 3 °/s while the reference is behind it (the brake
  is pulling it back), the reference parks at the arm and the integral resets, so the robot
  never pulls the arm back.
- **Abort:** effort < −2 N·m for 0.3 s (pushing against the motion) → trial ends with
  `PatientResisting`.

### 3.4 Resistive (`PatientResist`)

- Reference speed fixed at **10 °/s** (slowing near the target as above).
- Torque cap: the robot pushes at most `relaxedNeed + level · resistMaxTorqueNm` toward travel;
  `resistMaxTorqueNm = maxTorqueNm = 18 N·m`, so the cap beyond the relaxed need is
  **1.8 / 9 / 18 N·m** (Low/Medium/High, in practice also limited by 3.29 A). Resisting harder
  than that stalls the arm; the integral stops winding up while capped.
- Time limit uses the 10 °/s speed.

### 3.5 Calibrate (`Calibrate`) and the baseline table

**Setting 0, sweep to the target:** with the patient relaxed, `CalibrationSweep` runs 4 passes from
the start angle A to target B: A→B slow (5 °/s), B→A slow, A→B fast (20 °/s), B→A fast. Each pass
restarts the reference from rest at the current angle. Range must be ≥ 10°; the start may be
up to 0.5° outside the angle stop (it is clamped to the edge).

Recording (`BaselineTable`, 2° bins from −150° to 80°, per direction × speed):

- A sample (`dir · τ_commanded`) is added only once the pass has travelled ≥ 2°, the reference
  is at ≥ 95 % of the pass speed, and the joint is within 50 % of the leash.
- Slow passes also record the **breakaway** peak torque before the joint moves 0.18° (two
  encoder counts) → `staticNeed()`.
- `finalize()`: bins with ≥ 3 samples are averaged; each row needs ≥ 60 % of bins measured;
  gaps are linearly interpolated, ends hold the nearest value. Otherwise the table is invalid.
- More than 2 jams mid-pass (stick-slip) → calibration rejected.
- `lookup(angle, dir, speed)` interpolates between the slow and fast rows by speed (holds the
  nearest row outside 5–20 °/s).

**Setting 1, patient's max first** (`main.cpp`, `CalPhase`):

1. `MeasureMax`: previous baseline cleared, **motor off for 10 s**, the patient moves the arm as
   far as they can. The largest angle (capped at the 80° forward limit) is the top.
2. Top < 20° → ends with no calibration stored.
3. `Return`: Home move to 0° at Medium speed.
4. Sweep 0° → top as setting 0.

`MotionActive` stays set through all phases (one trial from the outside).

**Stall:** during Calibrate, moving < 0.5° in 3 s ends the trial (`TrialTimeout`).
`Calibrated` status bit = `BaselineValid()`. A Teensy reset loses the table. Assistive/Resistive
start only if `BaselineCovers(start, target)`.

## 4. Trial lifecycle (`main.cpp`)

- **Start** (`beginTrial`): ignored while a trial runs or an E-stop is latched (send Stop
  first); target must be within the joint limits **0°..80°** (`motorLimit`). Sets the time limit
  = move time at the slowest speed the mode can run + 5 s (Calibrate: the 4 pass times + 4 × 3 s).
- **End conditions** (first wins): target reached; Stop frame; safety fault; Assistive resistance
  abort; time limit (`TrialTimeout`); Nano silent on I2C for 250 ms (`CommandTimeout`);
  Calibrate stall or sweep done.
- On any end: motor disabled, controller reset, effort reported as 0.
- **Stop frame:** ends any trial and clears a latched E-stop. The Nano sends one when its BLE
  central disconnects.

## 5. Safety layers

| Layer | Trigger | Result |
|---|---|---|
| Config check | any config value missing/inconsistent (`configReady`) | controller stays `UNINITIALIZED`, outputs 0 |
| Invalid input | non-finite angle/velocity/current/dt, or setpoint/target | E-stop `InvalidInput` (reason 1) |
| Soft over-speed | \|vel\| > 90 °/s | extra damping 3 N·m·s/rad × excess (timed moves) |
| Hard over-speed | \|vel\| > 300 °/s | E-stop `Overspeed` (2) |
| Overcurrent | \|I_meas\| > trip for 25 ticks (50 ms) | E-stop `Overcurrent` (3). **Disabled: trip = 1e9 A (TEMP)** |
| Tracking error | timed moves, \|setpoint − angle\| > 10° | E-stop, reason from controller (0 tracking) |
| Software angle stop | angle < −5° or > 90.5° during a trial (ISR) | E-stop `AngleLimit` (4). A trial starting outside may only move back inward |
| Joint limits | at/over 80° no forward torque, at/under 0° no backward torque | torque zeroed in that direction; targets outside 0..80° refused |
| Output limits | always | \|τ\| ≤ 18 N·m, \|I\| ≤ 3.29 A × speed scale |
| Encoder | 5 rejected readings in a row | re-seed; E-stop if a trial is running |
| Link | no I2C traffic for 250 ms | trial ends, `CommandTimeout` |
| Time limit | see §4 | trial ends, `TrialTimeout` |

An E-stop latches `SafetyFault` in telemetry; control frames are ignored until a Stop frame.

**`DISABLE_SAFETIES`** (build flag, default 0, defined in `ControlAlgorithm.h`): bench testing
only. Turns off the over-speed, overcurrent, angle stop, joint limits, tracking error, link
timeout, time limit and Calibrate stall checks. Never build it for use with a person.

## 6. Configuration values (`makeControlConfig()` in `main.cpp`)

| Parameter | Value | Meaning |
|---|---|---|
| `kpNmPerRad`, `kdNmSPerRad` | 400, 20 | Timed-move PD (≈ 7 N·m per degree), tuned on the built arm with no limb (2026-12-04) |
| `frictionCompNm` | 3.0 | Sliding friction feedforward (~0.55 A) |
| `frictionStaticNm` | 3.0 | = sliding: breakaway kick disabled (it caused a 9.5 Hz shake at Slow) |
| `frictionRampRad`, `frictionStribeckRadPerSec` | 1°, 1.5 °/s | Friction ramp at rest; breakaway fade speed |
| `massKg`, `centerOfMassM` | 0, 0 | Gravity compensation off |
| `soft/hardVelocityLimit`, `overspeedDamping` | 90 °/s, 300 °/s, 3 | Over-speed handling |
| `maxTorqueNm`, `maxCurrentA` | 18, 3.29 | Output limits |
| `overcurrentTripA`, `overcurrentTicks` | **1e9 (TEMP)**, 25 | Restore to 3.0 A once AN1 is wired |
| `trackKp/Ki/Kd` | 60, 150, 2 | Effort-mode reference PID (1° behind ≈ 1 N·m) |
| `trackLeashRad` | 3° | Max reference lead |
| `refAccelRadPerSec2` | 60 °/s² | Reference speed rate limit |
| `approachGainPerSec` | 2 | Slow-down near the target |
| `effortFilterHz` | 3 | Effort low-pass |
| `effortDeadbandNm` | 0.5 | **Configured but not used** by the current laws |
| `creepMinRadPerSec` | 1 °/s | Slowest reference speed |
| `resistAbortNm`, `resistAbortSec` | 2, 0.3 | Assistive abort on pushing back |
| `resistSpeedRadPerSec`, `resistMaxTorqueNm` | 10 °/s, 18 | Resistive |
| `workoutSpeedRadPerSec`, `workoutPushNm` | 5 °/s, 1.0 | Assistive pace and the push that reaches it |
| `workoutBrakeKpNmPerRad`, `workoutMaxBrakeNm` | 300 (≈5 N·m/°), 6 | Assistive brake and its cap at High |
| `calSlowRadPerSec`, `calFastRadPerSec` | 5 °/s, 20 °/s | Calibration passes |

Other constants in `main.cpp`: target tolerance 1.5° (effort) / 1.0° (timed), time-limit margin
5 s, calibration minimum range 10°, patient-max window 10 s and minimum 20°, angle stop
−4.5°/90° + 0.5° tolerance, joint limits 0°/80°, Neutral tracking fault 10°.

## 7. Known limitations and open items

- **Overcurrent trip disabled** and current telemetry meaningless until ESCON AN1 is wired
  (see the top-level README's *Temporary Bench-Testing Changes*).
- Gains were tuned with **no limb attached**; retune Assistive/Resistive on a person.
- Gravity compensation is off; the relaxed-arm baseline absorbs gravity instead, so the baseline
  only holds for the posture it was recorded in.
- Calibration is volatile (lost on reset) and the BLE telemetry does not report its range; the
  arm app and `brain_bridge.py` remember the last range they ran.
- `effortDeadbandNm` is unused; the effort shown in telemetry is filtered but not dead-banded.
- `tools/safety_test/production_firmware.patch` must match the working tree after control
  changes; the safety test results in [`tests/safety/RESULTS.md`](../tests/safety/RESULTS.md) were taken with it.

## 8. Testing

- Simulator for the host side: `tools/arm_app` (`SimulatedDevice`) and its unit tests; it does
  not run this controller code.
- On hardware, with nobody attached: the arm app's Demo/Home/Neutral, then Calibrate, then
  Assistive/Resistive; watch the Teensy's `[Teensy Telemetry]` line and the live visualizer
  (`tools/visualizer`, it plots setpoint/reference, velocity, effort).
- `tools/safety_test/safety_test.py` exercises the trips (fault injection via
  `safety_test_build.patch`).
