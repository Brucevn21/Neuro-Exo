/*
 * NeuroExoFirmware - Combined I2C + PID Motor Controller
 *
 * This firmware is now the primary project firmware for the Neuro-Exo system.
 * It combines the working behavior from the DemoFolder:
 * - I2C slave communication from the Nano 33 BLE master
 * - Trajectory interpolation and PID motor control
 * - Encoder-based position feedback and safety checks
 */

#include <IntervalTimer.h>
#include "motorDriver.h"
#include "pinMap4.1.h"
#include "AS5045.h"
#include "encoder_utils.h"
#include "luu_utils.h"
#include "ControlAlgorithm.h"
#include "commProtocol.h"
#include <Wire.h>

// I2C slave to the Nano: Teensy 18 (SDA) <-> Nano A4, Teensy 19 (SCL) <-> Nano A5.
const int SLAVE_ADDR = 0x08;
volatile bool triggerMotor = false;

// End-to-end latency test (tools/latency_test): "LAT,<stage>,<seq>" lines on USB serial.
// seq rides in the patientEffort field of telemetry (unused in Neutral/Home trials).
#ifndef LATENCY_LOG
#define LATENCY_LOG 0
#endif
#if LATENCY_LOG
const float LAT_MOVE_DEG = 2.0f;                // encoder change that counts as "motor moving"
volatile uint16_t latSeq = 0;
volatile int32_t latServedSeq = -1;             // set by the bus ISR, printed from loop()
bool latArmed = false;
float latStartDeg = 0.0f;
#endif

volatile NeuroExoProtocol::Mode lastCommandedMode = NeuroExoProtocol::Mode::Neutral;
volatile NeuroExoProtocol::Speed lastCommandedSpeed = NeuroExoProtocol::Speed::Medium;
volatile uint8_t lastCommandedSetting = 0;      // raw setting byte, for logging
volatile float effortLevel = 0.5f;              // Assistive/Resistive level, EFFORT_LEVELS (0.1 / 0.5 / 1.0)
volatile float patientEffortNm = 0.0f;          // latest effort estimate (effort modes)
volatile float trialDir = 1.0f;                 // +1 / -1 travel direction of the trial
volatile uint8_t i2cReceiveBuffer[32];
volatile uint8_t i2cReceiveLength = 0;
volatile bool i2cReceiveReady = false;
uint8_t telemetryBuffers[2][NeuroExoProtocol::MAX_FRAME_SIZE] = {};
volatile uint8_t activeTelemetryBuffer = 0;
volatile uint8_t telemetryFrameLength = 0;
bool invalidCommand = false;

// ---- Trial state ----
// A single control packet starts a trial; it ends when the joint reaches the
// target, a stop packet arrives, a safety fault trips, an Assistive patient
// resists, or the time limit expires (move time at the slowest speed the mode
// can run + margin). A Calibrate trial ends when its sweep is done.
// motorMotionActive is "trial active".
const float TRIAL_TARGET_TOLERANCE_DEG = 1.5f;
const float TIMED_TARGET_TOLERANCE_DEG = 1.0f;  // Neutral/Demo/Home settle closer
const unsigned long TRIAL_TIMEOUT_MARGIN_MS = 5000;
const float CALIBRATION_MIN_RANGE_DEG = 10.0f;
const unsigned long CALIBRATION_PASS_MARGIN_MS = 3000;  // accelerating / settling per pass
unsigned long trialStartMs = 0;
unsigned long trialTimeLimitMs = 0;
volatile bool trialTargetReached = false;
volatile bool trialTimedOut = false;
volatile bool trialPatientResisting = false;   // last Assistive trial aborted on resistance
// Demo and Home are constant-speed moves like Neutral but pick their own targets. Demo
// runs through the waypoints in order, one leg each, skipping the first
// if the joint already starts there.
const float HOME_ANGLE_DEG = 0.0f;
const float DEMO_WAYPOINTS_DEG[] = {0.0f, 70.0f, 0.0f};
const uint8_t DEMO_WAYPOINT_COUNT = sizeof(DEMO_WAYPOINTS_DEG) / sizeof(DEMO_WAYPOINTS_DEG[0]);
volatile uint8_t demoWaypoint = 0;             // index of the waypoint being moved to
// One-shot events from the control ISR, reported by loop().
volatile bool calibrationFinishedEvent = false;
volatile bool resistanceAbortEvent = false;
volatile bool angleStopEvent = false;
volatile bool linkLostEvent = false;
volatile bool calibrationStalledEvent = false;

// Calibrate drags its reference along with the joint, so the tracking check can't see a motor
// that isn't responding (e.g. unpowered). Good sweeps pause up to 1.7 s at the turnarounds.
const float CALIBRATION_STALL_DEG = 0.5f;
const uint32_t CALIBRATION_STALL_MS = 3000;
volatile float calibrationMovedDeg = 0.0f;      // angle at the last real movement
volatile uint32_t calibrationMovedMs = 0;

// Calibrate setting 1 ("patient max"): the motor is off for CAL_MAX_WINDOW_MS while the patient
// moves the back-drivable arm as far as they can; the furthest flexion (capped at the forward
// limit) is the top of the range. The robot then returns to 0 deg (Neutral speed) and runs the
// normal sweep 0 -> top. Under CAL_MAX_MIN_DEG the calibration ends without a baseline.
const uint8_t CAL_SETTING_PATIENT_MAX = 1;
const unsigned long CAL_MAX_WINDOW_MS = 10000;
const float CAL_MAX_MIN_DEG = 20.0f;
const NeuroExoProtocol::Speed CAL_RETURN_SPEED = NeuroExoProtocol::Speed::Medium;
enum class CalPhase : uint8_t { None, MeasureMax, Return };
volatile CalPhase calPhase = CalPhase::None;
volatile float calMaxDeg = 0.0f;
volatile bool calReturnArrived = false;  // Return reached 0 deg; the ISR holds it there

// The Nano polls telemetry every 10-20 ms while its BLE link is up. If it goes quiet for
// COMMAND_TIMEOUT_MS mid-trial (frozen, unplugged), no Stop could arrive, so end the trial.
volatile uint32_t lastBusMs = 0;
volatile bool trialLinkLost = false;            // last trial ended this way

// Software angle stop: the control ISR cuts the motor and latches an E-stop the
// moment the joint leaves this range. A trial that starts outside it may only
// move back inward: how far out the joint may be only shrinks as it returns.
const float ANGLE_STOP_MIN_DEG = -4.5f;  // trips at -5 deg once the tolerance is added
const float ANGLE_STOP_MAX_DEG = 90.0f;
const float ANGLE_STOP_TOLERANCE_DEG = 0.5f;      // encoder jitter (0.09 deg steps) at the edge is not leaving it
const float ANGLE_STOP_RETURN_MARGIN_DEG = 0.5f;  // encoder jitter while returning inward
volatile float angleStopAllowanceDeg = 0.0f;    // degrees outside the range this trial may still be

float degOutsideAngleStop(float deg) {
    return fmaxf(fmaxf(deg - ANGLE_STOP_MAX_DEG, ANGLE_STOP_MIN_DEG - deg), 0.0f);
}

motorWiring_t motorWiring;
motorLimit_t motorLimit;
dir_t direction;
const float MOTOR_VCC_V = 3.3f; // must match motor's Vcc constructor arg below
motorDriver motor(1, (char*)"NeuroExo Joint", MOTOR_VCC_V, 8);

AS5045 myAS5045(AS5045_CS_PIN, AS5045_CLK_PIN, AS5045_DATA_PIN, 0xFF, 3);
unsigned int encBinary;
float encRaw;
volatile float encDeg = 0.0f;
float encRange[2] = {180, -180};
float encOffset = 62.89f;  // re-zeroed 2026-12-10 at the arm's lowest point: read 3.78 deg with 59.11
int nbits = 16;
// The loop reads the encoder every ~0.1 ms, so a real jump of several degrees
// between reads is impossible: treat it as a bad read and hold the last value.
// Several bad reads in a row re-seed from the encoder and, mid-trial, latch an
// E-stop, so a dead or disconnected encoder still stops the motor.
const float ENCODER_MAX_JUMP_DEG = 5.0f;
const uint8_t ENCODER_MAX_CONSECUTIVE_REJECTS = 5;
bool encSeeded = false;
uint8_t encConsecutiveRejects = 0;
unsigned long encRejectedReads = 0;            // since the last debug line
unsigned long encInvalidReads = 0;             // of those, failed parity/status

volatile float interpolateBegin = 0.0f;
volatile float interpolateEnd = 45.0f;
volatile float setPointInterpolated = 0.0f;
volatile bool interpInitialized = false;
volatile float interpSpeedDegPerSec = 7.0f;
volatile float interpIncrement = 0.0f;           // signed setpoint step per control tick
float Vc = 0.0f;
IntervalTimer motorControlTimer;

volatile bool motorMotionActive = false;
unsigned long lastDebugTime = 0;
const unsigned long DEBUG_INTERVAL_MS = 1000;

// Robot-driven modes that follow the interpolated trajectory at a Speed setting.
bool isTimedMode(NeuroExoProtocol::Mode mode) {
    return mode == NeuroExoProtocol::Mode::Neutral || mode == NeuroExoProtocol::Mode::Demo ||
           mode == NeuroExoProtocol::Mode::Home;
}

// Neutral/Demo/Home speed setting controls both the constant setpoint speed and
// the fraction of the controller's max current that may be commanded. Below
// ~2 deg/s the joint advances in half-motor-turn steps (cogging), so Slow stays above it.
float speedDegPerSecFor(NeuroExoProtocol::Speed speed) {
    switch (speed) {
        case NeuroExoProtocol::Speed::Slow:   return 3.0f;
        case NeuroExoProtocol::Speed::High:   return 15.0f;
        case NeuroExoProtocol::Speed::Medium:
        default:                              return 7.0f;
    }
}

// Slow must still clear the ~1.6 A the joint needs to break free (70 % = 2.3 A).
float maxEffortScaleForSpeed(NeuroExoProtocol::Speed speed) {
    switch (speed) {
        case NeuroExoProtocol::Speed::Slow:   return 0.70f;
        case NeuroExoProtocol::Speed::High:   return 1.0f;
        case NeuroExoProtocol::Speed::Medium:
        default:                              return 0.85f;
    }
}

volatile float measuredVelocityDegPerSec = 0.0f;
volatile float measuredAccelDegPerSec2 = 0.0f;
volatile float measuredMotorCurrentA = 0.0f;

float lastVelDegPerSec = 0.0f;
unsigned long lastKinematicMicros = 0;
// Joint velocity is the encoder's travel over a 50 ms rolling window (the mean
// of the 2 ms samples in it), so one encoder count (~0.088 deg) is 1.8 deg/s,
// not a 44 deg/s spike. Acceleration is its derivative, low-pass filtered
// (alpha 0.1 ~ 9 Hz cutoff at 2 ms).
const unsigned long KINEMATIC_SAMPLE_US = 2000;
const uint8_t VELOCITY_WINDOW_SAMPLES = 25;    // x 2 ms = 50 ms
const float ACCEL_FILTER_ALPHA = 0.1f;
float encWindowDeg[VELOCITY_WINDOW_SAMPLES] = {};
unsigned long encWindowMicros[VELOCITY_WINDOW_SAMPLES] = {};
uint8_t encWindowIndex = 0;
uint8_t encWindowFill = 0;
// Backup: the ESCON's speed output (analog out on pin 20), averaged over every
// loop pass in each 2 ms sample. Used while the encoder isn't trustworthy: not
// yet seeded, or a read rejected within the last window. It is biased by up to
// ~6 deg/s and reads ~0 at +3 deg/s (no speed sensor on the ESCON?), so it is
// only a fallback. Bench fit against encoder slope at +/-3, 7, 15 deg/s (10-bit
// ADC counts): zero = idle reading, slope = linear fit; positive motion lowers it.
const bool VELOCITY_FROM_ESCON_ALWAYS = false;  // TEMP comparison: ESCON speed as the primary source
const float VELOCITY_SENSOR_ZERO_COUNTS = 600.0f;
const float VELOCITY_SENSOR_COUNTS_PER_DEG_S = -1.3585f;
uint32_t velocityCountsSum = 0;
uint32_t velocityCountsN = 0;
volatile float escVelocityDegPerSec = 0.0f;
bool velocityFromEscon = true;
unsigned long lastEncRejectMicros = 0;
unsigned long lastStreamTime = 0;
const unsigned long STREAM_INTERVAL_MS = 20; // 50 Hz feed for the live visualizer
const bool STREAM_JOINT_CSV = true;           // true to feed the live visualizer

// ESCON analog out 1: 0 V = -7 A, 1.65 V = 0 A, 3.3 V = +7 A.
const float CURRENT_SENSOR_ZERO_V = 1.65f;
const float CURRENT_SENSOR_A_PER_V = 7.0f / 1.65f;

// ---- Controller tuning (see ControlAlgorithm.cpp) ----
// Conservative starting values from the control-algorithm PDF; tune on the
// bench with no one attached first.
const float CONTROL_DT_S = 0.002f;            // motorControlTimer period
const float RAD_PER_DEG = 0.01745329f;
// ESCON Studio current set-value at 90 % PWM duty. MUST be set to match the
// ESCON configuration; while 0 the controller stays off and the motor is never enabled.
const float ESCON_FULL_SCALE_CURRENT_A = 3.29f;
const float EFFORT_LEVELS[3] = {0.1f, 0.5f, 1.0f};  // Low / Medium / High (share of the motor's max torque)
const float NEUTRAL_ASSISTANCE = 1.0f;        // Neutral mode: robot does all the work (passive motion)
const float NEUTRAL_MAX_TRACKING_ERROR_DEG = 10.0f;  // Neutral only

NeuroExoControl::ControlConfig makeControlConfig() {
    NeuroExoControl::ControlConfig cfg;
    cfg.esconFullScaleCurrentA = ESCON_FULL_SCALE_CURRENT_A;
    cfg.kpNmPerRad = 400.0f;                  // tuned on the built arm, no limb (2026-12-04)
    cfg.kdNmSPerRad = 20.0f;
    cfg.frictionCompNm = 3.0f;                // ~0.55 A: keeps the joint sliding once it moves (bench-tuned, no limb)
    cfg.frictionRampRad = 1.0f * RAD_PER_DEG;
    cfg.frictionStaticNm = 3.0f;              // = frictionCompNm: no breakaway kick, it caused a 9.5 Hz shake at Slow
    cfg.frictionStribeckRadPerSec = 1.5f * RAD_PER_DEG;
    cfg.massKg = 0.0f;                        // Set limb + brace mass to enable gravity compensation
    cfg.centerOfMassM = 0.0f;
    cfg.softVelocityLimitRadPerSec = 90.0f * RAD_PER_DEG;
    cfg.overspeedDampingNmSPerRad = 3.0f;
    cfg.hardVelocityLimitRadPerSec = 300.0f * RAD_PER_DEG;
    cfg.maxTorqueNm = 18.0f;                  // ~3.29 A at the joint
    cfg.maxCurrentA = 3.29f;                  // ESCON full scale, ~18 N*m at the joint
    cfg.overcurrentTripA = 1.0e9f;            // TEMP: overcurrent trip disabled (current sense pin unconnected)
    cfg.overcurrentTicks = 25;                // 50 ms at 2 ms per tick

    // Patient-driven modes (Assistive / Resistive / Calibrate). Starting values;
    // tune on the bench with no one attached first.
    cfg.trackKpNmPerRad = 60.0f;              // 1 deg behind the reference -> ~1 N*m
    cfg.trackKiNmPerRadS = 150.0f;
    cfg.trackKdNmSPerRad = 2.0f;
    cfg.trackLeashRad = 3.0f * RAD_PER_DEG;
    cfg.refAccelRadPerSec2 = 60.0f * RAD_PER_DEG;
    cfg.approachGainPerSec = 2.0f;            // slows to 20 deg/s at 10 deg from the target
    cfg.effortFilterHz = 3.0f;
    cfg.effortDeadbandNm = 0.5f;
    cfg.creepMinRadPerSec = 1.0f * RAD_PER_DEG;   // Assistive with no push
    cfg.resistAbortNm = 2.0f;
    cfg.resistAbortSec = 0.3f;
    cfg.resistSpeedRadPerSec = 10.0f * RAD_PER_DEG;
    cfg.resistMaxTorqueNm = cfg.maxTorqueNm;  // level x motor max: High (1.0) -> the motor's full torque against the patient
    cfg.workoutSpeedRadPerSec = 5.0f * RAD_PER_DEG;   // full pace, every level
    cfg.workoutPushNm = 1.0f;                 // Assistive: a light push reaches full pace (weak patients)
    cfg.workoutBrakeKpNmPerRad = 300.0f;      // ~5 N*m per deg ahead
    cfg.workoutMaxBrakeNm = 6.0f;             // brake caps: Low 0.6, Medium 3, High 6 N*m (weak-patient scale)
    cfg.calSlowRadPerSec = 5.0f * RAD_PER_DEG;
    cfg.calFastRadPerSec = 20.0f * RAD_PER_DEG;
    return cfg;
}

NeuroExoControl::AssistMode effortModeFor(NeuroExoProtocol::Mode mode) {
    switch (mode) {
        case NeuroExoProtocol::Mode::Assistive: return NeuroExoControl::AssistMode::PatientAssist;
        case NeuroExoProtocol::Mode::Resistive: return NeuroExoControl::AssistMode::PatientResist;
        case NeuroExoProtocol::Mode::Calibrate: return NeuroExoControl::AssistMode::Calibrate;
        default:                                return NeuroExoControl::AssistMode::Track;
    }
}

// Set when the controller or the Neutral tracking check faults. Control
// packets are ignored until a stop packet clears it.
volatile bool safetyEstopLatched = false;
volatile NeuroExoControl::EstopReason lastEstopReason = NeuroExoControl::EstopReason::None;
volatile float commandedCurrentA = 0.0f;

void motorControlISR();
void processI2CCommand();
void updateTelemetryFrame();

void stopMotor() {
    Vc = 0.0f;
    commandedCurrentA = 0.0f;
    motor.disable();
}

void motorControlISR() {
    const NeuroExoProtocol::Mode mode = lastCommandedMode;
    const bool timedMove = isTimedMode(mode);

    if (timedMove && motorMotionActive) {
        if (!interpInitialized) {
            interpolateBegin = encDeg;
            setPointInterpolated = interpolateBegin;
            const float step = interpSpeedDegPerSec * CONTROL_DT_S;
            interpIncrement = interpolateEnd >= interpolateBegin ? step : -step;
            interpInitialized = true;
        }
        if (fabsf(interpolateEnd - setPointInterpolated) > fabsf(interpIncrement)) {
            setPointInterpolated += interpIncrement;
        } else {
            // Trajectory finished: hold the setpoint on the target until the joint arrives.
            setPointInterpolated = interpolateEnd;
        }
    }

    // Timed moves must settle within tolerance; patient-driven modes can lurch
    // past the target, so reaching or passing it counts.
    const bool atTarget = timedMove ? fabsf(encDeg - interpolateEnd) <= TIMED_TARGET_TOLERANCE_DEG
                                    : trialDir * (encDeg - interpolateEnd) >= -TRIAL_TARGET_TOLERANCE_DEG;
    if (motorMotionActive && mode == NeuroExoProtocol::Mode::Demo && atTarget &&
        demoWaypoint + 1 < DEMO_WAYPOINT_COUNT) {
        // Demo leg done: start the move to the next waypoint from here.
        demoWaypoint++;
        interpolateEnd = DEMO_WAYPOINTS_DEG[demoWaypoint];
        interpInitialized = false;
    } else if (motorMotionActive && calPhase == CalPhase::Return && atTarget) {
        calReturnArrived = true;  // loop() starts the sweep from here; keep holding until then
    } else if (motorMotionActive && mode != NeuroExoProtocol::Mode::Calibrate && atTarget) {
        trialTargetReached = true;
        motorMotionActive = false;
        interpInitialized = false;
    }

    if (!motorMotionActive) {
        stopMotor();
        patientEffortNm = 0.0f;
        ControlAlgorithm_Reset();
        return;
    }

    const uint32_t busMs = lastBusMs;  // read before millis(): a poll in between must not make the gap negative
    if (!DISABLE_SAFETIES && millis() - busMs > NeuroExoProtocol::COMMAND_TIMEOUT_MS) {
        trialLinkLost = true;
        linkLostEvent = true;
        stopMotor();
        motorMotionActive = false;
        interpInitialized = false;
        return;
    }

    if (calPhase == CalPhase::MeasureMax) {
        // Motor off: the patient moves the back-drivable arm; keep the furthest flexion.
        stopMotor();
        calMaxDeg = fmaxf(calMaxDeg, encDeg);
        return;
    }

    if (!DISABLE_SAFETIES && mode == NeuroExoProtocol::Mode::Calibrate) {
        if (fabsf(encDeg - calibrationMovedDeg) > CALIBRATION_STALL_DEG) {
            calibrationMovedDeg = encDeg;
            calibrationMovedMs = millis();
        } else if (millis() - calibrationMovedMs > CALIBRATION_STALL_MS) {
            trialTimedOut = true;
            calibrationStalledEvent = true;
            stopMotor();
            motorMotionActive = false;
            return;
        }
    }

    const float outsideDeg = degOutsideAngleStop(encDeg);
    if (!DISABLE_SAFETIES && outsideDeg > fmaxf(angleStopAllowanceDeg, ANGLE_STOP_TOLERANCE_DEG)) {
        safetyEstopLatched = true;
        lastEstopReason = NeuroExoControl::EstopReason::AngleLimit;
        angleStopEvent = true;
        stopMotor();
        motorMotionActive = false;
        interpInitialized = false;
        return;
    }
    angleStopAllowanceDeg = outsideDeg > 0.0f
                                ? fminf(angleStopAllowanceDeg, outsideDeg + ANGLE_STOP_RETURN_MARGIN_DEG)
                                : 0.0f;

    NeuroExoControl::ControlInput in;
    in.angleRad = encDeg * RAD_PER_DEG;
    in.setpointRad = setPointInterpolated * RAD_PER_DEG;
    in.targetRad = interpolateEnd * RAD_PER_DEG;
    in.velocityRadPerSec = measuredVelocityDegPerSec * RAD_PER_DEG;
    in.measuredCurrentA = measuredMotorCurrentA;
    in.dtSec = CONTROL_DT_S;
    in.mode = effortModeFor(mode);
    in.atForwardLimit = !DISABLE_SAFETIES && encDeg >= motorLimit.forwardLimit;
    in.atBackwardLimit = !DISABLE_SAFETIES && encDeg <= motorLimit.backwardLimit;

    NeuroExoControl::ControlOutput out;
    float currentA;
    bool trackingFault = false;
    if (timedMove) {
        trackingFault = !DISABLE_SAFETIES && fabsf(setPointInterpolated - encDeg) > NEUTRAL_MAX_TRACKING_ERROR_DEG;
        in.assistance = NEUTRAL_ASSISTANCE;
        in.currentLimitScale = maxEffortScaleForSpeed(lastCommandedSpeed);
        currentA = ControlAlgorithm_Update(in, out);
    } else {
        in.assistance = effortLevel;
        in.currentLimitScale = 1.0f;
        currentA = ControlAlgorithm_UpdateEffort(in, out);
        setPointInterpolated = out.referenceRad / RAD_PER_DEG;
        patientEffortNm = out.patientEffortNm;
        if (out.calibrationDone || out.patientResisting) {
            calibrationFinishedEvent = out.calibrationDone;
            trialPatientResisting = out.patientResisting;
            resistanceAbortEvent = out.patientResisting;
            stopMotor();
            motorMotionActive = false;
            return;
        }
    }
    const NeuroExoControl::SafetyState state = ControlAlgorithm_GetSafetyState();

    if (trackingFault || state != NeuroExoControl::SafetyState::ACTIVE) {
        if (trackingFault || state == NeuroExoControl::SafetyState::ESTOP_FAULT) {
            safetyEstopLatched = true;
            lastEstopReason = ControlAlgorithm_GetEstopReason();
        }
        stopMotor();
        motorMotionActive = false;
        interpInitialized = false;
        return;
    }

    // ESCON in current mode: |current| maps onto the 10-90 % PWM window via
    // the driver's 0..MOTOR_VCC_V input range; sign selects the DIR pin.
    commandedCurrentA = currentA;
    Vc = (currentA / ESCON_FULL_SCALE_CURRENT_A) * MOTOR_VCC_V;
    motor.enable();
    motor.rotate(Vc, direction);
}

void receiveEvent(int howMany) {
    lastBusMs = millis();
    if (howMany < 1 || howMany > (int)sizeof(i2cReceiveBuffer) || i2cReceiveReady) {
        while (Wire.available()) {
            Wire.read();
        }
        return;
    }
    for (uint8_t i = 0; i < (uint8_t)howMany && Wire.available(); ++i) {
        i2cReceiveBuffer[i] = Wire.read();
    }
    while (Wire.available()) {
        Wire.read();
    }
    i2cReceiveLength = (uint8_t)howMany;
    i2cReceiveReady = true;
}

void requestEvent() {
    lastBusMs = millis();
    const uint8_t *frame = telemetryBuffers[activeTelemetryBuffer];
    Wire.write(frame, telemetryFrameLength);
#if LATENCY_LOG
    latServedSeq = (int16_t)((frame[8] << 8) | frame[9]);
#endif
}

// Starts a trial from the current angle. Callers check motorMotionActive / E-stop first.
bool beginTrial(NeuroExoProtocol::Mode mode, uint8_t setting, int16_t targetAngleDeg) {
    float startDeg = encDeg;
    uint8_t firstDemoWaypoint = 0;
    if (mode == NeuroExoProtocol::Mode::Demo &&
        fabsf(startDeg - DEMO_WAYPOINTS_DEG[0]) <= TIMED_TARGET_TOLERANCE_DEG) {
        firstDemoWaypoint = 1;
    }
    float targetDeg = (float)targetAngleDeg;
    if (mode == NeuroExoProtocol::Mode::Demo) {
        targetDeg = DEMO_WAYPOINTS_DEG[firstDemoWaypoint];
    } else if (mode == NeuroExoProtocol::Mode::Home) {
        targetDeg = HOME_ANGLE_DEG;
    }
    if (!DISABLE_SAFETIES && (targetDeg > motorLimit.forwardLimit || targetDeg < motorLimit.backwardLimit)) {
        Serial.println("[Teensy] Ignored: target outside the joint limits");
        return false;
    }
    const float startOutsideDeg = degOutsideAngleStop(startDeg);
    if (startOutsideDeg > 0.0f && mode == NeuroExoProtocol::Mode::Calibrate) {
        if (startOutsideDeg > ANGLE_STOP_TOLERANCE_DEG) {
            // The sweep returns to its start, which would trip the angle stop.
            Serial.println("[Teensy] Ignored: joint outside the angle stop range, move it back before calibrating");
            return false;
        }
        // Homing can rest a hair outside: sweep from the edge itself, not from out there.
        startDeg = fminf(fmaxf(startDeg, ANGLE_STOP_MIN_DEG), ANGLE_STOP_MAX_DEG);
    }
    const float distanceRad = fabsf(targetDeg - startDeg) * RAD_PER_DEG;
    const NeuroExoControl::AssistMode effortMode = effortModeFor(mode);
    // Only Assistive/Resistive have a level (validated 1..3); setting 0 (Slow, Calibrate) must not index it.
    const bool leveled = mode == NeuroExoProtocol::Mode::Assistive || mode == NeuroExoProtocol::Mode::Resistive;
    const float level = leveled ? EFFORT_LEVELS[setting - 1] : 1.0f;
    float speedDegPerSec = interpSpeedDegPerSec;
    unsigned long moveMs = 0;

    if (isTimedMode(mode)) {
        speedDegPerSec = speedDegPerSecFor(static_cast<NeuroExoProtocol::Speed>(setting));
        // Demo travels through every remaining waypoint at the same speed.
        float travelDeg = fabsf(targetDeg - startDeg);
        if (mode == NeuroExoProtocol::Mode::Demo) {
            for (uint8_t i = firstDemoWaypoint + 1; i < DEMO_WAYPOINT_COUNT; ++i) {
                travelDeg += fabsf(DEMO_WAYPOINTS_DEG[i] - DEMO_WAYPOINTS_DEG[i - 1]);
            }
        }
        moveMs = (unsigned long)(1000.0f * travelDeg / speedDegPerSec);
    } else if (mode == NeuroExoProtocol::Mode::Calibrate) {
        if (distanceRad < CALIBRATION_MIN_RANGE_DEG * RAD_PER_DEG) {
            Serial.println("[Teensy] Ignored: calibration range under 10 deg");
            return false;
        }
        const NeuroExoControl::ControlConfig &cfg = ControlAlgorithm_GetConfig();
        const float sweepSec = 2.0f * distanceRad / cfg.calSlowRadPerSec + 2.0f * distanceRad / cfg.calFastRadPerSec;
        moveMs = (unsigned long)(sweepSec * 1000.0f) + 4 * CALIBRATION_PASS_MARGIN_MS;
    } else {
        if (!ControlAlgorithm_BaselineCovers(startDeg * RAD_PER_DEG, targetDeg * RAD_PER_DEG)) {
            Serial.println("[Teensy] Ignored: no calibration covering this range (run Calibrate first)");
            return false;
        }
        moveMs = (unsigned long)(1000.0f * distanceRad / ControlAlgorithm_MinTrialSpeedRadPerSec(effortMode, level));
    }

    noInterrupts();
    lastCommandedMode = mode;
    lastCommandedSetting = setting;
    if (isTimedMode(mode)) {
        lastCommandedSpeed = static_cast<NeuroExoProtocol::Speed>(setting);
    }
    effortLevel = level;
    trialDir = targetDeg >= startDeg ? 1.0f : -1.0f;
    demoWaypoint = firstDemoWaypoint;
    interpolateEnd = targetDeg;
    interpSpeedDegPerSec = speedDegPerSec;
    interpInitialized = false;
    trialTargetReached = false;
    trialTimedOut = false;
    trialLinkLost = false;
    trialPatientResisting = false;
    patientEffortNm = 0.0f;
    angleStopAllowanceDeg = startOutsideDeg > 0.0f ? startOutsideDeg + ANGLE_STOP_RETURN_MARGIN_DEG : 0.0f;
    if (!isTimedMode(mode)) {
        ControlAlgorithm_BeginEffortTrial(effortMode, startDeg * RAD_PER_DEG, targetDeg * RAD_PER_DEG, level);
        setPointInterpolated = startDeg;
    }
    trialStartMs = millis();
    calibrationMovedDeg = encDeg;
    calibrationMovedMs = trialStartMs;
    trialTimeLimitMs = moveMs + TRIAL_TIMEOUT_MARGIN_MS;
    motorMotionActive = true;
#if LATENCY_LOG
    latStartDeg = encDeg;
    latArmed = true;
#endif
    interrupts();
    switch (mode) {
        case NeuroExoProtocol::Mode::Calibrate:
            Serial.println("[Teensy] Calibration started - keep the arm relaxed");
            break;
        case NeuroExoProtocol::Mode::Demo:
            Serial.println("[Teensy] Demo started - sweeping 0 -> 70 -> 0 deg, no one attached");
            break;
        case NeuroExoProtocol::Mode::Home:
            Serial.println("[Teensy] Homing to 0 deg");
            break;
        default:
            Serial.println("[Teensy] Trial started");
            break;
    }
    return true;
}

void beginPatientMaxCalibration() {
    ControlAlgorithm_ClearBaseline();  // a failed run must not report the previous calibration
    noInterrupts();
    lastCommandedMode = NeuroExoProtocol::Mode::Calibrate;
    lastCommandedSetting = CAL_SETTING_PATIENT_MAX;
    calPhase = CalPhase::MeasureMax;
    calMaxDeg = encDeg;
    calReturnArrived = false;
    trialTargetReached = false;
    trialTimedOut = false;
    trialLinkLost = false;
    trialPatientResisting = false;
    patientEffortNm = 0.0f;
    interpInitialized = false;
    trialStartMs = millis();
    trialTimeLimitMs = CAL_MAX_WINDOW_MS + TRIAL_TIMEOUT_MARGIN_MS;
    motorMotionActive = true;
    interrupts();
    Serial.println("[Teensy] Calibration: motor off - move the arm as far as you can (10 s)");
}

void processI2CCommand() {
    uint8_t localBuffer[32];
    uint8_t localLength = 0;
    noInterrupts();
    if (i2cReceiveReady) {
        localLength = i2cReceiveLength;
        for (uint8_t i = 0; i < localLength; ++i) {
            localBuffer[i] = i2cReceiveBuffer[i];
        }
        i2cReceiveReady = false;
    }
    interrupts();
    if (localLength == 0) {
        return;
    }

    NeuroExoProtocol::FrameParser parser;
    for (uint8_t i = 0; i < localLength; ++i) {
        parser.push(localBuffer[i]);
    }
    NeuroExoProtocol::Frame frame;
    NeuroExoProtocol::ControlPacket packet;
    if (!parser.takeFrame(frame)) {
        invalidCommand = true;
        Serial.print("[Teensy] Invalid command frame (");
        Serial.print(localLength);
        Serial.println(" bytes)");
        return;
    }

    if (NeuroExoProtocol::isStopFrame(frame)) {
        invalidCommand = false;
        // Stop ends any trial and acknowledges a latched E-stop.
        noInterrupts();
        motorMotionActive = false;
        interpInitialized = false;
        safetyEstopLatched = false;
        interrupts();
        Serial.println("[Teensy] Stop received - trial ended");
        return;
    }

    if (!NeuroExoProtocol::decodeControlFrame(frame, packet)) {
        invalidCommand = true;
        Serial.print("[Teensy] Invalid command frame (");
        Serial.print(localLength);
        Serial.println(" bytes)");
        return;
    }

#if LATENCY_LOG
    Serial.println("LAT,teensy_cmd_rx,");
#endif
    Serial.print("[Teensy] Command received - Target: ");
    Serial.print(packet.targetAngleDeg);
    Serial.print(" deg | Mode: ");
    Serial.print((int)packet.mode);
    Serial.print(" | Setting: ");
    Serial.println((int)packet.setting);

    invalidCommand = false;
    if (safetyEstopLatched) {
        Serial.println("[Teensy] Ignored: safety E-stop latched (send stop to clear)");
        return;
    }
    if (motorMotionActive) {
        Serial.println("[Teensy] Ignored: trial in progress (send stop first)");
        return;
    }

    if (packet.mode == NeuroExoProtocol::Mode::Calibrate && packet.setting == CAL_SETTING_PATIENT_MAX) {
        beginPatientMaxCalibration();
        return;
    }
    beginTrial(packet.mode, packet.setting, packet.targetAngleDeg);
}

void updateTelemetryFrame() {
    NeuroExoProtocol::TelemetryPacket packet;
    packet.currentAngleDeg = (int16_t)lroundf(encDeg);
    packet.currentMilliAmps = (int16_t)lroundf(measuredMotorCurrentA * 1000.0f);
    const float effortCentiNm = patientEffortNm * 100.0f;
    packet.patientEffortCentiNm = (int16_t)lroundf(fmaxf(-32767.0f, fminf(32767.0f, effortCentiNm)));
    packet.status = static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::None);
    if (motorMotionActive) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::MotionActive);
    }
    if (trialTargetReached) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::TargetReached);
    }
    if (trialTimedOut) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::TrialTimeout);
    }
    if (ControlAlgorithm_BaselineValid()) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::Calibrated);
    }
    if (trialPatientResisting) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::PatientResisting);
    }
    if (trialLinkLost) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::CommandTimeout);
    }
    if (safetyEstopLatched) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::SafetyFault);
    }
    if (invalidCommand) {
        packet.status |= static_cast<uint8_t>(NeuroExoProtocol::TelemetryStatus::InvalidCommand);
    }

#if LATENCY_LOG
    packet.patientEffortCentiNm = (int16_t)(++latSeq & 0x7FFF);
#endif
    const uint8_t nextBuffer = 1 - activeTelemetryBuffer;
    const uint8_t length = NeuroExoProtocol::encodeTelemetryFrame(packet, telemetryBuffers[nextBuffer]);
    noInterrupts();
    telemetryFrameLength = length;
    activeTelemetryBuffer = nextBuffer;
    interrupts();
}

void setup() {
    Serial.begin(115200);

    pinMode(LED, OUTPUT);
    digitalWrite(LED, HIGH);

    if (!myAS5045.begin()) {
        Serial.println("Error setting up AS5045");
    }

    motorWiring.enablePin = ENABLE_PIN;
    motorWiring.dirPin = DIR_PIN;
    motorWiring.pwmPin = PWM_PIN;
    motorWiring.BWSwitchPin = 0;
    motorWiring.FWSwitchPin = 0;

    motorLimit.forwardLimit = 80.0f;
    motorLimit.backwardLimit = 0.0f;  // targets stay at 0 deg or above, well inside the angle stop

    direction.FORWARD = LOW;
    direction.BACKWARD = HIGH;

    motor.init(motorWiring, motorLimit);

    ControlAlgorithm_SetConfig(makeControlConfig());

    lastKinematicMicros = micros();
    lastVelDegPerSec = 0.0f;

    motorControlTimer.begin(motorControlISR, 2000);
    motorControlTimer.priority(128);

    Wire.begin(SLAVE_ADDR);
    Wire.onReceive(receiveEvent);
    Wire.onRequest(requestEvent);
    updateTelemetryFrame();

    if (DISABLE_SAFETIES) {
        Serial.println("!!! DISABLE_SAFETIES build: ALL motion safeties are OFF - bench test only !!!");
    }
    Serial.println("========================================");
    Serial.println("NeuroExoFirmware - Main Controller");
    Serial.println("========================================");
    Serial.println("I2C Slave Ready. Waiting for joint packets...");
    if (!ControlAlgorithm_IsConfigured()) {
        Serial.println("WARNING: controller config incomplete (set ESCON_FULL_SCALE_CURRENT_A). Motor will stay disabled.");
    }
    const NeuroExoControl::ControlConfig &cfg = ControlAlgorithm_GetConfig();
    Serial.print("Controller - Kp: ");
    Serial.print(cfg.kpNmPerRad);
    Serial.print(" N*m/rad, Kd: ");
    Serial.print(cfg.kdNmSPerRad);
    Serial.print(" N*m*s/rad, max current: ");
    Serial.print(cfg.maxCurrentA);
    Serial.println(" A");
    Serial.println();
}

// Advances Calibrate setting 1: max window -> return to 0 deg -> sweep 0 -> max.
void stepPatientMaxCalibration() {
    if (calPhase == CalPhase::None) {
        return;
    }
    if (!motorMotionActive) {  // stopped, timed out, link lost or E-stop
        calPhase = CalPhase::None;
        return;
    }
    if (calPhase == CalPhase::MeasureMax && millis() - trialStartMs >= CAL_MAX_WINDOW_MS) {
        const float topDeg = fminf(calMaxDeg, motorLimit.forwardLimit);
        noInterrupts();
        motorMotionActive = false;
        calPhase = CalPhase::None;
        interrupts();
        Serial.print("[Teensy] Calibration: patient max ");
        Serial.print(calMaxDeg, 1);
        Serial.println(" deg");
        if (topDeg < CAL_MAX_MIN_DEG) {
            Serial.println("[Teensy] Calibration failed - the arm reached under 20 deg");
            return;
        }
        calMaxDeg = topDeg;
        calPhase = CalPhase::Return;
        if (!beginTrial(NeuroExoProtocol::Mode::Home, static_cast<uint8_t>(CAL_RETURN_SPEED), 0)) {
            calPhase = CalPhase::None;
        }
    } else if (calPhase == CalPhase::Return && calReturnArrived) {
        noInterrupts();
        motorMotionActive = false;
        calPhase = CalPhase::None;
        calReturnArrived = false;
        interrupts();
        beginTrial(NeuroExoProtocol::Mode::Calibrate, 0, (int16_t)lroundf(calMaxDeg));
    }
}

void loop() {
    unsigned long currentTime = millis();

    processI2CCommand();
    noInterrupts();
    const bool timeLimitHit = !DISABLE_SAFETIES && motorMotionActive && millis() - trialStartMs > trialTimeLimitMs;
    if (timeLimitHit) {
        motorMotionActive = false;
        trialTimedOut = true;
    }
    interrupts();
    if (timeLimitHit) {
        Serial.println("[Teensy] Trial aborted - time limit exceeded");
    }
    stepPatientMaxCalibration();
    if (calibrationFinishedEvent) {
        calibrationFinishedEvent = false;
        Serial.println(ControlAlgorithm_BaselineValid()
                           ? "[Teensy] Calibration complete"
                           : "[Teensy] Calibration failed - not enough steady motion, run it again");
        ControlAlgorithm_PrintBaselineSummary();
    }
    if (resistanceAbortEvent) {
        resistanceAbortEvent = false;
        Serial.println("[Teensy] Trial aborted - patient pushing against the motion");
    }
    if (linkLostEvent) {
        linkLostEvent = false;
        Serial.println("[Teensy] Trial aborted - Nano stopped responding");
    }
    if (calibrationStalledEvent) {
        calibrationStalledEvent = false;
        Serial.println("[Teensy] Calibration aborted - the arm is not moving (check motor power)");
    }
    if (angleStopEvent) {
        angleStopEvent = false;
        Serial.print("[Teensy] SOFTWARE STOP - joint at ");
        Serial.print(encDeg, 2);
        Serial.println(" deg left the 0..90 deg range (E-stop latched, send stop to clear)");
    }

    encBinary = myAS5045.read();
    encRaw = EncDeg(encBinary);
    const float encReadDeg = EncCalib(encRange, encOffset, encRaw);
    // Parity and CORDIC overflow only: this magnet sits outside the AS5045's
    // recommended field range, so valid()'s MagINC/MagDEC/LIN alarms are always set.
    const bool encReadValid = myAS5045.parityOk() && !(myAS5045.status() & AS5045_STATUS_COF);
    if (!encReadValid) {
        encInvalidReads++;
    }
    if (encReadValid && (!encSeeded || fabsf(encReadDeg - encDeg) <= ENCODER_MAX_JUMP_DEG)) {
        encDeg = encReadDeg;
        encSeeded = true;
        encConsecutiveRejects = 0;
    } else {
        encRejectedReads++;
        lastEncRejectMicros = micros();
        if (++encConsecutiveRejects >= ENCODER_MAX_CONSECUTIVE_REJECTS && !DISABLE_SAFETIES) {
            noInterrupts();
            if (motorMotionActive) {
                motorMotionActive = false;
                interpInitialized = false;
                safetyEstopLatched = true;
                lastEstopReason = NeuroExoControl::EstopReason::InvalidInput;
            }
            interrupts();
            if (encReadValid) {
                encDeg = encReadDeg;
            }
            encWindowFill = 0;  // don't differentiate across the re-seed jump
            encConsecutiveRejects = 0;
            Serial.println("[Teensy] Encoder re-seeded after repeated jumps (E-stop if a trial was running)");
        }
    }

    velocityCountsSum += analogRead(ESCON_AN2);
    velocityCountsN++;
    unsigned long nowMicros = micros();
    if (nowMicros - lastKinematicMicros >= KINEMATIC_SAMPLE_US) {
        float dtSec = (nowMicros - lastKinematicMicros) * 1.0e-6f;
        const float counts = (float)velocityCountsSum / velocityCountsN;
        escVelocityDegPerSec = (counts - VELOCITY_SENSOR_ZERO_COUNTS) / VELOCITY_SENSOR_COUNTS_PER_DEG_S;

        // Window of the last 50 ms of encoder samples; the oldest is overwritten next.
        const uint8_t oldest = encWindowFill < VELOCITY_WINDOW_SAMPLES ? 0 : encWindowIndex;
        const float oldestDeg = encWindowDeg[oldest];
        const unsigned long oldestMicros = encWindowMicros[oldest];
        const bool windowEmpty = encWindowFill == 0;
        encWindowDeg[encWindowIndex] = encDeg;
        encWindowMicros[encWindowIndex] = nowMicros;
        encWindowIndex = (encWindowIndex + 1) % VELOCITY_WINDOW_SAMPLES;
        if (encWindowFill < VELOCITY_WINDOW_SAMPLES) {
            encWindowFill++;
        }
        velocityFromEscon = VELOCITY_FROM_ESCON_ALWAYS || !encSeeded || windowEmpty ||
                            nowMicros - lastEncRejectMicros < VELOCITY_WINDOW_SAMPLES * KINEMATIC_SAMPLE_US;
        float vel = velocityFromEscon
                        ? escVelocityDegPerSec
                        : (encDeg - oldestDeg) / ((nowMicros - oldestMicros) * 1.0e-6f);
        float rawAcc = (vel - lastVelDegPerSec) / dtSec;
        float acc = ACCEL_FILTER_ALPHA * rawAcc + (1.0f - ACCEL_FILTER_ALPHA) * measuredAccelDegPerSec2;

        measuredVelocityDegPerSec = vel;
        measuredAccelDegPerSec2 = acc;

        lastVelDegPerSec = vel;
        lastKinematicMicros = nowMicros;
        velocityCountsSum = 0;
        velocityCountsN = 0;
    }

    int adcCurrent = analogRead(ESCON_AN1);
    float currentVoltage = (3.3f * (float)adcCurrent) / 1023.0f;
    measuredMotorCurrentA = (currentVoltage - CURRENT_SENSOR_ZERO_V) * CURRENT_SENSOR_A_PER_V;
    updateTelemetryFrame();
#if LATENCY_LOG
    if (latArmed && fabsf(encDeg - latStartDeg) >= LAT_MOVE_DEG) {
        latArmed = false;
        Serial.println("LAT,teensy_moved,");
    }
    if (latServedSeq >= 0) {
        const int32_t served = latServedSeq;
        latServedSeq = -1;
        Serial.print("LAT,teensy_tel_tx,");
        Serial.println(served);
    }
#endif

    // Compact CSV line consumed by the Python live joint visualizer.
    if (STREAM_JOINT_CSV && currentTime - lastStreamTime >= STREAM_INTERVAL_MS) {
        lastStreamTime = currentTime;
        Serial.print("JOINT,");
        Serial.print(encDeg, 2);
        Serial.print(',');
        Serial.print(setPointInterpolated, 2);
        Serial.print(',');
        Serial.print(interpolateEnd, 2);
        Serial.print(',');
        Serial.print(Vc, 2);
        Serial.print(',');
        Serial.print(measuredVelocityDegPerSec, 2);
        Serial.print(',');
        Serial.print(motorMotionActive ? 1 : 0);
        Serial.print(',');
        Serial.print(measuredAccelDegPerSec2, 2);
        Serial.print(',');
        Serial.print(measuredMotorCurrentA, 4);
        Serial.print(',');
        Serial.print(currentTime);
        Serial.print(',');
        Serial.print(patientEffortNm, 2);
        Serial.print(',');
        Serial.print((int)lastCommandedMode);
        Serial.print(',');
        Serial.println((int)lastCommandedSetting);
    }

    if (currentTime - lastDebugTime >= DEBUG_INTERVAL_MS) {
        lastDebugTime = currentTime;
        Serial.print("[Teensy Telemetry] Target: ");
        Serial.print(interpolateEnd, 2);
        Serial.print(" deg | Current: ");
        Serial.print(encDeg, 2);
        Serial.print(" deg | Current Draw: ");
        Serial.print(measuredMotorCurrentA * 1000.0f, 2);
        Serial.print(" mA | Cmd: ");
        Serial.print(commandedCurrentA * 1000.0f, 2);
        Serial.print(" mA | Effort: ");
        Serial.print(patientEffortNm, 2);
        Serial.print(" N*m | Vel: ");
        Serial.print(measuredVelocityDegPerSec, 2);
        Serial.print(velocityFromEscon ? " deg/s (ESCON backup)" : " deg/s (encoder)");
        Serial.print(", ESCON ");
        Serial.print(escVelocityDegPerSec, 2);
        Serial.print(" | Enc rejects: ");
        Serial.print(encRejectedReads);
        Serial.print(" (parity/status: ");
        Serial.print(encInvalidReads);
        Serial.print(')');
        Serial.print(" | TEMP enc raw ");      // TEMP diagnostic
        Serial.print(encBinary);
        Serial.print(" status 0b");
        Serial.print(myAS5045.status(), BIN);
        encRejectedReads = 0;
        encInvalidReads = 0;
        if (safetyEstopLatched) {
            Serial.print(" | E-STOP reason ");
            Serial.print((int)lastEstopReason);
            Serial.print(" (0=tracking, 1=invalid input, 2=overspeed, 3=overcurrent, 4=angle stop)");
        }
        Serial.println();
    }
}
