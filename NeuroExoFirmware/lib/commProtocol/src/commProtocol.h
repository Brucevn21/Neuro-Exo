#ifndef __COMM_PROTOCOL_H__
#define __COMM_PROTOCOL_H__

#include <stdint.h>

namespace NeuroExoProtocol {

constexpr uint8_t START_BYTE = 0x02;
constexpr uint8_t STOP_BYTE = 0x03;
constexpr uint8_t MESSAGE_CONTROL = 0x10;
constexpr uint8_t MESSAGE_TELEMETRY = 0x11;
constexpr uint8_t MESSAGE_STOP = 0x12;
constexpr uint8_t CONTROL_PAYLOAD_SIZE = 4;
constexpr uint8_t TELEMETRY_PAYLOAD_SIZE = 7;
constexpr uint8_t FRAME_OVERHEAD = 5;
constexpr uint8_t MAX_PAYLOAD_SIZE = TELEMETRY_PAYLOAD_SIZE;
constexpr uint8_t MAX_FRAME_SIZE = FRAME_OVERHEAD + MAX_PAYLOAD_SIZE;
constexpr uint32_t FRAME_TIMEOUT_MS = 25;
constexpr uint32_t COMMAND_TIMEOUT_MS = 250;

enum class TelemetryStatus : uint8_t {
    None = 0,
    MotionActive = 1 << 0,
    CommandTimeout = 1 << 1,
    InvalidCommand = 1 << 2,
    SafetyFault = 1 << 3,
    TargetReached = 1 << 4,    // Last trial ended at its target
    TrialTimeout = 1 << 5,     // Last trial was aborted by the trial time limit
    Calibrated = 1 << 6,       // A baseline calibration is stored (Assistive/Resistive allowed)
    PatientResisting = 1 << 7  // Last Assistive trial was aborted: patient pushed against it
};

enum class Mode : uint8_t {
    Resistive = 0,  // Robot moves toward the target while the patient pushes against it
    Assistive = 1,  // Bicep workout: fixed-pace curl, pushing ahead of the pace is braked
    Neutral = 2,    // Robot-driven timed move (passive range of motion)
    Calibrate = 3,  // Relaxed baseline sweep to the target and back (setting 1: to the patient's max)
    Demo = 4,       // No one attached: timed sweep 0 -> 70 -> 0 deg (target ignored)
    Home = 5        // Timed move to 0 deg (target ignored)
};

enum class Speed : uint8_t {
    Slow = 0,
    Medium = 1,
    High = 2
};

// Assistive/Resistive level: 1 Low, 2 Medium, 3 High.
constexpr uint8_t MIN_LEVEL = 1;
constexpr uint8_t MAX_LEVEL = 3;

struct __attribute__((packed)) ControlPacket {
    Mode mode = Mode::Neutral;
    // Neutral/Demo/Home: Speed (0..2). Assistive/Resistive: level (1..3).
    // Calibrate: 0 = sweep to the target, 1 = patient moves to their max first (target unused).
    uint8_t setting = static_cast<uint8_t>(Speed::Medium);
    int16_t targetAngleDeg = 0;  // ignored by Demo and Home
};

struct __attribute__((packed)) TelemetryPacket {
    int16_t currentAngleDeg = 0;
    int16_t currentMilliAmps = 0;
    uint8_t status = 0;
    // Estimated patient torque toward the target, 0.01 N*m units; negative = resisting.
    int16_t patientEffortCentiNm = 0;
};

struct Frame {
    uint8_t type = 0;
    uint8_t length = 0;
    uint8_t payload[MAX_PAYLOAD_SIZE] = {};
};

uint8_t crc8(const uint8_t *data, uint8_t length);
uint8_t encodeControlFrame(const ControlPacket &packet, uint8_t *frame);
uint8_t encodeTelemetryFrame(const TelemetryPacket &packet, uint8_t *frame);
uint8_t encodeStopFrame(uint8_t *frame);
bool decodeControlFrame(const Frame &frame, ControlPacket &packet);
bool isStopFrame(const Frame &frame);
bool decodeTelemetryFrame(const Frame &frame, TelemetryPacket &packet);

class FrameParser {
public:
    FrameParser();
    void reset();
    void push(uint8_t value);
    bool hasFrame() const { return frameReady_; }
    bool takeFrame(Frame &frame);

private:
    enum class State : uint8_t { WaitingForStart, Type, Length, Payload, Checksum, Stop };
    State state_;
    Frame frame_;
    uint8_t payloadIndex_;
    uint8_t checksum_;
    bool frameReady_;
};

static_assert(sizeof(ControlPacket) == CONTROL_PAYLOAD_SIZE, "Control payload layout changed");
static_assert(sizeof(TelemetryPacket) == TELEMETRY_PAYLOAD_SIZE, "Telemetry payload layout changed");

} // namespace NeuroExoProtocol

#endif // __COMM_PROTOCOL_H__
