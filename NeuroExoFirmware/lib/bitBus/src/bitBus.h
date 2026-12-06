#pragma once
// BitBus: a software, I2C-like two-wire link for pins with no hardware I2C.
//
//   CLK  Nano A5 -> Teensy 27   push-pull, driven only by the master (Nano)
//   DAT  Nano A4 <-> Teensy 26  open drain, pull-ups on both ends, either side pulls low
//
// Idle: CLK and DAT high. START: DAT falls while CLK high. STOP: DAT rises while CLK high.
// Data changes only while CLK is low and is sampled on CLK rising, MSB first.
// After START the master sends a header byte: READ_FLAG | count for a read, count
// for a write. The receiver ACKs the header and every written byte by pulling
// DAT low on a 9th clock. Read bytes are not ACKed (the frames carry a CRC).
// A slave that runs out of read data releases DAT, so the master reads 0xFF.
// Unlike I2C there is one slave, so there is no address and no clock stretching:
// the slave must answer each CLK edge within HALF_PERIOD_US.

#include <stdint.h>

namespace BitBus {

constexpr uint8_t READ_FLAG = 0x80;
constexpr uint8_t MAX_LEN = 32;          // longest write the slave accepts
constexpr unsigned HALF_PERIOD_US = 5;   // master clock half period (~70 kHz with overhead)

// Slave side: call onChange() from a pin-change interrupt on both CLK and DAT with
// the current line levels; it returns true when the slave must pull DAT low.
class Slave {
public:
    using ReceiveFn = void (*)(const uint8_t *data, uint8_t length);  // a write ended with STOP
    using RequestFn = uint8_t (*)(const uint8_t *&data);              // a read started; return length

    Slave(ReceiveFn onReceive, RequestFn onRequest) : onReceive_(onReceive), onRequest_(onRequest) {}

    bool onChange(bool clk, bool dat) {
        const bool clkRose = clk && !lastClk_;
        const bool clkFell = !clk && lastClk_;
        const bool datFell = !dat && lastDat_;
        const bool datRose = dat && !lastDat_;
        lastClk_ = clk;
        lastDat_ = dat;

        if (clk && !clkRose) {  // DAT moved while CLK high: START or STOP
            if (datFell) {
                state_ = Header;
                bits_ = 0;
                byte_ = 0;
                ackSlot_ = false;
                drive_ = false;
            } else if (datRose) {
                if (state_ == Write) onReceive_(rx_, count_);
                state_ = Idle;
                drive_ = false;
            }
            return drive_;
        }

        if (clkRose) {
            if (ackSlot_) {
                ackSlot_ = false;  // master samples the ACK on this edge
            } else if (state_ == Header || state_ == Write) {
                byte_ = (uint8_t)((byte_ << 1) | (dat ? 1 : 0));
                if (++bits_ == 8) {
                    ack_ = takeByte(byte_);
                    ackSlot_ = true;
                    bits_ = 0;
                    byte_ = 0;
                }
            }
        } else if (clkFell) {
            if (ackSlot_) {
                drive_ = ack_;
            } else if (state_ == Read && txBit_ < txLength_ * 8u) {
                drive_ = !((tx_[txBit_ / 8] >> (7 - txBit_ % 8)) & 1);
                ++txBit_;
            } else {
                drive_ = false;
            }
        }
        return drive_;
    }

private:
    enum State : uint8_t { Idle, Header, Write, Read };

    bool takeByte(uint8_t value) {
        if (state_ == Header) {
            if (value & READ_FLAG) {
                const uint8_t available = onRequest_(tx_);
                const uint8_t wanted = value & ~READ_FLAG;
                txLength_ = available < wanted ? available : wanted;
                txBit_ = 0;
                state_ = Read;
            } else {
                count_ = 0;
                state_ = Write;
            }
            return true;
        }
        if (count_ >= MAX_LEN) return false;  // NACK: too long, the frame is dropped
        rx_[count_++] = value;
        return true;
    }

    ReceiveFn onReceive_;
    RequestFn onRequest_;
    State state_ = Idle;
    bool lastClk_ = true, lastDat_ = true;
    bool drive_ = false, ackSlot_ = false, ack_ = false;
    uint8_t bits_ = 0, byte_ = 0, count_ = 0, txLength_ = 0;
    unsigned txBit_ = 0;
    uint8_t rx_[MAX_LEN] = {};
    const uint8_t *tx_ = nullptr;
};

// Master side. Pins supplies static clk(bool high), dat(bool release), read() -> DAT
// level, and wait() for HALF_PERIOD_US.
template <class Pins>
struct Master {
    // Returns false if the slave did not ACK (absent, desynchronised or overflow).
    static bool write(const uint8_t *data, uint8_t length) {
        start();
        bool ok = length <= MAX_LEN && writeByte(length);
        for (uint8_t i = 0; ok && i < length; ++i) ok = writeByte(data[i]);
        stop();
        return ok;
    }

    // Fills all `length` bytes; bytes the slave did not send read as 0xFF.
    static bool read(uint8_t *data, uint8_t length) {
        start();
        const bool ok = length < READ_FLAG && writeByte(READ_FLAG | length);
        for (uint8_t i = 0; i < length; ++i) data[i] = ok ? readByte() : 0xFF;
        stop();
        return ok;
    }

private:
    static void start() {
        Pins::dat(true);
        Pins::clk(true);
        Pins::wait();
        // Bus recovery: a slave left mid-read holds DAT low; clock it out (the
        // slave releases once its read data is exhausted).
        for (unsigned i = 0; i < MAX_LEN * 9u * 4u && !Pins::read(); ++i) {
            Pins::clk(false);
            Pins::wait();
            Pins::clk(true);
            Pins::wait();
        }
        Pins::dat(false);
        Pins::wait();
        Pins::clk(false);
    }

    static void stop() {
        Pins::dat(false);
        Pins::wait();
        Pins::clk(true);
        Pins::wait();
        Pins::dat(true);
        Pins::wait();
    }

    static bool clockBit(bool release) {
        Pins::dat(release);
        Pins::wait();
        Pins::clk(true);
        Pins::wait();
        const bool level = Pins::read();
        Pins::clk(false);
        return level;
    }

    static bool writeByte(uint8_t value) {
        for (int bit = 7; bit >= 0; --bit) clockBit((value >> bit) & 1);
        return !clockBit(true);  // ACK = slave pulled DAT low
    }

    static uint8_t readByte() {
        uint8_t value = 0;
        for (uint8_t bit = 0; bit < 8; ++bit) value = (uint8_t)((value << 1) | clockBit(true));
        return value;
    }
};

}  // namespace BitBus
