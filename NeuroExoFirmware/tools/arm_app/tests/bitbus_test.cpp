// Host simulation of lib/bitBus: the real Master and Slave on a simulated open-drain bus.
#include <cassert>
#include <cstdio>
#include <cstring>
#include "bitBus.h"

static uint8_t received[64];
static int receivedLength = -1;
static uint8_t telemetry[16];
static uint8_t telemetryLength = 0;

static void onReceive(const uint8_t *data, uint8_t length) {
    memcpy(received, data, length);
    receivedLength = length;
}
static uint8_t onRequest(const uint8_t *&data) {
    data = telemetry;
    return telemetryLength;
}

static BitBus::Slave slave(onReceive, onRequest);
static bool slavePresent = true;
static bool clkLine = true, masterRelease = true, slaveDrive = false;

static bool datLine() { return masterRelease && !slaveDrive; }

// Every change of either line raises the slave's pin interrupt, including its own DAT changes.
static void settle(bool oldClk, bool oldDat) {
    while (slavePresent && (clkLine != oldClk || datLine() != oldDat)) {
        oldClk = clkLine;
        oldDat = datLine();
        slaveDrive = slave.onChange(clkLine, datLine());
    }
}

struct SimPins {
    static void clk(bool high) { bool c = clkLine, d = datLine(); clkLine = high; settle(c, d); }
    static void dat(bool release) { bool c = clkLine, d = datLine(); masterRelease = release; settle(c, d); }
    static bool read() { return datLine(); }
    static void wait() {}
};
using Bus = BitBus::Master<SimPins>;

int main() {
    const uint8_t command[7] = {0x02, 0x10, 0x04, 0x02, 0x00, 0x00, 0x50};

    // Write arrives intact and is ACKed.
    assert(Bus::write(command, sizeof command));
    assert(receivedLength == 7 && memcmp(received, command, 7) == 0);

    // Read returns the slave's frame.
    for (int i = 0; i < 12; ++i) telemetry[i] = (uint8_t)(0xA5 ^ (i * 37));
    telemetryLength = 12;
    uint8_t in[16];
    assert(Bus::read(in, 12));
    assert(memcmp(in, telemetry, 12) == 0);

    // Reading more than the slave has pads with 0xFF.
    assert(Bus::read(in, 16));
    assert(memcmp(in, telemetry, 12) == 0);
    for (int i = 12; i < 16; ++i) assert(in[i] == 0xFF);

    // Every byte value survives a write.
    uint8_t all[32];
    for (int start = 0; start < 256; start += 32) {
        for (int i = 0; i < 32; ++i) all[i] = (uint8_t)(start + i);
        assert(Bus::write(all, 32));
        assert(receivedLength == 32 && memcmp(received, all, 32) == 0);
    }

    // Too-long write is refused, not delivered as a valid length.
    uint8_t big[33] = {};
    receivedLength = -1;
    assert(!Bus::write(big, 33));
    assert(receivedLength == -1);

    // Slave abandoned mid-read with DAT held low: the next transaction recovers.
    for (int i = 0; i < 12; ++i) telemetry[i] = 0x00;
    SimPins::clk(true); SimPins::wait(); SimPins::dat(false); SimPins::clk(false);  // START
    for (int bit = 7; bit >= 0; --bit) {  // header: read 12
        SimPins::dat(((BitBus::READ_FLAG | 12) >> bit) & 1); SimPins::clk(true); SimPins::clk(false);
    }
    SimPins::dat(true); SimPins::clk(true); SimPins::clk(false);  // ACK clock
    SimPins::clk(true); SimPins::clk(false);                      // one data bit, then the master "resets"
    assert(!datLine());
    receivedLength = -1;
    assert(Bus::write(command, sizeof command));
    assert(receivedLength == 7 && memcmp(received, command, 7) == 0);

    // No slave: nothing ACKs.
    slavePresent = false;
    slaveDrive = false;
    assert(!Bus::write(command, sizeof command));
    assert(!Bus::read(in, 12));
    for (int i = 0; i < 12; ++i) assert(in[i] == 0xFF);

    puts("bitbus ok");
    return 0;
}
