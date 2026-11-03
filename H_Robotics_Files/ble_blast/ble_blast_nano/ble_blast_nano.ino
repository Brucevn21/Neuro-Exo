// Minimal packet counter. Counts every write on DATA; after 2 s of silence it
// reports the total (notify + readable) and resets for the next run.
#include <ArduinoBLE.h>

BLEService service("b7e22000-6a2b-4f10-9c31-8b674045a901");
BLECharacteristic dataChar("b7e22001-6a2b-4f10-9c31-8b674045a901",
                           BLEWriteWithoutResponse | BLEWrite, 20);
// Report: big-endian uint32 count + uint32 last seq received (first 4 bytes of packet)
BLECharacteristic reportChar("b7e22002-6a2b-4f10-9c31-8b674045a901",
                             BLERead | BLENotify, 8);

const uint32_t QUIET_MS = 2000;
volatile uint32_t count = 0, lastSeq = 0, lastRxMs = 0;

void onData(BLEDevice, BLECharacteristic c) {
  const uint8_t* p = c.value();
  if (c.valueLength() >= 4)
    lastSeq = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
  ++count;
  lastRxMs = millis();
}

void report(uint32_t n, uint32_t seq) {
  uint8_t r[8];
  for (int i = 0; i < 4; ++i) {
    r[i] = uint8_t(n >> (24 - 8 * i));
    r[4 + i] = uint8_t(seq >> (24 - 8 * i));
  }
  reportChar.writeValue(r, sizeof(r));
  Serial.print("REPORT received=");
  Serial.print(n);
  Serial.print(" lastSeq=");
  Serial.println(seq);
}

void setup() {
  Serial.begin(115200);
  if (!BLE.begin()) { while (true) delay(1000); }
  BLE.setLocalName("BleBlast");
  BLE.setConnectionInterval(6, 6);  // request 7.5 ms; central decides
  BLE.setAdvertisedService(service);
  service.addCharacteristic(dataChar);
  service.addCharacteristic(reportChar);
  BLE.addService(service);
  dataChar.setEventHandler(BLEWritten, onData);
  report(0, 0);
  BLE.advertise();
}

void loop() {
  BLE.poll();
  if (count && uint32_t(millis() - lastRxMs) >= QUIET_MS) {
    report(count, lastSeq);
    count = 0;
    lastSeq = 0;
  }
  if (!BLE.connected()) BLE.advertise();
}
