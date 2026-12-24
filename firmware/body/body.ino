// OpenRB-150 experimental full-body controller. Stock image stays locked.
#include <Arduino.h>
#include "inputs.h"
#include "control.h"

const groenie::Range calibration[groenie::axes] = {};  // no measured limits yet
groenie::Body body;
uint32_t lastTick;
uint8_t rx[groenie::commandSize], tx[groenie::stateSize];
int received, sent = sizeof(tx);
bool ready = false;

bool enabled() {
  return Serial.dtr() && digitalRead(2) == LOW && digitalRead(3) == LOW;
}

// Serial1 has automatic turnaround on OpenRB. Collect complete status packets,
// including stuffing. The common controller checks IDs, lengths and both CRCs.
int exchangeBus(const uint8_t* data, int length, uint8_t* out, int capacity, int count) {
  const uint32_t start = micros();
  if (!enabled() && body.fault == groenie::OK) return -1;
  if (Serial1.write(data, length) != size_t(length)) return -1;
  Serial1.flush();
  int n = 0, offset = 0;
  while (count) {
    if (micros() - start > 7000 || n >= capacity || !enabled()) return -1;
    if (!Serial1.available()) continue;
    out[n++] = Serial1.read();
    if (n-offset >= 7 && n-offset == 7 + out[offset+5] + 256*int(out[offset+6])) {
      offset = n;
      --count;
    }
  }
  return n;
}

void setup() {
  setupSensors();
  Wire.setClock(400000);
  if (!calibration[0].sign) return;
  Serial1.begin(2000000);
  // External, independently disconnected motor supply. Never enable the rail here.
  while (!enabled()) delay(1);
  ready = body.begin(calibration, exchangeBus);
  lastTick = micros();
}

void loop() {
  if (!ready || !body.watch(micros(), enabled())) return;
  uint32_t now = micros();
  if (now - lastTick >= 10000) {
    lastTick = now;
    Sample sample = sampleSensors(now);
    if (!body.poll(reinterpret_cast<const uint8_t*>(&sample), tx)) return;
    sent = 0;
  }
  int room = Serial.availableForWrite();
  if (sent < int(sizeof(tx)) && room > 0) {
    int length = min(room, int(sizeof(tx))-sent);
    sent += Serial.write(tx+sent, length);
  }
  while (Serial.available()) {
    rx[received++] = Serial.read();
    if (received == int(sizeof(rx))) {
      received = 0;
      if (!body.command(rx, sizeof(rx), micros(), enabled())) return;
    }
  }
}
