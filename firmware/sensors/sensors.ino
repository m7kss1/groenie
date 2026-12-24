// OpenRB-150, Pololu 2798 (LSM6DSO) at 0x6B. Sensor-only USB fixture.
// No Dynamixel library, torque commands or automatic arming.
#include "inputs.h"

uint32_t lastTick = 0;

void setup() { setupSensors(); }

void loop() {
  uint32_t now = micros();
  if (uint32_t(now - lastTick) < 10000) return;
  lastTick = now;
  Sample f = sampleSensors(now);
  auto bytes = reinterpret_cast<const uint8_t*>(&f);
  if (Serial.dtr() && Serial.availableForWrite() >= int(sizeof(f))) Serial.write(bytes, sizeof(f));
}
