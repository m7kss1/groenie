// OpenRB-150, Pololu 2798 (LSM6DSO) at 0x6B. Sensor-only USB fixture.
// No Dynamixel library, torque commands or automatic arming.
#ifndef SENSOR_TEST
#include <Arduino.h>
#include <Wire.h>
#endif

constexpr uint8_t imu = 0x6B;
struct __attribute__((packed)) Sample {
  uint8_t magic[2];
  uint16_t sequence;
  uint32_t usec;
  uint8_t flags;
  int16_t raw[6];  // gyro XYZ, acceleration XYZ, little endian
  uint16_t left, right, crc;
};
static_assert(sizeof(Sample) == 27, "USB sample size");
uint16_t sequence = 0;
uint32_t lastTick = 0;
bool configured = false;

bool setReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imu);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readReg(uint8_t reg, uint8_t *dst, uint8_t count) {
  Wire.beginTransmission(imu);
  Wire.write(reg);
  if (Wire.endTransmission(false) || Wire.requestFrom(imu, count) != count) return false;
  for (uint8_t i=0; i<count; ++i) dst[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(2, INPUT_PULLUP);  // momentary enable, active low
  pinMode(3, INPUT_PULLUP);  // dry auxiliary contact, open on disconnect
  analogReadResolution(12);
  Wire.begin();
  delay(40);
  uint8_t id = 0;
  configured = readReg(0x0F, &id, 1) && id == 0x6C && setReg(0x12, 0x44)
            && setReg(0x10, 0x44) && setReg(0x11, 0x48);
}

void loop() {
  uint32_t now = micros();
  if (uint32_t(now - lastTick) < 10000) return;
  lastTick = now;
  Sample f = {{'G','1'}, sequence++, now};
  uint8_t status = 0;
  if (digitalRead(2) == LOW) f.flags |= 1;
  if (digitalRead(3) == LOW) f.flags |= 2;
  if (configured && readReg(0x1E, &status, 1) && (status & 3) == 3 &&
      readReg(0x22, reinterpret_cast<uint8_t*>(f.raw), sizeof(f.raw))) f.flags |= 4;
  f.left = analogRead(A0);
  f.right = analogRead(A1);
  const uint8_t *bytes = reinterpret_cast<const uint8_t*>(&f);
  f.crc = 0xffff;
  for (unsigned i=0; i<sizeof(f)-2; ++i) {
    f.crc ^= uint16_t(bytes[i]) << 8;
    for (int j=0; j<8; ++j)
      f.crc = (f.crc & 0x8000) ? (f.crc << 1) ^ 0x1021 : f.crc << 1;
  }
  if (Serial && Serial.availableForWrite() >= int(sizeof(f))) Serial.write(bytes, sizeof(f));
}
