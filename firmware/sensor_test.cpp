// Compile the actual sensor sketch against simulated I2C, ADC and USB devices.
#include <cassert>
#include <cstdint>
#include <cstring>

constexpr int LOW = 0, INPUT_PULLUP = 2, A0 = 15, A1 = 16;
bool pressed = true, closed = true;
uint32_t now = 0;
uint32_t micros() { return now; }
void delay(int) {}
void pinMode(int, int) {}
int digitalRead(int pin) { return !(pin == 2 ? pressed : closed); }
int analogRead(int pin) { return pin == A0 ? 100 : 300; }
void analogReadResolution(int bits) { assert(bits == 12); }

struct {
    uint8_t bytes[27]{};
    int count = 0;
    void begin(int) {}
    operator bool() const { return true; }
    int availableForWrite() { return 64; }
    void write(const uint8_t* src, unsigned n) {
        assert(n == sizeof(bytes));
        std::memcpy(bytes, src, n);
        ++count;
    }
} Serial;

struct {
    uint8_t bytes[256]{}, reg = 0;
    bool address = true, fault = false;
    void begin() {}
    void beginTransmission(uint8_t addr) { assert(addr == 0x6B); address = true; }
    void write(uint8_t value) {
        if (address) reg = value;
        else bytes[reg] = value;
        address = false;
    }
    int endTransmission(bool = true) { return fault ? 1 : 0; }
    int requestFrom(uint8_t, uint8_t count) { return count; }
    uint8_t read() { return bytes[reg++]; }
} Wire;

#define SENSOR_TEST
#include "sensors/sensors.ino"

int main() {
    Wire.bytes[0x0F] = 0x6C;
    Wire.bytes[0x1E] = 3;
    Wire.bytes[0x2C] = 1;
    Wire.bytes[0x2D] = 8;
    setup();
    assert(Wire.bytes[0x10] == 0x44 && Wire.bytes[0x11] == 0x48);
    now = 9999; loop(); assert(!Serial.count);
    now = 10000; loop();
    const uint8_t fixture[] = {71,49,0,0,16,39,0,0,7,0,0,0,0,0,0,0,0,0,0,1,8,100,0,44,1,210,243};
    assert(Serial.count == 1 && std::memcmp(Serial.bytes, fixture, sizeof(fixture)) == 0);
    pressed = false; now += 10000; loop(); assert(Serial.bytes[8] == 6);
    closed = false; now += 10000; loop(); assert(Serial.bytes[8] == 4);
    Wire.fault = true; now += 10000; loop(); assert(Serial.bytes[8] == 0);
}
