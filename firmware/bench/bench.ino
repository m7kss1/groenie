// OpenRB-150 commissioning fixture. One supported, unloaded XL330-M288-T only.
// USB line commands T01..T15, P01..P15, A01..A15, +, -, 0, . and X. No EEPROM writes.
#ifndef BENCH_TEST
#include <Arduino.h>
#include <Dynamixel2Arduino.h>
Dynamixel2Arduino bus(Serial1, -1);
#endif

constexpr uint8_t enablePin = 2;  // hold a normally open switch to ground
constexpr uint16_t hostTimeout = 240;
constexpr int excursion = 10;     // 0.88 degrees relative to the captured angle
uint8_t active = 0;
int32_t origin = 0;
uint32_t lastHost = 0, lastSample = 0;
char command[4];
uint8_t length = 0;
bool discard = false;

template<class T> bool fetch(uint8_t id, uint16_t addr, T &value) {
    return bus.read(id, addr, sizeof(T), reinterpret_cast<uint8_t*>(&value), sizeof(T), 8)
           == sizeof(T) && bus.getLastStatusPacketError() == 0;
}

template<class T> bool store(uint8_t id, uint16_t addr, T value) {
    return bus.write(id, addr, reinterpret_cast<const uint8_t*>(&value), sizeof(T), 8)
           && bus.getLastStatusPacketError() == 0;
}

bool held() { return digitalRead(enablePin) == LOW; }

void stopAxis() {
    const uint8_t id = active;
    active = 0;
    if (!id) return;
    uint8_t torque = 1;
    // Do not keep refreshing the device watchdog if the link failed.
    bool off = store(id, 64, uint8_t(0)) && fetch(id, 64, torque) && torque == 0;
    Serial.println(off ? "OFF" : "FAULT cut motor power");
}

bool health(uint8_t id, int32_t &position) {
    uint8_t fault, temperature;
    uint16_t volts;
    return fetch(id, 70, fault) && !fault
        && fetch(id, 144, volts) && volts >= 46 && volts <= 54
        && fetch(id, 146, temperature) && temperature < 50
        && fetch(id, 132, position) && position >= 64 && position <= 4031;
}

void inspect(uint8_t id, bool arm) {
    uint16_t model;
    uint8_t mode, torque, watchdog, drive;
    int32_t position;
    if (!fetch(id, 0, model) || model != 1200 || !fetch(id, 11, mode) || mode != 3 ||
        !fetch(id, 10, drive) || drive != 0 || !fetch(id, 64, torque) || torque ||
        !fetch(id, 98, watchdog) || watchdog == 255 || !health(id, position)) {
        Serial.println("REFUSED check ID, model, mode, torque and health");
        return;
    }
    Serial.print("POSITION "); Serial.println(position);
    if (!arm) return;
    // Register 98 is one byte on the XL330. Set the goal before enabling torque.
    if (!held() || !store(id, 98, uint8_t(10)) || !fetch(id, 98, watchdog) ||
        watchdog != 10 || !store(id, 116, position) || !held()) {
        Serial.println("REFUSED check switch and watchdog");
        return;
    }
    origin = position;
    active = id;
    if (!store(id, 64, uint8_t(1)) || !fetch(id, 64, torque) || torque != 1 || !held()) {
        stopAxis();
        return;
    }
    lastHost = lastSample = millis();
    Serial.println("HOLD");
}

void readFixture(uint8_t id) {
    // Unpowered horn reference. Never arm a motor from the sampling command.
    uint16_t model, volts;
    int16_t current;
    int32_t position, goal;
    uint8_t torque, drive, mode, temperature;
    if (!fetch(id, 0, model) || model != 1200 || !fetch(id, 64, torque) || torque ||
        !fetch(id, 10, drive) || drive || !fetch(id, 11, mode) || mode != 3 ||
        !health(id, position) || !fetch(id, 116, goal) || !fetch(id, 126, current) ||
        !fetch(id, 144, volts) || !fetch(id, 146, temperature)) {
        Serial.println("REFUSED check ID, torque and health");
        return;
    }
    Serial.print("SAMPLE "); Serial.print(position); Serial.print(" ");
    Serial.print(goal); Serial.print(" "); Serial.print(volts); Serial.print(" ");
    Serial.print(current); Serial.print(" "); Serial.println(temperature);
}

void handle() {
    if (length == 1 && command[0] == 'X') { stopAxis(); return; }
    if (!active && length == 3 && (command[0] == 'P' || command[0] == 'A' || command[0] == 'T')
        && command[1] >= '0' && command[1] <= '1' && command[2] >= '0' && command[2] <= '9') {
        int id = 10*(command[1]-'0') + command[2]-'0';
        if (id >= 1 && id <= 15 && command[0] == 'T') { readFixture(id); return; }
        if (id >= 1 && id <= 15) { inspect(id, command[0] == 'A'); return; }
    }
    if (!active || length != 1 || !held() || uint32_t(millis()-lastHost) >= hostTimeout) {
        stopAxis();
        Serial.println("REFUSED");
        return;
    }
    int32_t offset = 0;
    switch (command[0]) {
        case '.': lastHost = millis(); return;
        case '+': offset = excursion; break;
        case '-': offset = -excursion; break;
        case '0': break;
        default: stopAxis(); return;
    }
    if (!store(active, 116, int32_t(origin + offset))) { stopAxis(); return; }
    lastHost = millis();
}

void setup() {
    pinMode(enablePin, INPUT_PULLUP);
    Serial.begin(115200);
    bus.begin(57600);
    bus.setPortProtocolVersion(2.0);
}

void loop() {
    if (active && (!held() || !Serial || uint32_t(millis()-lastHost) >= hostTimeout)) stopAxis();
    if (active && uint32_t(millis()-lastSample) >= 40) {
        int32_t actual;
        uint8_t watchdog;
        if (!health(active,actual) || abs(actual-origin) > 24 ||
            !fetch(active,98,watchdog) || watchdog != 10 || !held()) stopAxis();
        lastSample = millis();
    }
    if (!Serial.available()) return;
    char c = Serial.read();
    if (c == '\n') {
        if (!discard && length) handle();
        length = 0;
        discard = false;
    } else if (c != '\r') {
        if (length < 3) command[length++] = c;
        else { discard = true; stopAxis(); }
    }
}
