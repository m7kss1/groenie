#pragma once
#include <stdint.h>

namespace groenie {
constexpr int axes = 15, stateSize = 91, commandSize = 37;
struct Range { uint16_t zero; int16_t sign; uint16_t low, high; };
static_assert(sizeof(Range) == 8, "calibration layout");
// One request, followed by either zero or fifteen concatenated status packets.
using Exchange = int (*)(const uint8_t*, int, uint8_t*, int, int);
enum Fault {
    OK, Calibration, Transport, Status, Setup, Interlock, Timeout, Voltage,
    Encoder, Echo, Command, Travel, Stopped, Temperature, Current, Torque
};

class Body {
public:
    bool begin(const Range* table, Exchange exchange);
    bool poll(const uint8_t* sample, uint8_t* state);
    bool command(const uint8_t* data, int length, uint32_t now, bool held);
    bool watch(uint32_t now, bool held);
    Fault fault = OK;

private:
    Range limits[axes];
    Exchange bus = nullptr;
    uint16_t tag, sequence, position[axes], goal[axes];
    uint32_t stamp;
    bool started = false, pending = false, armed = false;
    uint8_t feedback[axes][35];
    bool stop(Fault reason);
    bool read(int address, int width);
    bool write(int address, int width, const uint16_t* values, int common = 0);
};
uint16_t dxlCRC(const uint8_t* data, int size);
}
