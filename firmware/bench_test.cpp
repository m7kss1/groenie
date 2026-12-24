// Compile the actual OpenRB sketch against an in-memory USB port and register map.
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>

constexpr int LOW = 0, INPUT_PULLUP = 2;
bool button = false;
uint32_t now = 0;
uint32_t millis() { return now; }
void pinMode(int, int) {}
int digitalRead(int) { return button ? LOW : 1; }

struct Port {
    bool connected = true;
    std::string input;
    void begin(int) {}
    operator bool() const { return connected; }
    bool available() const { return !input.empty(); }
    char read() { char c = input[0]; input.erase(0, 1); return c; }
    template<class T> void print(T) {}
    template<class T> void println(T) {}
} Serial;

struct Registers {
    uint8_t bytes[160] = {};
    int writes = 0, fail = -1;
    void begin(int) {}
    void setPortProtocolVersion(float) {}
    int getLastStatusPacketError() { return 0; }
    int read(int id,int addr,int size,uint8_t *buf,int,int) {
        if (id != 15 || fail == addr) return 0;
        std::memcpy(buf,bytes+addr,size);
        return size;
    }
    bool write(int id,int addr,const uint8_t *buf,int size,int) {
        assert(id == 15);
        assert((addr==98 && size==1) || (addr==64 && size==1) || (addr==116 && size==4));
        if (fail == addr) return false;
        ++writes;
        std::memcpy(bytes+addr,buf,size);
        return true;
    }
    int goal() { return bytes[116]+bytes[117]*256; }
} bus;

#define BENCH_TEST
#include "bench/bench.ino"

void send(const std::string &line) {
    Serial.input = line + "\n";
    while (Serial.available()) loop();
}

int main() {
    setup();
    bus.bytes[0] = 176; bus.bytes[1] = 4;
    bus.bytes[11] = 3;
    bus.bytes[133] = 8; // 2048 counts
    bus.bytes[144] = 50;
    bus.bytes[146] = 25;
    for (auto line : {"T15", "T01", "P15", "A15", "A00", "A16", "A15+", "P01", "+"}) send(line);
    assert(!active && bus.writes == 0);
    button = true;
    send("T15"); assert(!active && bus.writes == 0);
    for (int addr : {0, 10, 11, 64, 70, 98, 132, 144, 146}) {
        bus.fail = addr; send("A15");
        assert(!active && !bus.bytes[64]);
    }
    bus.fail = -1;
    for (int addr : {0, 10, 11, 64, 70, 98, 144, 146}) {
        const auto old = bus.bytes[addr];
        bus.bytes[addr] = 255; send("A15");
        assert(!active);
        bus.bytes[addr] = old;
    }
    send("A15");
    assert(active == 15 && bus.goal() == 2048 && bus.bytes[98] == 10 && bus.bytes[64]);
    send("+"); send("+"); assert(bus.goal() == 2058);
    send("-"); assert(bus.goal() == 2038);
    send("0"); assert(bus.goal() == 2048);
    button = false; loop(); assert(!active && !bus.bytes[64]);
    button = true;
    send("A15"); now += 100; send("."); now += 150; loop(); assert(active);
    now += 100; loop(); assert(!active && !bus.bytes[64]);
    send("A15"); send("X"); assert(!active && !bus.bytes[64]);
    send("A15"); send("garbage"); assert(!active && !bus.bytes[64]);
    send("A15"); bus.fail=132; now+=41; loop(); assert(!active && !bus.bytes[64]);
    bus.fail=-1;
    send("A15"); Serial.connected=false; loop(); assert(!active && !bus.bytes[64]);
}
