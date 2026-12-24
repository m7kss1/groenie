#include "control.h"
#include <string.h>

namespace groenie {
namespace {
uint16_t get(const uint8_t* p) { return p[0] | (p[1] << 8); }
void put(uint8_t* p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
int32_t get32(const uint8_t* p) { return get(p) | (uint32_t(get(p+2)) << 16); }

uint16_t crc(const uint8_t* p, int n, uint16_t value = 0xffff, uint16_t poly = 0x1021) {
    while (n-- > 0) {
        value ^= uint16_t(*p++) << 8;
        for (int bit = 0; bit < 8; ++bit)
            value = (value << 1) ^ ((value & 0x8000) ? poly : 0);
    }
    return value;
}

const uint8_t header[] = {0xff, 0xff, 0xfd, 0};
struct Packet {
    uint8_t data[128] = {0xff, 0xff, 0xfd, 0, 0xfe};
    int size = 7;
    // The largest group write has 80 unstuffed body bytes.
    void add(uint8_t v) {
        data[size++] = v;
        if (size >= 10 && !memcmp(data + size - 3, header, 3)) data[size++] = 0xfd;
    }
    Packet(uint8_t op, int address, int width) {
        add(op); add(address); add(0); add(width); add(0);
    }
    void finish() {
        put(data+5, size - 5);
        put(data+size, dxlCRC(data, size));
        size += 2;
    }
};
}

uint16_t dxlCRC(const uint8_t* data, int size) { return crc(data, size, 0, 0x8005); }

bool Body::read(int address, int width) {
    Packet q(0x82, address, width);
    for (int id = 1; id <= axes; ++id) q.add(id);
    q.finish();
    uint8_t buffer[1024];
    int left = bus(q.data, q.size, buffer, sizeof(buffer), axes);
    if (left <= 0 || left > int(sizeof(buffer))) return stop(Transport);
    const uint8_t* p = buffer;
    for (int i = 0; i < axes; ++i) {
        if (left < 11 || memcmp(p, header, 4) || p[4] != i+1) return stop(Status);
        const int n = 7 + get(p+5);
        if (n > left || n < width+11 || p[7] != 0x55 || p[8] != 0 ||
            dxlCRC(p, n-2) != get(p+n-2)) return stop(Status);
        int k = 0;
        for (int j = 9; j < n-2; ++j) {
            if (k >= width) return stop(Status);
            feedback[i][k++] = p[j];
            if (!memcmp(p+j-2, header, 3) && (++j >= n-2 || p[j] != 0xfd))
                return stop(Status);
        }
        if (k != width) return stop(Status);
        p += n;
        left -= n;
    }
    return !left || stop(Status);
}

bool Body::write(int address, int width, const uint16_t* values, int common) {
    Packet q(0x83, address, width);
    for (int i = 0; i < axes; ++i) {
        q.add(i+1);
        uint32_t v = values ? values[i] : common;
        for (int j = 0; j < width; ++j) { q.add(v); v >>= 8; }
    }
    q.finish();
    return bus(q.data, q.size, nullptr, 0, 0) == 0;
}

bool Body::stop(Fault reason) {
    if (fault == OK) {
        fault = reason;
        if (bus) write(64, 1, nullptr, 0);
        armed = false;
    }
    return false;
}

bool Body::begin(const Range* table, Exchange exchange) {
    if (bus || fault != OK || !exchange) return stop(Setup);
    for (int i = 0; i < axes; ++i) {
        const Range& r = table[i];
        if ((r.sign != -1 && r.sign != 1) || r.low >= r.high || r.high > 4095 ||
            r.zero < r.low || r.zero > r.high) return stop(Calibration);
    }
    memcpy(limits, table, sizeof(limits));
    tag = crc(reinterpret_cast<const uint8_t*>(limits), sizeof(limits));
    bus = exchange;
    if (!read(0, 12)) return false;
    for (int i = 0; i < axes; ++i) {
        auto p = feedback[i];
        if (get(p) != 1200 || p[7] != i+1 || p[8] != 4 || p[10] || p[11] != 3)
            return stop(Setup);
    }
    if (!read(64, 35)) return false;
    uint16_t gains[axes];
    for (int i = 0; i < axes; ++i) {
        if (feedback[i][0] || feedback[i][6] || feedback[i][34] == 255) return stop(Setup);
        gains[i] = i < 10 ? 4800 : 1600;
    }
    // Volatile RAM only. Verify gains and 60 ms device watchdog before arming.
    if (!write(84, 2, gains) || !write(98, 1, nullptr, 3)) return stop(Transport);
    if (!read(64, 35)) return false;
    for (int i = 0; i < axes; ++i) {
        auto p = feedback[i];
        if (p[0] || p[6] || get(p+20) != gains[i] || p[34] != 3) return stop(Setup);
    }
    return true;
}

bool Body::poll(const uint8_t* sample, uint8_t* state) {
    if (!bus || fault != OK) return false;
    if (memcmp(sample, "G1", 2) || crc(sample, 25) != get(sample+25) || sample[8] != 7)
        return stop(Interlock);
    const uint32_t now = get32(sample+4);
    if (pending || (started && (uint16_t(sequence+1) != get(sample+2) ||
        now-stamp < 7500 || now-stamp > 12500))) return stop(Timeout);
    stamp = now;
    sequence = get(sample+2);
    pending = started = true;
    if (armed) {
        if (!read(64, 1)) return false;
        for (int i = 0; i < axes; ++i) if (feedback[i][0] != 1) return stop(Torque);
    }
    if (!read(116, 31)) return false;
    memcpy(state, sample, 27);
    for (int i = 0; i < axes; ++i) {
        auto p = feedback[i];
        int current = int16_t(get(p+10));
        if (get(p+28) < 46 || get(p+28) > 54) return stop(Voltage);
        if (p[30] >= 50) return stop(Temperature);
        if (current < -1750 || current > 1750) return stop(Current);
        int32_t pos = get32(p+16), vel = get32(p+12);
        if (pos < limits[i].low || pos > limits[i].high || vel < -32768 || vel > 32767)
            return stop(Encoder);
        if (armed && get32(p) != goal[i]) return stop(Echo);
        position[i] = pos;
        put(state+27+4*i, pos);
        put(state+29+4*i, vel);
    }
    put(state+87, tag);
    put(state+89, crc(state, 89));
    return true;
}

bool Body::watch(uint32_t now, bool held) {
    if (!bus || fault != OK) return false;
    if (!held) return stop(Interlock);
    if (started && now-stamp > (pending ? 9000u : 12500u)) return stop(Timeout);
    return true;
}

bool Body::command(const uint8_t* data, int n, uint32_t now, bool held) {
    if (!watch(now, held)) return false;
    if (n != commandSize || memcmp(data, "G2", 2) || get(data+35) != crc(data, 35))
        return stop(Command);
    if (data[4] == 0) return stop(Stopped);
    if (!pending || get(data+2) != sequence || data[4] != (armed ? 2 : 1)) return stop(Command);
    for (int i = 0; i < axes; ++i) {
        int target = get(data+5+2*i);
        const int delta = target - int(armed ? goal[i] : position[i]);
        if (target < limits[i].low || target > limits[i].high ||
            (armed ? (delta < -96 || delta > 96) : delta != 0)) return stop(Travel);
        goal[i] = target;
    }
    pending = false;
    if (!write(116, 4, goal)) return stop(Transport);
    if (!armed) {
        if (!read(116, 4)) return false;
        for (int i = 0; i < axes; ++i) if (get32(feedback[i]) != goal[i]) return stop(Echo);
        if (!write(64, 1, nullptr, 1)) return stop(Transport);
        if (!read(64, 1)) return false;
        for (int i = 0; i < axes; ++i) if (feedback[i][0] != 1) return stop(Setup);
        armed = true;
    }
    return true;
}
}
