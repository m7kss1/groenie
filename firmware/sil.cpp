// Host adapter to the same allocation-free control loop used by OpenRB.
#include "body/control.h"
#include <new>
using namespace groenie;

extern "C" {
int body_size() { return sizeof(Body); }
int body_begin(void* memory, const Range* table, Exchange exchange) {
    auto b = new (memory) Body();
    b->begin(table, exchange);
    return b->fault;
}
int body_poll(Body* b, const uint8_t* sample, uint8_t* state) {
    b->poll(sample, state);
    return b->fault;
}
int body_command(Body* b, const uint8_t* data, int n, uint32_t now, int held) {
    b->command(data, n, now, held);
    return b->fault;
}
int body_watch(Body* b, uint32_t now, int held) {
    b->watch(now, held);
    return b->fault;
}
int dxl_crc(const uint8_t* data, int n) { return dxlCRC(data, n); }
}
