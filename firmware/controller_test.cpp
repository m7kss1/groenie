#include "controller.h"
#include <cmath>
#include <limits>

int main() {
    GroenieState state, home;
    groenie_reset(&home);
    groenie_reset(&state);
    GroenieInput command{};
    command.expression = CURIOUS;
    command.yaw = 1.f;
    command.pitch = .2f;
    groenie_tick(&state, &command, .01f);
    if (!(state.target[12] > 0 && state.target[12] < .01f)) return 1;
    for (int n = 0; n < 120; ++n) {
        float last = state.velocity[12];
        command.elapsed += .01f;
        groenie_tick(&state, &command, .01f);
        if (std::abs(last-state.velocity[12]) > .487f || std::abs(state.velocity[12]) > 2.7f) return 2;
    }
    if (std::abs(state.target[12] - .70f) > 1e-4f || state.ring_rgb[2] < .8f) return 3;
    command.packet_age = .36f;
    for (int n = 0; n < 180; ++n) groenie_tick(&state, &command, .01f);
    for (int i = 0; i < GROENIE_AXES; ++i)
        if (std::abs(state.target[i] - home.target[i]) > 1e-5f) return 4;
    command.packet_age = 0;
    command.pitch = std::numeric_limits<float>::quiet_NaN();
    groenie_tick(&state, &command, .01f);
    if (state.target[11] != home.target[11] || state.target[12] != 0) return 5;
    return 0;
}
