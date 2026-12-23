#pragma once
#include <stdint.h>

// SI units. No bus, heap, clock or OS dependency.
#ifdef __cplusplus
extern "C" {
#endif

enum { GROENIE_AXES = 15 };
enum Expression { IDLE, CURIOUS, WORKING, SUCCESS, ALERT, REST, GREET, SLEEPING, SAD };

typedef struct {
    float yaw;          // positive towards robot's left
    float pitch;        // positive up, relative to HOME
    float elapsed;      // seconds since expression changed
    float packet_age;
    float gyro_x;
    int expression;
    int autonomous;     // allow spontaneous glances
    float speech;       // voice envelope, 0..1
    float gyro_y;
    float load_delta;   // left minus right foot, N
} GroenieInput;

typedef struct {
    float target[GROENIE_AXES];
    float ring_rgb[3];
    float velocity[GROENIE_AXES];
    float posture[3], posture_rate[3];
    float phase;
    float gaze_deadline;
    float gaze_yaw, gaze_pitch, gaze_roll, gaze_reach;
    float blink_at;
    float startle_age, startle_side;
    uint32_t random_state;
    float blink, mouth;  // 0..1 eye dimmer and filtered jaw opening
} GroenieState;

int groenie_state_size(void);
const char *groenie_axis(int index);
void groenie_reset(GroenieState *state);
void groenie_tick(GroenieState *state, const GroenieInput *input, float dt);

#ifdef __cplusplus
}
#endif
