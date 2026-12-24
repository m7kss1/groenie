#include "controller.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr const char *names[] = {
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth"
};
constexpr float home[] = {
    0, -.0873f, -.4579f, -.0049f, .453f, 0, .0873f, .4579f, .0049f, -.453f,
    .3491f, .3491f, 0, 0, 0
};
constexpr int neck = 10, tilt = 11, pan = 12, roll = 13, mouth = 14;
static_assert(sizeof(names) / sizeof(*names) == GROENIE_AXES);
using std::clamp;
using std::sin;

struct Pose {
    float yaw = 0, pitch = 0, cant = 0, reach = 0;
    float drop_mm = 0, lean = 0, bank = 0;
    float rgb[3] = {.78f, .97f, .10f};
    float brightness = 1, blink = 0, jaw = 0;
};

bool fresh(const GroenieInput &in) {
    return in.packet_age >= 0 && in.packet_age <= .35f &&
           in.expression >= IDLE && in.expression <= SAD &&
           in.elapsed >= 0 && std::isfinite(in.elapsed) &&
           std::isfinite(in.yaw) && std::isfinite(in.pitch) &&
           std::isfinite(in.gyro_x) && std::isfinite(in.gyro_y) && std::isfinite(in.speech) && std::isfinite(in.load_delta);
}

float ease(float x) {
    x = clamp(x, 0.f, 1.f);
    return x*x*(3 - 2*x);
}

// An asymmetric gesture with separate attack, pause and release.
float beat(float t, float start, float rise, float hold, float fall) {
    t -= start;
    return ease(t/rise) - ease((t-rise-hold)/fall);
}

float random01(GroenieState &s) {
    s.random_state = 1664525u * s.random_state + 1013904223u;
    return (s.random_state >> 8) * (1.f / 16777216.f);
}

void glance(GroenieState &s, Pose &pose) {
    const float t = s.phase;
    if (t >= s.gaze_deadline) {
        const float side = s.gaze_yaw > 0 ? -1.f : 1.f;
        const bool center = std::abs(s.gaze_yaw) > .14f && random01(s) < .57f;
        s.gaze_yaw = center ? .04f * (random01(s)-.5f) : side*(.18f + .30f*random01(s));
        s.gaze_pitch = random01(s)*.27f - .14f;
        s.gaze_roll = random01(s) < .48f ? -side*(.06f + .12f*random01(s)) : 0;
        s.gaze_reach = random01(s)*.19f - .065f;
        s.gaze_deadline = t + 1.15f + 2.2f*random01(s);
    }
    const float adjust = beat(t, s.gaze_deadline-.85f, .17f, .27f, .32f);
    pose.yaw += s.gaze_yaw*(1 - .16f*adjust);
    pose.pitch += s.gaze_pitch + .032f*adjust;
    pose.cant += s.gaze_roll;
    pose.reach += s.gaze_reach;
}

Pose perform(GroenieState &s, const GroenieInput &in) {
    const float t = in.elapsed;
    const float clock = s.phase;
    Pose p;
    p.yaw = clamp(in.yaw, -.70f, .70f);
    p.pitch = clamp(in.pitch, -.21f, .21f);
    if (in.autonomous && (in.expression == IDLE || (in.expression == SUCCESS && t > 1.5f)) &&
        in.speech <= .01f &&
        std::abs(in.yaw) < .001f && std::abs(in.pitch) < .001f) {
        glance(s, p);
    } else {
        s.gaze_deadline = clock + 1.2f;
        s.gaze_yaw = s.gaze_pitch = s.gaze_roll = s.gaze_reach = 0;
    }

    // One shared breath across the legs, neck and light. The head leads the torso.
    const float breath = sin(1.98f*clock + .32f*sin(.77f*clock));
    if (in.autonomous && in.expression != REST && in.expression != SLEEPING) {
        p.drop_mm += 1.6f*breath;
        p.pitch += .022f*sin(1.98f*clock-.52f) + .014f*sin(3.1f*clock);
        p.reach += .034f*breath;
        p.bank += .012f*sin(1.4f*clock);
        p.yaw += .028f*sin(1.28f*clock+.35f) + .008f*sin(5.1f*clock);
        p.cant += .025f*sin(1.55f*clock);
        p.brightness = .88f + .12f*breath;
    }
    switch (in.expression) {
        case CURIOUS: {
            // Draw back, then lean in for a closer look. Periodically change ear.
            float peek = beat(t, .16f, .38f, .52f, .74f);
            float other = in.autonomous ? beat(std::fmod(t, 6.7f), 2.8f, .45f, 1.5f, .56f) : 0;
            p.cant += -.18f - .068f*peek + .37f*other;
            p.pitch += .075f - .12f*peek + .085f*other;
            p.reach += .065f + .15f*peek - .12f*beat(t, 0, .08f, .03f, .16f);
            p.lean += .02f + .048f*peek;
            p.drop_mm += 3.2f*peek - 2.4f*other;
            p.bank += .016f*(2*other-1);
            p.rgb[0] = .12f; p.rgb[2] = .86f;
            break;
        }
        case WORKING: {
            // Scan a line, pause on a result, return to the start of the next line.
            float line = std::fmod(t, 3.8f);
            float scan = beat(line, .27f, 1.42f, .34f, .24f);
            float check = beat(line, 2.44f, .21f, .26f, .50f);
            p.pitch += -.12f - .067f*scan + .19f*check;
            p.yaw += .14f - .28f*scan - .08f*check;
            p.reach += .14f - .16f*check;
            p.cant += .05f - .12f*check;
            p.lean += .047f;
            p.drop_mm += 2.3f - 3.4f*check;
            p.rgb[0] = .22f; p.rgb[1] = .65f + .15f*sin(4.f*t); p.rgb[2] = 1;
            break;
        }
        case SUCCESS: {
            float lift = beat(t, .13f, .2f, .07f, .38f);
            float nod = beat(t, .28f, .14f, .03f, .21f) + .76f*beat(t, .70f, .14f, .02f, .26f);
            p.pitch += .13f*lift - .32f*nod;
            p.reach += .14f*nod - .10f*lift;
            p.drop_mm += 4.7f*beat(t, 0, .10f, .03f, .18f) - 5.2f*lift + 4.6f*nod;
            p.lean += .058f*nod;
            p.cant += .075f*beat(t, .87f, .23f, .15f, .43f);
            p.rgb[0] = .18f; p.rgb[2] = .30f;
            break;
        }
        case ALERT: {
            float recoil = beat(t, 0, .08f, .16f, .45f);
            p.reach -= .055f + .11f*recoil;
            p.pitch += .04f + .11f*recoil;
            p.lean -= .023f*recoil;
            p.cant += .095f*ease((t-.25f)/.32f);
            p.drop_mm += 4.7f*recoil - 2.0f;
            p.rgb[0] = 1; p.rgb[1] = .31f; p.rgb[2] = .06f;
            break;
        }
        case REST: {
            // Hold a quiet posture between gaze commands.
            if (in.autonomous) {
                p.reach += .012f*breath;
                p.drop_mm += .54f*breath;
                p.cant += .011f*sin(.77f*clock);
                p.brightness = .83f + .06f*breath;
            }
            break;
        }
        case GREET: {
            float rise = beat(t, 0, .35f, .22f, .64f);
            float nod = beat(t, .39f, .19f, .07f, .38f);
            p.reach += .11f*nod - .065f*rise;
            p.pitch += .12f*rise - .24f*nod;
            p.drop_mm += 3.2f*nod - 3.5f*rise;
            p.cant += .17f*beat(t, .63f, .34f, .35f, .57f);
            p.jaw = .80f*beat(t, .26f, .25f, .68f, .44f);
            break;
        }
        case SLEEPING: {
            float settle = ease(t/1.35f);
            float slow = sin(1.29f*clock);
            p.pitch -= (.30f + .012f*slow)*settle;
            p.cant += .10f*settle;
            p.reach -= .095f*settle;
            p.drop_mm += (4.4f + .66f*slow)*settle;
            p.brightness = 1 - settle*(.95f + .024f*slow);
            break;
        }
        case SAD: {
            float sigh = beat(t, .14f, .67f, .72f, .90f);
            p.pitch -= .26f*sigh;
            p.drop_mm += 4.1f*sigh;
            p.cant -= .13f*sigh;
            p.reach -= .08f*sigh;
            p.rgb[0] = 1; p.rgb[1] = .37f; p.rgb[2] = .10f;
            p.brightness *= 1 - .46f*sigh;
            break;
        }
    }
    // A lateral push transfers most of the v01 weight onto one foot.
    constexpr float startle_load = (2.f / 3.f) * 0.807f * 9.81f;
    if (std::abs(in.load_delta) > startle_load && s.startle_age > 1.1f) {
        s.startle_age = 0;
        s.startle_side = in.load_delta > 0 ? 1.f : -1.f;
    }
    if (s.startle_age < 1.1f) {
        float flinch = beat(s.startle_age, 0, .08f, .08f, .32f);
        float look = beat(s.startle_age, .08f, .20f, .30f, .48f);
        p.drop_mm += 4.8f * flinch;
        p.reach -= .12f * flinch;
        p.yaw = p.yaw*(1-look) - s.startle_side*.46f*look;
        p.cant = p.cant*(1-look) + s.startle_side*.19f*look;
        p.pitch -= .14f*look;
        p.bank -= .022f*s.startle_side*flinch;
        p.brightness *= 1-.66f*flinch;
    }
    float voice = clamp(in.speech, 0.f, 1.f);
    p.reach += .075f*voice;
    p.pitch -= .090f*voice;
    p.drop_mm += 1.6f*voice;
    p.bank += .024f*p.yaw;
    p.lean += .105f*p.reach;
    // Keep the head above the support polygon during a rapid change of gaze.
    p.reach *= .50f;
    p.lean *= .44f;
    p.drop_mm *= .84f;
    if (clock >= s.blink_at + .18f) s.blink_at = clock + 2.6f + 3.1f*random01(s);
    float blink = in.autonomous ? beat(clock, s.blink_at, .055f, .02f, .105f) : 0;
    p.blink = blink;
    p.jaw = std::max(p.jaw, voice);
    p.brightness *= (1 - .48f*blink) * (1 - .28f*voice);
    return p;
}

// Sagittal inverse kinematics in mm. The axes of both 42 mm links are parallel.
// Solve each leg at fixed ankle displacement, incl. the hip offset during roll.
void legs(float *goal, float drop, float lean, float bank) {
    constexpr float y = 22.366f - 18.3819f;
    const float z = std::sqrt(42*42 - 22.366f*22.366f) +
                    std::sqrt(42*42 - 18.3819f*18.3819f);
    const float rest = std::acos(std::hypot(z, y)/84);
    for (int i : {0, 5}) {
        const float side = i == 0 ? 1.f : -1.f;
        float height = z - clamp(drop + side*17.5f*sin(bank), -6.f, 8.f);
        float bend = std::acos(std::hypot(height, y)/84) - rest;
        float offset = std::atan2(y, height) - std::atan2(y, z);
        goal[i+1] += bank;
        goal[i+2] += side * (bend + offset - lean);
        goal[i+3] += side * 2*bend;
        goal[i+4] += side * (bend - offset);
    }
}

// Bounded, critically damped tracking. Preserve velocity on command changes.
void follow(float &angle, float &speed, float target, float omega, float vmax, float dt) {
    const float error = target - angle;
    const float force = omega*omega*error - 2*omega*speed;
    speed = clamp(speed + clamp(force, -18*vmax, 18*vmax)*dt, -vmax, vmax);
    angle += speed * dt;
    if (std::abs(angle-target) < 1e-5f && std::abs(speed) < 1e-4f) {
        angle = target;
        speed = 0;
    }
}
}  // namespace

int groenie_state_size() { return sizeof(GroenieState); }

const char *groenie_axis(int index) {
    return index >= 0 && index < GROENIE_AXES ? names[index] : nullptr;
}

void groenie_reset(GroenieState *s) {
    *s = {};
    std::copy_n(home, GROENIE_AXES, s->target);
    s->ring_rgb[0] = .78f; s->ring_rgb[1] = .97f; s->ring_rgb[2] = .1f;
    s->gaze_deadline = .58f;
    s->blink_at = 1.82f;
    s->startle_age = 2;
    s->random_state = 41;
}

void groenie_tick(GroenieState *s, const GroenieInput *input, float dt) {
    if (!(dt > 0 && dt <= .05f)) return;
    s->phase += dt;
    s->startle_age += dt;
    // Keep sub-frame precision when the studio runs for days.
    if (s->phase > 628.31853f) {
        s->phase -= 628.31853f;
        s->blink_at -= 628.31853f;
        s->gaze_deadline -= 628.31853f;
    }
    float goal[GROENIE_AXES];
    std::copy_n(home, GROENIE_AXES, goal);
    const bool active = fresh(*input);
    const Pose p = active ? perform(*s, *input) : Pose{};
    if (active) {
        goal[neck] += clamp(-p.reach + .011f*input->gyro_x, -.28f, .24f);
        // Counter-rotate the tilt joint as the neck reaches forward.
        goal[tilt] += clamp(-p.reach - p.pitch - p.lean, -.43f, .43f);
        goal[pan] = clamp(p.yaw, -.88f, .88f);
        goal[roll] = clamp(p.cant, -.29f, .29f);
    }
    s->mouth += (p.jaw - s->mouth)*std::min(1.f, dt*(p.jaw > s->mouth ? 32 : 12));
    // 12 degree swept CAD envelope. Keep a little margin at both stops.
    goal[mouth] = .187f*s->mouth;
    const int steps = static_cast<int>(std::ceil(dt/.01f));
    for (int k = 0; k < steps; ++k) {
        // Shape the body trajectory BEFORE solving the paired legs. Clipping knee
        // and ankle speed separately can roll a sole onto its heel in a fast turn.
        float bank = active ? clamp(p.bank - .006f*input->gyro_y, -.05f, .05f) : 0;
        follow(s->posture[0], s->posture_rate[0], p.drop_mm, 12, 18.f, dt/steps);
        follow(s->posture[1], s->posture_rate[1], p.lean, 10, .20f, dt/steps);
        follow(s->posture[2], s->posture_rate[2], bank, 10, .17f, dt/steps);
        for (int i = neck; i < GROENIE_AXES; ++i) {
            const float rate = i == pan ? 13.f : i == tilt ? 11.f : i == neck ? 8.f : 10.f;
            const float vmax = i == pan ? 1.95f : i == tilt ? 1.1f : i == neck ? .65f : 1.4f;
            follow(s->target[i], s->velocity[i], goal[i], i == mouth ? 40.f : rate, vmax, dt/steps);
        }
    }
    legs(goal, s->posture[0], s->posture[1], s->posture[2]);
    std::copy_n(goal, neck, s->target);
    s->blink = p.blink;
    for (int i = 0; i < 3; ++i) {
        s->ring_rgb[i] += (p.rgb[i]*p.brightness - s->ring_rgb[i])*std::min(1.f, dt*32);
    }
}
