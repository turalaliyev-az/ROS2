#include "drive_ctrl.h"

#include <math.h>
#include <string.h>

// ==========================================================
// Speed loop tuning (unchanged from v5, 2026-10-16)
// ==========================================================
// Wheel speed loop: feedforward (deadband offset + slope) plus PI, run at
// 50 Hz with speed measured over a 100 ms window.
// Two-wheel platform (centre axle, four casters, 24 V motors), measured on
// the ground 2026-10-15 with the 0x35 calibration mode:
//   PWM that keeps a wheel rolling at 0.06-0.17 m/s: left 208-251, right
//   270-311 (the right drive is consistently ~50 PWM stiffer);
//   breaking away from standstill: 330-410, i.e. ~130 more than rolling;
//   in the air (no load) the same wheels turn from ~150.
// Once rolling the load is small: on the ground 0.5 m/s took only ~190-250
// PWM (2026-10-16 diagnostics), about what the wheels need in the air. So the
// feedforward is the larger of the slow-rolling friction and the unloaded
// motor line PWM_FREE + PWM_PER_TICK_S * speed.
#define PWM_FREE             150.0f
#define PWM_PER_TICK_S       0.4f   // per tick/s at 148 ticks/turn (0.8 at 74)
// Break-away: static friction needs more than rolling. While a wheel told to
// move gets no encoder tick for STICK_TICKS of its expected tick interval
// (at least STICK_MIN_S), a push rises at STICTION_RATE up to STICTION_MAX;
// the first tick in the commanded direction drops it at STICTION_FADE, so
// the extra force doesn't carry on into a jump once it rolls. Breaking away
// takes ~130-180 more than rolling: a 300 push fading at 1500/s threw the
// robot to 1.6 m/s for a 0.15 m/s target (2026-10-16).
#define STICK_MIN_S          0.15f
#define STICK_TICKS          4.0f   // 4x edges are unevenly spaced: allow more
#define STICTION_RATE        600.0f
#define STICTION_MAX         180.0f
#define STICTION_FADE        6000.0f
// Overspeed guard: a wheel running faster than OVERSPEED_FACTOR times its
// target plus OVERSPEED_MARGIN gets no drive at all until it slows down, so
// no break-away or wound-up integral can ever turn into a lurch.
#define OVERSPEED_FACTOR     1.5f
#define OVERSPEED_MARGIN     30.0f
// Asymmetric integral, limited to a band around the target (see v5 notes in
// git history): a firm proportional term holds the speed, a slow and small
// integral only trims.
#define SPEED_KP             2.0f
#define SPEED_KI_UP          3.0f
#define SPEED_KI_DOWN        3.0f
#define INTEGRAL_BAND_FRAC   0.3f
#define INTEGRAL_BAND        20.0f
#define INTEGRAL_LIMIT_PWM   60.0f
#define INTEGRAL_BACKOFF_PWM 60.0f
// v6: while a wheel shows no motion its real speed is unknown -- a dead
// encoder looks exactly like a stuck wheel, and the loop's answer to "stuck"
// is to push harder. Never push harder than breaking away can need (the
// stiffest wheel needed ~500 on the ground, 2026-11-24).
#define STUCK_PWM_CAP        650.0f

// ==========================================================
// Fault thresholds (v6)
// ==========================================================
// Below FAULT_MIN_TPS (~0.045 m/s) a wheel may creep without a tick for a
// long time, so stall and direction checks start above it.
#define FAULT_MIN_TPS        15.0f
// No tick in the commanded direction for this long: the push has long since
// reached its maximum (~0.5 s), the wheel is not going to move. Same time as
// motor_bridge's own check, which stays as a second, independent layer.
#define FAULT_STALL_S        1.5f
// Turning against the command: swapped motor or encoder wires make the speed
// loop push the wheel ever faster the wrong way, so this one counts encoder
// ticks directly instead of waiting for the 100 ms speed window: ~4.4 cm of
// wheel travel the wrong way. (Coasting on after a reversal is a few ticks.)
#define FAULT_REVERSE_TICKS  15
// Far faster than commanded (lurches after break-away stay well under this).
#define FAULT_OVER_FACTOR    2.0f
#define FAULT_OVER_MARGIN    80.0f
#define FAULT_OVER_S         0.5f
// Faster than the robot may ever go (profile max 2.0 m/s = 676 ticks/s),
// commanded or not, calibration mode included: a driver that drives by itself.
#define FAULT_ABS_TPS        800.0f
#define FAULT_ABS_S          0.2f
// Told to stand still (speed mode, zero targets: the motors are braking) yet
// rolling at ~0.9 m/s for a second: nobody pushes a braked robot that fast,
// a stop from top speed takes well under that.
#define FAULT_IDLE_TPS       300.0f
#define FAULT_IDLE_S         1.0f
// Encoder vs gyro: the body turns at least MISMATCH_MIN_GYRO and the
// encoders' turn rate differs from the gyro's by MISMATCH_RAD_S. Only that
// direction (a wheel lifted off the floor turns the encoders, not the body,
// and must not trip it).
#define M_PER_TICK           0.00296f   // wheel diameter 0.1394 m, 148 ticks/turn
#define TRACK_M              0.5443f
#define MISMATCH_MIN_GYRO    0.4f
#define MISMATCH_RAD_S       0.6f
#define MISMATCH_S           0.3f
// Without the gyro a dead encoder only looks "stuck": then a stuck wheel held
// at STUCK_PWM_CAP this long is a stall too (breaking away needs the cap
// for a moment at most).
#define FAULT_CAPPED_S       0.5f
// Clearing: commands zero and both wheels still for this long.
#define FAULT_CLEAR_S        0.5f
#define FAULT_CLEAR_TPS      20.0f

// ==========================================================
void speed_window_update(speed_window_t *w, int32_t tot_l, int32_t tot_r, uint64_t t_us,
                         float *spd_l, float *spd_r) {
    const int len = SPEED_WINDOW + 1;
    int newest = w->head;
    w->l[newest] = tot_l; w->r[newest] = tot_r; w->t[newest] = t_us;
    w->head = (w->head + 1) % len;
    if (w->count < len) { w->count++; }
    int oldest = (w->count < len) ? 0 : w->head;

    float span = (float)(w->t[newest] - w->t[oldest]) * 1e-6f;
    if (w->count < 2 || span <= 0.0f) { *spd_l = 0.0f; *spd_r = 0.0f; return; }
    *spd_l = (float)(w->l[newest] - w->l[oldest]) / span;
    *spd_r = (float)(w->r[newest] - w->r[oldest]) / span;
}

void wheel_ctrl_reset(wheel_ctrl_t *c, int32_t count) {
    c->integral = 0.0f;
    c->boost = 0.0f;
    c->since_tick_s = 0.0f;
    c->last_target = 0;
    c->last_count = count;
    c->stuck = false;
    c->against = 0;
}

float wheel_ctrl_update(wheel_ctrl_t *c, int16_t target, float measured, int32_t count, float dt) {
    int32_t moved = count - c->last_count;
    c->last_count = count;
    bool reversed = (c->last_target != 0) && ((target > 0) != (c->last_target > 0));
    if (target == 0 || reversed) {
        c->integral = 0.0f;
        c->boost = 0.0f;
        c->since_tick_s = 0.0f;
        c->against = 0;
    }
    c->last_target = target;
    c->stuck = false;
    if (target == 0) { return 0.0f; }

    float sign = (target > 0) ? 1.0f : -1.0f;
    float err = (float)target - measured;

    // Static friction: no tick in the commanded direction for a few expected
    // tick intervals means the wheel is stuck, not just slow.
    if ((float)moved * sign > 0.0f) {
        c->since_tick_s = 0.0f;
        c->against = 0;
    } else {
        c->since_tick_s += dt;
        if ((float)moved * sign < 0.0f) { c->against += (moved > 0) ? moved : -moved; }
    }
    float stuck_after = fmaxf(STICK_MIN_S, STICK_TICKS / fabsf((float)target));
    bool stuck = c->since_tick_s > stuck_after;
    c->stuck = stuck;
    if (stuck) {
        c->boost = fminf(STICTION_MAX, c->boost + STICTION_RATE * dt);
    } else {
        c->boost = fmaxf(0.0f, c->boost - STICTION_FADE * dt);
    }

    float ff = fmaxf(c->kinetic, PWM_FREE + PWM_PER_TICK_S * fabsf((float)target));
    float out = sign * (ff + c->boost) + SPEED_KP * err + c->integral;

    bool saturated = (fabsf(out) >= (float)MAX_PWM_LIMIT) && ((out > 0.0f) == (err > 0.0f));
    // Not while stuck: breaking away is the push's job. An integral wound up
    // during a 0.5 s stick (it reached its limit) added to the push at
    // break-away and ran the robot at 0.5 m/s for a 0.15 m/s target
    // (2026-10-16 ground test).
    bool near = fabsf(err) < INTEGRAL_BAND_FRAC * fabsf((float)target) + INTEGRAL_BAND;
    if (!saturated && !stuck && near) {
        c->integral += ((err * sign > 0.0f) ? SPEED_KI_UP : SPEED_KI_DOWN) * err * dt;
        // Measured along the commanded direction. Friction is handled by the
        // feedforward and the break-away push, so the integral only trims;
        // it is limited, never dumped (dumping it on the first overshoot made
        // the wheels stick-slip under the full weight on two motors).
        float i_dir = c->integral * sign;
        if (i_dir > INTEGRAL_LIMIT_PWM) { i_dir = INTEGRAL_LIMIT_PWM; }
        else if (i_dir < -INTEGRAL_BACKOFF_PWM) { i_dir = -INTEGRAL_BACKOFF_PWM; }
        c->integral = i_dir * sign;
    }

    if (out > MAX_PWM_LIMIT) { out = MAX_PWM_LIMIT; }
    else if (out < -MAX_PWM_LIMIT) { out = -MAX_PWM_LIMIT; }
    if (stuck && fabsf(out) > STUCK_PWM_CAP) { out = sign * STUCK_PWM_CAP; }
    // Overshoot is corrected by coasting, not by driving the motor backward.
    if (out * sign < 0.0f) { out = 0.0f; }
    if (measured * sign > OVERSPEED_FACTOR * fabsf((float)target) + OVERSPEED_MARGIN) {
        c->boost = 0.0f;
        out = 0.0f;
    }
    return out;
}

// ==========================================================
static int16_t clamp16(float v) {
    if (v > 32767.0f) { return 32767; }
    if (v < -32767.0f) { return -32767; }
    return (int16_t)v;
}

static bool trip(fault_monitor_t *m, fault_code_t code, int wheel, const fault_inputs_t *in) {
    m->fault.code = (uint8_t)code;
    m->fault.wheel = (uint8_t)(wheel + 1);
    m->fault.target = (wheel >= 0) ? in->target[wheel] : 0;
    m->fault.measured = (wheel >= 0) ? clamp16(in->measured[wheel]) : 0;
    m->fault.pwm = (wheel >= 0) ? clamp16(in->out[wheel]) : 0;
    m->idle_s = 0.0f;
    if (m->count < 65535) { m->count++; }
    return true;
}

void fault_monitor_trip(fault_monitor_t *m, fault_code_t code) {
    if (m->fault.code != FAULT_NONE) { return; }
    memset(&m->fault, 0, sizeof(m->fault));
    m->fault.code = (uint8_t)code;
    m->idle_s = 0.0f;
    if (m->count < 65535) { m->count++; }
}

bool fault_disables_drivers(uint8_t code) {
    return code == FAULT_OVERSPEED || code == FAULT_CONTROL_TIMEOUT;
}

bool fault_monitor_update(fault_monitor_t *m, const fault_inputs_t *in, float dt) {
    if (m->fault.code != FAULT_NONE) {
        bool still = fabsf(in->measured[0]) < FAULT_CLEAR_TPS && fabsf(in->measured[1]) < FAULT_CLEAR_TPS;
        if (in->cmd_zero && still) {
            m->idle_s += dt;
            if (m->idle_s >= FAULT_CLEAR_S) {
                uint16_t count = m->count;
                fault_info_t last = m->fault;
                memset(m, 0, sizeof(*m));
                m->count = count;
                m->fault = last;           // details stay readable until the next fault
                m->fault.code = FAULT_NONE;
                return false;
            }
        } else {
            m->idle_s = 0.0f;
        }
        return true;
    }

    bool any_cmd = false;
    for (int i = 0; i < 2; i++) {
        float meas = in->measured[i];
        // A wheel faster than the robot may ever go: in every mode.
        m->abs_over_s[i] = (fabsf(meas) > FAULT_ABS_TPS) ? m->abs_over_s[i] + dt : 0.0f;
        if (m->abs_over_s[i] >= FAULT_ABS_S) { return trip(m, FAULT_OVERSPEED, i, in); }

        // Braking (speed mode, all targets zero) yet rolling fast.
        bool idle = !in->raw && in->cmd_zero;
        m->idle_over_s[i] = (idle && fabsf(meas) > FAULT_IDLE_TPS) ? m->idle_over_s[i] + dt : 0.0f;
        if (m->idle_over_s[i] >= FAULT_IDLE_S) { return trip(m, FAULT_OVERSPEED, i, in); }

        float t = (float)in->target[i];
        if (in->raw || in->target[i] == 0) {
            m->over_s[i] = 0.0f;
            continue;
        }
        any_cmd = true;
        // Any target, however small: swapped wires run away from the first push.
        if (in->against[i] >= FAULT_REVERSE_TICKS) { return trip(m, FAULT_REVERSE, i, in); }
        if (fabsf(t) < FAULT_MIN_TPS) {
            m->over_s[i] = 0.0f;
            continue;
        }
        float sign = (t > 0.0f) ? 1.0f : -1.0f;
        float along = meas * sign;

        if (in->since_tick_s[i] >= FAULT_STALL_S) { return trip(m, FAULT_STALL, i, in); }
        bool capped = !in->gyro_valid && in->stuck[i] && fabsf(in->out[i]) >= STUCK_PWM_CAP - 1.0f;
        m->capped_s[i] = capped ? m->capped_s[i] + dt : 0.0f;
        if (m->capped_s[i] >= FAULT_CAPPED_S) { return trip(m, FAULT_STALL, i, in); }

        m->over_s[i] = (along > FAULT_OVER_FACTOR * fabsf(t) + FAULT_OVER_MARGIN) ? m->over_s[i] + dt : 0.0f;
        if (m->over_s[i] >= FAULT_OVER_S) { return trip(m, FAULT_OVERSPEED, i, in); }
    }

    if (any_cmd && in->gyro_valid) {
        // Drive frame and body: a reversed drive flips both "forward" and
        // "left", which leaves the turn rate's sign as it is.
        float w_enc = (in->measured[1] - in->measured[0]) * M_PER_TICK / TRACK_M;
        bool body_turns = fabsf(in->gyro_z) > MISMATCH_MIN_GYRO;
        bool disagree = fabsf(in->gyro_z - w_enc) > MISMATCH_RAD_S;
        m->mismatch_s = (body_turns && disagree) ? m->mismatch_s + dt : 0.0f;
        if (m->mismatch_s >= MISMATCH_S) { return trip(m, FAULT_ENCODER_GYRO, -1, in); }
    } else {
        m->mismatch_s = 0.0f;
    }
    return false;
}

// ==========================================================
void drive_init(drive_t *d, float kinetic_left, float kinetic_right) {
    memset(d, 0, sizeof(*d));
    d->wheel[0].kinetic = kinetic_left;
    d->wheel[1].kinetic = kinetic_right;
}

void drive_cycle(drive_t *d, const drive_cmd_t *cmd, int32_t count_l, int32_t count_r,
                 uint64_t t_us, float dt, float out[2]) {
    int32_t count[2] = {count_l, count_r};
    speed_window_update(&d->speed, count_l, count_r, t_us, &d->measured[0], &d->measured[1]);
    bool faulted = d->mon.fault.code != FAULT_NONE;
    for (int i = 0; i < 2; i++) {
        if (cmd->raw || faulted) {
            // Calibration sets the PWM itself; a fault gives none. Either way
            // the speed loop starts afresh afterwards.
            wheel_ctrl_reset(&d->wheel[i], count[i]);
            float p = cmd->raw ? (float)cmd->pwm[i] : 0.0f;
            out[i] = fmaxf(-(float)MAX_PWM_LIMIT, fminf((float)MAX_PWM_LIMIT, p));
            if (faulted) { out[i] = 0.0f; }
        } else {
            out[i] = wheel_ctrl_update(&d->wheel[i], cmd->target[i], d->measured[i], count[i], dt);
        }
    }

    fault_inputs_t in = {
        .target = {cmd->raw ? 0 : cmd->target[0], cmd->raw ? 0 : cmd->target[1]},
        .measured = {d->measured[0], d->measured[1]},
        .out = {out[0], out[1]},
        .since_tick_s = {d->wheel[0].since_tick_s, d->wheel[1].since_tick_s},
        .against = {d->wheel[0].against, d->wheel[1].against},
        .stuck = {d->wheel[0].stuck, d->wheel[1].stuck},
        .raw = cmd->raw,
        .cmd_zero = cmd->target[0] == 0 && cmd->target[1] == 0 && cmd->pwm[0] == 0 && cmd->pwm[1] == 0,
        .gyro_valid = cmd->gyro_valid,
        .gyro_z = cmd->gyro_z,
    };
    if (fault_monitor_update(&d->mon, &in, dt)) {
        for (int i = 0; i < 2; i++) {
            out[i] = 0.0f;
            wheel_ctrl_reset(&d->wheel[i], count[i]);
        }
    }
}
