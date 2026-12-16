#include "drive_ctrl.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

// ==========================================================
// Speed loop tuning (v5, 2026-10-16; break-away and load: v6.1)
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
// (at least STICK_MIN_S), a push rises at STICTION_RATE; the first tick in the
// commanded direction drops it at STICTION_FADE, so the extra force doesn't
// carry on into a jump once it rolls (a 300 push fading at 1500/s threw the
// robot to 1.6 m/s for a 0.15 m/s target, 2026-10-16).
// v6.1: a load on the robot (2026-11-24) needed more than the old +180 push
// limit. Now the push rises until the wheel moves, up to the wheel's
// push_limit, and the output that broke the wheel free is remembered per
// direction: the next start rises at BREAKAWAY_FAST_RATE to
// BREAKAWAY_FAST_UNTIL of it, then slowly again. A lighter load breaks free
// on the way up, a step (30 PWM) above what it needs, and is learned anew.
#define STICK_MIN_S          0.15f
#define STICK_TICKS          4.0f   // 4x edges are unevenly spaced: allow more
#define STICTION_RATE        600.0f
#define STICTION_FADE        6000.0f
#define BREAKAWAY_FAST_RATE  1500.0f
#define BREAKAWAY_FAST_UNTIL 0.9f
#define BREAKAWAY_MIN_PUSH   20.0f  // a start that needed less push teaches nothing
// The most a stuck wheel may get. A dead encoder looks exactly like a stuck
// wheel, so the limit is what keeps that from turning into a runaway. Above
// PUSH_LIMIT_NO_GYRO only while the gyro can see what the push does: one
// wheel spinning on a dead encoder turns the body (caught within ~0.4 s).
// v6.2: with BOTH wheels stuck, both encoders dead at once (their shared
// supply) would drive the robot straight, which the gyro can't see (review
// 2026-11-25: 2.3 m/s and 1.4 m before the stall fault at 850). Then the
// accelerometer watches instead: a robot really stuck doesn't speed up, one
// on dead encoders does (ACCEL_MOVED_MPS). Without it, PUSH_LIMIT_NO_GYRO.
#define PUSH_LIMIT_GYRO      850.0f
#define PUSH_LIMIT_NO_GYRO   650.0f
// The accelerometer's horizontal axes integrated while both wheels are stuck:
// a body speed this high would have turned the wheels ~4 ticks by now. The
// tilt the body takes while the motors strain (~0.5 deg, 0.09 m/s^2) needs
// ~3 s to get there; by then the stall fault has long stopped the push.
#define ACCEL_MOVED_MPS      0.25f
// The rest reference follows the accelerometer while the robot stands still
// (commands zero, wheels still) with this time constant.
#define ACCEL_REF_TAU_S      1.0f
// Acceleration the board allows on a wheel's target, ticks/s per s (2 m/s^2;
// the PC itself asks for at most ~0.8). Slowing down is never limited. A
// corrupted command frame that passes the checksum can then change a wheel's
// speed by ~0.1 m/s before the next frame, not throw the robot forward
// (review 2026-11-25: 0.96 m/s for a 50 ms frame of 1000 ticks/s).
#define WHEEL_ACCEL_TPS2     676.0f
// Load: more weight raises rolling friction too, beyond what the small
// integral can trim. When a rolling wheel stays well under its target (or the
// integral sits at its limit) for LOAD_HOLD_S, the feedforward grows at
// LOAD_RATE, up to LOAD_MAX; too fast for that long, it shrinks back to 0.
// A wheel that broke free and then sticks again under the same command could
// not keep rolling: LOAD_STEP more at once.
#define LOAD_MIN_TPS         20.0f
#define LOAD_SLOW_FRAC       0.7f
#define LOAD_HOLD_S          1.0f
#define LOAD_RATE            60.0f
#define LOAD_MAX             250.0f
#define LOAD_STEP            30.0f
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

// ==========================================================
// Fault thresholds (v6)
// ==========================================================
// Below FAULT_MIN_TPS (~0.045 m/s) a wheel may creep without a tick for a
// long time, so stall and direction checks start above it.
#define FAULT_MIN_TPS        15.0f
// Stall: the push has reached the wheel's push_limit and stayed there for
// FAULT_LIMIT_S (and no tick for FAULT_STALL_MIN_S) -- everything allowed was
// tried, the wheel is not going to move. Or simply no tick for FAULT_STALL_MAX_S.
// v6.2: the first rule for any target, however slow (a slow turn on a dead
// encoder without the IMU spun the wheel forever; review 2026-11-25).
#define FAULT_LIMIT_S        0.5f
#define FAULT_STALL_MIN_S    0.7f
#define FAULT_STALL_MAX_S    3.0f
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
// One wheel shows no tick, yet the body turns the way that wheel's command
// turns it, beyond what the encoders show, by SILENT_TURN_RAD: that wheel
// moves and its encoder doesn't count (0.06 rad = 33 mm of that wheel, ~11
// ticks of a working encoder). The general rule above needs the body turning
// 0.4 rad/s for 0.3 s: on 2026-11-25 (firmware 6.2, robot-right encoder
// silent, 0.1 m/s with load) the push spun the wheel up and the robot turned
// 27 deg before it tripped, 56 deg until it stood.
#define SILENT_TURN_RAD      0.06f
// The gyro's rest offset: followed while standing still, at most this much.
#define GYRO_REF_TAU_S       2.0f
#define GYRO_REF_MAX         0.35f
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
    c->at_limit = false;
    c->rolled = false;
    c->against = 0;
    c->last_out = 0.0f;
    c->slow_s = 0.0f;
    c->fast_s = 0.0f;
    c->over = false;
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
        c->slow_s = 0.0f;
        c->fast_s = 0.0f;
        c->rolled = false;
    }
    c->last_target = target;
    bool was_stuck = c->stuck && !reversed;
    c->stuck = false;
    c->at_limit = false;
    if (target == 0) {
        c->last_out = 0.0f;
        c->over = false;
        return 0.0f;
    }

    float sign = (target > 0) ? 1.0f : -1.0f;
    int dir = (target > 0) ? 0 : 1;
    float err = (float)target - measured;

    // Static friction: no tick in the commanded direction for a few expected
    // tick intervals means the wheel is stuck, not just slow.
    if ((float)moved * sign > 0.0f) {
        // Broke free: remember what it took, for this load and direction.
        if (was_stuck && c->boost > BREAKAWAY_MIN_PUSH) { c->learned[dir] = c->last_out; }
        // v6.4: static friction has let go and rolling needs far less: the
        // push goes at once, not over the next ~80 ms (that surge threw the
        // loaded robot to 0.18-0.24 m/s for a 0.1 m/s start, 2026-11-25).
        if (was_stuck) { c->boost = 0.0f; }
        c->rolled = true;
        c->since_tick_s = 0.0f;
        c->against = 0;
    } else {
        c->since_tick_s += dt;
        if ((float)moved * sign < 0.0f) { c->against += (moved > 0) ? moved : -moved; }
    }
    float stuck_after = fmaxf(STICK_MIN_S, STICK_TICKS / fabsf((float)target));
    bool stuck = c->since_tick_s > stuck_after;
    c->stuck = stuck;
    if (stuck && !was_stuck && c->rolled) {
        c->load = fminf(LOAD_MAX, c->load + LOAD_STEP);     // couldn't keep rolling
    }

    float ff = fmaxf(c->kinetic, PWM_FREE + PWM_PER_TICK_S * fabsf((float)target)) + c->load;
    float base = sign * ff + SPEED_KP * err + c->integral;     // the loop without the push
    if (stuck) {
        // Push until it moves: quickly up to most of what breaking away took
        // last time, then slowly, never beyond the push limit.
        float now_abs = base * sign + c->boost;
        float rate = (now_abs < BREAKAWAY_FAST_UNTIL * c->learned[dir]) ? BREAKAWAY_FAST_RATE : STICTION_RATE;
        float room = fmaxf(0.0f, c->push_limit - base * sign);
        c->boost = fminf(room, c->boost + rate * dt);
    } else {
        c->boost = fmaxf(0.0f, c->boost - STICTION_FADE * dt);
    }
    float out = base + sign * c->boost;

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

    // Load: a rolling wheel that stays too slow (or whose integral is pinned)
    // needs more feedforward; one that stays too fast, less.
    float along = measured * sign;
    if (!stuck && fabsf((float)target) >= LOAD_MIN_TPS) {
        float i_dir = c->integral * sign;
        bool too_slow = along < LOAD_SLOW_FRAC * fabsf((float)target) || i_dir >= INTEGRAL_LIMIT_PWM - 1.0f;
        bool too_fast = i_dir <= -INTEGRAL_BACKOFF_PWM + 1.0f
                        || along > OVERSPEED_FACTOR * fabsf((float)target) + OVERSPEED_MARGIN;
        c->slow_s = too_slow ? c->slow_s + dt : 0.0f;
        c->fast_s = too_fast ? c->fast_s + dt : 0.0f;
        if (c->slow_s > LOAD_HOLD_S) { c->load = fminf(LOAD_MAX, c->load + LOAD_RATE * dt); }
        if (c->fast_s > LOAD_HOLD_S) { c->load = fmaxf(0.0f, c->load - LOAD_RATE * dt); }
    } else {
        c->slow_s = 0.0f;
        c->fast_s = 0.0f;
    }

    if (out > MAX_PWM_LIMIT) { out = MAX_PWM_LIMIT; }
    else if (out < -MAX_PWM_LIMIT) { out = -MAX_PWM_LIMIT; }
    if (stuck && fabsf(out) > c->push_limit) { out = sign * c->push_limit; }
    c->at_limit = stuck && fabsf(out) >= c->push_limit - 1.0f;
    // Overshoot is corrected by coasting, not by driving the motor backward.
    if (out * sign < 0.0f) { out = 0.0f; }
    bool over = along > OVERSPEED_FACTOR * fabsf((float)target) + OVERSPEED_MARGIN;
    if (over) {
        c->boost = 0.0f;
        out = 0.0f;
        // v6.4: the feedforward with its learned load drove it this fast:
        // less load from now on (a load learned while stick-slipping started
        // the wheel at 350 PWM where ~230 keeps it rolling, 2026-11-25).
        if (!c->over) { c->load = fmaxf(0.0f, c->load - LOAD_STEP); }
    }
    c->over = over;
    c->last_out = fabsf(out);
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
    if (m->fault.code == (uint8_t)code) { return; }
    memset(&m->fault, 0, sizeof(m->fault));
    m->fault.code = (uint8_t)code;
    m->idle_s = 0.0f;
    if (m->count < 65535) { m->count++; }
}

bool fault_disables_drivers(uint8_t code) {
    // ENCODER_ACCEL keeps the drivers on: zero PWM brakes the wheels, which a
    // robot rolling on dead encoders needs.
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
        // Any target, however small: swapped wires run away from the first push,
        // and a wheel pushed with all it may get without moving is stuck.
        if (in->against[i] >= FAULT_REVERSE_TICKS) { return trip(m, FAULT_REVERSE, i, in); }
        m->limit_s[i] = in->at_limit[i] ? m->limit_s[i] + dt : 0.0f;
        bool gave_all = m->limit_s[i] >= FAULT_LIMIT_S && in->since_tick_s[i] >= FAULT_STALL_MIN_S;
        if (gave_all) { return trip(m, FAULT_STALL, i, in); }
        if (fabsf(t) < FAULT_MIN_TPS) {
            m->over_s[i] = 0.0f;
            continue;
        }
        float sign = (t > 0.0f) ? 1.0f : -1.0f;
        float along = meas * sign;

        if (in->since_tick_s[i] >= FAULT_STALL_MAX_S) { return trip(m, FAULT_STALL, i, in); }

        m->over_s[i] = (along > FAULT_OVER_FACTOR * fabsf(t) + FAULT_OVER_MARGIN) ? m->over_s[i] + dt : 0.0f;
        if (m->over_s[i] >= FAULT_OVER_S) { return trip(m, FAULT_OVERSPEED, i, in); }
    }

    if (any_cmd && in->accel_speed > ACCEL_MOVED_MPS) {
        return trip(m, FAULT_ENCODER_ACCEL, -1, in);
    }
    if (any_cmd && in->gyro_valid && isfinite(in->gyro_z)) {
        // Drive frame and body: a reversed drive flips both "forward" and
        // "left", which leaves the turn rate's sign as it is.
        float w_enc = (in->measured[1] - in->measured[0]) * M_PER_TICK / TRACK_M;
        bool body_turns = fabsf(in->gyro_z) > MISMATCH_MIN_GYRO;
        bool disagree = fabsf(in->gyro_z - w_enc) > MISMATCH_RAD_S;
        m->mismatch_s = (body_turns && disagree) ? m->mismatch_s + dt : 0.0f;
        if (m->mismatch_s >= MISMATCH_S) { return trip(m, FAULT_ENCODER_GYRO, -1, in); }
        for (int i = 0; i < 2; i++) {
            if (in->target[i] == 0 || in->since_tick_s[i] <= 0.0f || in->against[i] > 0) {
                // Not commanded, just ticked, or counting the wrong way
                // (swapped wires: REVERSE tells that apart).
                m->silent_turn[i] = 0.0f;
                continue;
            }
            // Drive right forward turns the body counter-clockwise, drive left
            // forward clockwise.
            float way = ((i == 1) ? 1.0f : -1.0f) * ((in->target[i] > 0) ? 1.0f : -1.0f);
            float turn = m->silent_turn[i] + (in->gyro_z - w_enc) * way * dt;
            m->silent_turn[i] = fmaxf(-SILENT_TURN_RAD, turn);
            if (m->silent_turn[i] >= SILENT_TURN_RAD) { return trip(m, FAULT_ENCODER_GYRO, i, in); }
        }
    } else {
        m->mismatch_s = 0.0f;
        m->silent_turn[0] = m->silent_turn[1] = 0.0f;
    }
    return false;
}

// ==========================================================
void drive_init(drive_t *d, float kinetic_left, float kinetic_right) {
    memset(d, 0, sizeof(*d));
    d->wheel[0].kinetic = kinetic_left;
    d->wheel[1].kinetic = kinetic_right;
    d->wheel[0].push_limit = d->wheel[1].push_limit = PUSH_LIMIT_NO_GYRO;
}

void drive_cycle(drive_t *d, const drive_cmd_t *cmd, int32_t count_l, int32_t count_r,
                 uint64_t t_us, float dt, float out[2]) {
    int32_t count[2] = {count_l, count_r};
    speed_window_update(&d->speed, count_l, count_r, t_us, &d->measured[0], &d->measured[1]);
    bool faulted = d->mon.fault.code != FAULT_NONE;
    bool gyro = cmd->gyro_valid && isfinite(cmd->gyro_z);
    bool accel = cmd->accel_valid && isfinite(cmd->accel[0]) && isfinite(cmd->accel[1]);
    bool stuck_before[2] = {d->wheel[0].stuck, d->wheel[1].stuck};
    int16_t target[2] = {0, 0};
    for (int i = 0; i < 2; i++) {
        // Above the no-gyro limit only while the IMU can see what the push
        // does: the gyro a wheel spinning on its own, the accelerometer the
        // whole robot moving while both wheels show nothing.
        bool watched = gyro && (!stuck_before[1 - i] || (accel && d->acc_ref_ok));
        d->wheel[i].push_limit = watched ? PUSH_LIMIT_GYRO : PUSH_LIMIT_NO_GYRO;
        if (cmd->raw || faulted) {
            // Calibration sets the PWM itself; a fault gives none. Either way
            // the speed loop starts afresh afterwards.
            wheel_ctrl_reset(&d->wheel[i], count[i]);
            d->target[i] = 0.0f;
            float p = cmd->raw ? (float)cmd->pwm[i] : 0.0f;
            out[i] = fmaxf(-(float)MAX_PWM_LIMIT, fminf((float)MAX_PWM_LIMIT, p));
            if (faulted) { out[i] = 0.0f; }
        } else {
            // The board's own acceleration limit: through zero on a reversal,
            // slowing down at once, speeding up at most WHEEL_ACCEL_TPS2.
            float want = (float)cmd->target[i], cur = d->target[i];
            if (want * cur < 0.0f) { cur = 0.0f; }
            if (fabsf(want) <= fabsf(cur)) {
                cur = want;
            } else {
                float step = fminf(fabsf(want) - fabsf(cur), WHEEL_ACCEL_TPS2 * dt);
                cur += (want > 0.0f) ? step : -step;
            }
            d->target[i] = cur;
            target[i] = (int16_t)lroundf(cur);
            out[i] = wheel_ctrl_update(&d->wheel[i], target[i], d->measured[i], count[i], dt);
        }
    }

    // Accelerometer: the rest reference while standing still, the body speed
    // gained while both wheels are stuck (and so should be standing still).
    bool cmd_zero = cmd->target[0] == 0 && cmd->target[1] == 0 && cmd->pwm[0] == 0 && cmd->pwm[1] == 0;
    bool still = fabsf(d->measured[0]) < 5.0f && fabsf(d->measured[1]) < 5.0f;
    if (accel && cmd_zero && !cmd->raw && still) {
        float k = d->acc_ref_ok ? fminf(1.0f, dt / ACCEL_REF_TAU_S) : 1.0f;
        for (int a = 0; a < 2; a++) { d->acc_ref[a] += (cmd->accel[a] - d->acc_ref[a]) * k; }
        d->acc_ref_ok = true;
    }
    if (gyro && cmd_zero && !cmd->raw && still) {
        float k = d->gyro_ref_ok ? fminf(1.0f, dt / GYRO_REF_TAU_S) : 1.0f;
        float ref = d->gyro_ref + (cmd->gyro_z - d->gyro_ref) * k;
        d->gyro_ref = fmaxf(-GYRO_REF_MAX, fminf(GYRO_REF_MAX, ref));
        d->gyro_ref_ok = true;
    }
    bool both_stuck = !cmd->raw && !faulted && target[0] != 0 && target[1] != 0
                      && d->wheel[0].stuck && d->wheel[1].stuck;
    float accel_speed = 0.0f;
    if (both_stuck && accel && d->acc_ref_ok) {
        for (int a = 0; a < 2; a++) { d->acc_v[a] += (cmd->accel[a] - d->acc_ref[a]) * dt; }
        accel_speed = sqrtf(d->acc_v[0] * d->acc_v[0] + d->acc_v[1] * d->acc_v[1]);
    } else {
        d->acc_v[0] = d->acc_v[1] = 0.0f;
    }

    fault_inputs_t in = {
        .target = {target[0], target[1]},
        .measured = {d->measured[0], d->measured[1]},
        .out = {out[0], out[1]},
        .since_tick_s = {d->wheel[0].since_tick_s, d->wheel[1].since_tick_s},
        .against = {d->wheel[0].against, d->wheel[1].against},
        .at_limit = {d->wheel[0].at_limit, d->wheel[1].at_limit},
        .raw = cmd->raw,
        .cmd_zero = cmd_zero,
        .gyro_valid = gyro,
        .gyro_z = gyro ? cmd->gyro_z - d->gyro_ref : 0.0f,
        .accel_speed = accel_speed,
    };
    if (fault_monitor_update(&d->mon, &in, dt)) {
        for (int i = 0; i < 2; i++) {
            out[i] = 0.0f;
            wheel_ctrl_reset(&d->wheel[i], count[i]);
        }
    }
}

bool heartbeat_stale(uint32_t now_us, uint32_t beat_us, uint32_t limit_us) {
    // Signed: the beat may be a few microseconds newer than `now_us`.
    return (int32_t)(now_us - beat_us) > (int32_t)limit_us;
}
