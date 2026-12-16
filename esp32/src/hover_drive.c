// See hover_drive.h.
#include "hover_drive.h"

#include <math.h>
#include <string.h>

#define LINK_TIMEOUT_US    150000    // no STATE frame this long (they come every 20 ms): not answering
#define ECHO_MAX_BEHIND    6         // commands sent since the one the board last confirmed (120 ms)
#define BOOT_WAIT_S        3.0f      // after power-up the board gets this long before it is a fault
#define SETUP_EVERY_S      0.1f
#define EXTRAPOLATE_US     25000     // odometry frames come every 20 ms
#define ODO_MAX_MM_S       3000      // faster than any wheel here: a jump in the board's counter, not a distance
#define ODO_SLACK_MM       200

#define ACCEL_MM_S2        2000.0f   // the PC asks for <= 800: only a wrong command is held back here
#define DECEL_MM_S2        3000.0f
#define RAW_PER_S          1000.0f

#define STILL_MM_S         20.0f
#define CLEAR_S            0.5f      // commands zero and wheels still this long: a fault may go ...
#define HEALTHY_S          1.0f      // ... if the board has had no error this long (it retries every 0.6 s)
#define ERR_CODE_WAIT_S    0.3f      // the error's number comes 5 times a second, the flag 50 times
#define STALL_MIN_MM_S     60.0f
#define STALL_S            3.0f      // the board itself reports a blocked wheel within 0.7-1.7 s
#define REVERSE_MM_S       100.0f
#define REVERSE_S          0.3f
#define OVER_MM_S          400.0f
#define OVER_S             0.3f
#define ABS_MAX_MM_S       2500.0f
#define ABS_MAX_S          0.1f
#define RUNAWAY_MM_S       300.0f    // told to stop and still this fast for RUNAWAY_S: motors off
#define RUNAWAY_S          0.5f
#define GYRO_DIFF_RAD_S    0.4f
#define GYRO_DIFF_S        0.3f
// The turn rate follows the gyro: unequal tyres, a slipping wheel or a wheel the board turns a little too
// slowly would otherwise bend the way. Each wheel is asked for at most TURN_MAX_MM_S more or less.
#define TURN_KP            0.6f
#define TURN_KI            1.5f      // 1/s
#define TURN_MAX_MM_S      60.0f
#define TURN_SHARE         0.4f      // ... and at most this part of the faster wheel's speed
#define BATT_LOW_S         5.0f
#define BATT_BACK_CV       50        // 0.5 V above the limit before the fault may go

// ==========================================================
// The board's reports
// ==========================================================
// ODOM and STATE come together, ODOM first. The distance is counted when its
// STATE is here too: only STATE tells that the board has just started again,
// and its counter with it.
// The test build drives a board with the original firmware too; that one has no SETUP flag.
static bool old_board(const hover_board_t *b) {
    return HOVER_OLD_BOARD_MM_S > 0 && b->answered && b->version < HL_BOARD_VERSION;
}

static void take_odometry(hover_board_t *b) {
    bool setup = (b->flags & HL_ST_SETUP) != 0 || old_board(b);
    if (b->odo_new) {
        if (setup && b->odo_ok) {
            uint64_t ms = (b->t_odo_new - b->t_odo) / 1000;
            if (ms > 60000) { ms = 60000; }
            int64_t limit = 10 * ((int64_t)ms * ODO_MAX_MM_S / 1000 + ODO_SLACK_MM);   // 0.1 mm
            int64_t dl = (int64_t)b->odo[0] - b->odo_prev[0], dr = (int64_t)b->odo[1] - b->odo_prev[1];
            if (dl > limit || dl < -limit || dr > limit || dr < -limit) {
                if (b->restarts < 65535) { b->restarts++; }
            } else {
                b->total[0] = (int32_t)((uint32_t)b->total[0] + (uint32_t)dl);
                b->total[1] = (int32_t)((uint32_t)b->total[1] + (uint32_t)dr);
            }
        }
        b->odo_prev[0] = b->odo[0];
        b->odo_prev[1] = b->odo[1];
        b->t_odo = b->t_odo_new;
        b->odo_new = false;
    }
    if (!setup && b->odo_ok) {      // it was set up and no longer is: the board has started again
        if (b->restarts < 65535) { b->restarts++; }
        b->answered = false;
        b->version = 0;
    }
    b->odo_ok = setup;
}

void hover_board_frame(hover_board_t *b, const hl_frame_t *f, uint64_t now_us) {
    if (f->len != 8) { return; }
    const uint8_t *d = f->data;
    switch (f->id) {
    case HL_ID_ODOM:
        b->odo[0] = hl_i32(&d[0]);
        b->odo[1] = hl_i32(&d[4]);
        b->t_odo_new = now_us;
        b->odo_new = true;
        break;
    case HL_ID_STATE:
        b->speed[0] = hl_i16(&d[0]);
        b->speed[1] = hl_i16(&d[2]);
        b->battery_cv = hl_u16(&d[4]);
        b->flags = d[6];
        b->seq = d[7];
        b->t_state = now_us;
        take_odometry(b);
        break;
    case HL_ID_INFO:
        b->temp_c10 = hl_i16(&d[0]);
        b->err[0] = d[2];
        b->err[1] = d[3];
        b->bad_frames = hl_u16(&d[4]);
        b->uptime_s = hl_u16(&d[6]);
        break;
    case HL_ID_SETUP_ACK:
        b->version = d[7];
        b->answered = true;
        break;
    default:
        break;
    }
}

void hover_board_position(const hover_board_t *b, uint64_t now_us, int32_t pos[2]) {
    uint64_t age = (b->odo_ok && now_us > b->t_odo) ? now_us - b->t_odo : 0;
    if (age > EXTRAPOLATE_US) { age = EXTRAPOLATE_US; }
    for (int i = 0; i < 2; i++) {
        int32_t ahead = (int32_t)((int64_t)b->speed[i] * 10 * (int64_t)age / 1000000);
        pos[i] = (int32_t)((uint32_t)b->total[i] + (uint32_t)ahead);
    }
}

// ==========================================================
// Faults
// ==========================================================
static int16_t clamp16(float v) { return (int16_t)(v > 32767.0f ? 32767.0f : (v < -32768.0f ? -32768.0f : v)); }

static void trip(hover_drive_t *d, const hover_board_t *b, fault_code_t code, int wheel) {
    if (d->fault.code != FAULT_NONE) { return; }
    d->fault.code = (uint8_t)code;
    d->fault.wheel = (uint8_t)wheel;
    int w = (wheel > 0) ? wheel - 1 : 0;
    d->fault.target = clamp16(d->set[w] * 10.0f);
    d->fault.measured = b ? clamp16((float)b->speed[w] * 10.0f) : 0;
    if (d->fault_count < 65535) { d->fault_count++; }
}

void hover_drive_trip(hover_drive_t *d, fault_code_t code) { trip(d, NULL, code, 0); }

static bool lasts(float *timer, bool on, float dt, float limit) {
    *timer = on ? *timer + dt : 0.0f;
    return *timer >= limit;
}

static bool turn_differs(const hover_cmd_t *cmd, const hover_board_t *b) {
    float wheels = (float)(b->speed[1] - b->speed[0]) / HOVER_TRACK_MM;
    return cmd->gyro_valid && fabsf(cmd->gyro_z - wheels) > GYRO_DIFF_RAD_S;
}

static void check_faults(hover_drive_t *d, const hover_cmd_t *cmd, const hover_board_t *b, float dt) {
    uint8_t errs = b->flags & (HL_ST_ERR_LEFT | HL_ST_ERR_RIGHT);
    if (b->flags & HL_ST_HOT) { trip(d, b, FAULT_BOARD_HOT, 0); }
    if (errs) {
        // The other wheel is being stopped by the board already.
        d->err_s += dt;
        for (int i = 0; i < 2; i++) {
            if (!(errs & (HL_ST_ERR_LEFT << i))) { continue; }
            if (b->err[i] == 0 && d->err_s < ERR_CODE_WAIT_S) { continue; }
            trip(d, b, b->err[i] == HL_ERR_BLOCKED ? FAULT_STALL : FAULT_WHEEL_SENSOR, i + 1);
        }
    } else {
        d->err_s = 0.0f;
    }
    if (lasts(&d->low_s, b->battery_cv < HOVER_BATT_LOW_CV, dt, BATT_LOW_S)) { trip(d, b, FAULT_BATTERY_LOW, 0); }

    for (int i = 0; i < 2; i++) {
        float v = (float)b->speed[i], s = d->set[i];
        bool speed_mode = !cmd->raw && !errs;
        if (lasts(&d->stall_s[i], speed_mode && fabsf(s) >= STALL_MIN_MM_S && fabsf(v) < STILL_MM_S, dt, STALL_S)) {
            trip(d, b, FAULT_STALL, i + 1);
        }
        if (lasts(&d->reverse_s[i], speed_mode && fabsf(s) > REVERSE_MM_S && fabsf(v) > REVERSE_MM_S && s * v < 0.0f,
                  dt, REVERSE_S)) {
            trip(d, b, FAULT_REVERSE, i + 1);
        }
        bool over = speed_mode && s * v >= 0.0f && fabsf(v) > fabsf(s) + OVER_MM_S;
        // Beyond every speed the robot has: sooner, and in calibration mode too.
        float step = fabsf(v) > ABS_MAX_MM_S ? dt * (OVER_S / ABS_MAX_S) : dt;
        if (lasts(&d->over_s[i], over || fabsf(v) > ABS_MAX_MM_S, step, OVER_S)) {
            trip(d, b, FAULT_OVERSPEED, i + 1);
        }
    }
    if (lasts(&d->mismatch_s, !cmd->raw && turn_differs(cmd, b), dt, GYRO_DIFF_S)) { trip(d, b, FAULT_TURN_MISMATCH, 0); }
}

static void clear_timers(hover_drive_t *d) {
    d->err_s = d->low_s = d->mismatch_s = 0.0f;
    for (int i = 0; i < 2; i++) { d->stall_s[i] = d->reverse_s[i] = d->over_s[i] = 0.0f; }
}

// mm/s to add to the right wheel and to take from the left one
static float turn_correction(hover_drive_t *d, const hover_cmd_t *cmd, const hover_board_t *b, bool on, float dt) {
    float fast = fmaxf(fabsf(d->set[0]), fabsf(d->set[1]));
    if (!on || !cmd->gyro_valid || fast < 1.0f) { d->turn_i = 0.0f; return 0.0f; }   // standing: no drift of the gyro may turn it
    if (fabsf((float)b->speed[0]) < STILL_MM_S && fabsf((float)b->speed[1]) < STILL_MM_S) { d->turn_i = 0.0f; return 0.0f; }   // not under way yet
    float err = (d->set[1] - d->set[0]) / HOVER_TRACK_MM - cmd->gyro_z;
    float limit = fminf(TURN_MAX_MM_S, TURN_SHARE * fast), half = HOVER_TRACK_MM / 2.0f;
    float i = d->turn_i + err * dt, c = half * (TURN_KP * err + TURN_KI * i);
    if (fabsf(c) > limit) { c = c > 0.0f ? limit : -limit; } else { d->turn_i = i; }  // at the limit nothing is saved up
    return c;
}

// ==========================================================
// One control cycle
// ==========================================================
static float toward(float v, float to, float up, float down) {
    // `up` limits gaining speed, `down` losing it; through zero the wheel loses it first.
    if (v * to < 0.0f) { to = 0.0f; }
    float step = fabsf(to) > fabsf(v) ? up : down;
    if (to > v + step) { return v + step; }
    if (to < v - step) { return v - step; }
    return to;
}

static int16_t limit16(int32_t v, int32_t lim) { return (int16_t)(v > lim ? lim : (v < -lim ? -lim : v)); }

void hover_drive_cycle(hover_drive_t *d, const hover_cmd_t *cmd, const hover_board_t *b, uint64_t now_us,
                       float dt, hover_out_t *out) {
    bool fresh = b->t_state != 0 && now_us - b->t_state < LINK_TIMEOUT_US;
    bool old = old_board(b);
    bool setup = fresh && ((b->flags & HL_ST_SETUP) != 0 || old) && b->answered;
    bool echo = (uint8_t)(d->seq - b->seq) <= ECHO_MAX_BEHIND;
    bool was_ready = d->ready;
    d->ready = setup && echo && (b->version >= HL_BOARD_VERSION || old);

    // SETUP goes out until the board says it has it (also when it started again).
    out->send_setup = false;
    d->setup_s += dt;
    if (fresh && !setup && d->setup_s >= SETUP_EVERY_S) {
        d->setup_s = 0.0f;
        out->send_setup = true;
    }

    float v[2] = {fresh ? (float)b->speed[0] : 0.0f, fresh ? (float)b->speed[1] : 0.0f};
    bool still = fabsf(v[0]) < STILL_MM_S && fabsf(v[1]) < STILL_MM_S;
    bool zero = cmd->raw ? (cmd->pwm[0] == 0 && cmd->pwm[1] == 0) : (cmd->target[0] == 0 && cmd->target[1] == 0);

    // ---- faults
    if (d->ready) {
        d->not_ready_s = 0.0f;
        if (d->fault.code == FAULT_NONE) { check_faults(d, cmd, b, dt); }
    } else {
        d->not_ready_s += dt;
        fault_code_t why = (fresh && b->answered && b->version < HL_BOARD_VERSION) ? FAULT_BOARD_OLD : FAULT_BOARD_SILENT;
        if (was_ready || d->not_ready_s >= BOOT_WAIT_S) { trip(d, b, why, 0); }
    }
    bool errors = (b->flags & (HL_ST_ERR_LEFT | HL_ST_ERR_RIGHT | HL_ST_HOT)) != 0;
    bool healthy = lasts(&d->healthy_s, d->ready && !errors && !turn_differs(cmd, b), dt, HEALTHY_S);
    bool idle = lasts(&d->idle_s, zero && still, dt, CLEAR_S);
    if (d->fault.code != FAULT_NONE) {
        clear_timers(d);
        bool battery = d->fault.code != FAULT_BATTERY_LOW || b->battery_cv >= HOVER_BATT_LOW_CV + BATT_BACK_CV;
        if (idle && healthy && battery) {
            memset(&d->fault, 0, sizeof(d->fault));
            d->off = false;
        }
    }

    // ---- what the wheels are asked for
    bool stop = !d->ready || errors || d->fault.code != FAULT_NONE;
    bool raw = cmd->raw && !stop && !old;
    if ((d->ready && !was_ready) || (d->was_raw && !raw)) {
        // The board is (back) with us: whatever the wheels do now is where the command starts from.
        d->set[0] = v[0];
        d->set[1] = v[1];
    }
    for (int i = 0; i < 2; i++) {
        float tgt = (stop || raw) ? 0.0f : (float)limit16(cmd->target[i], old ? HOVER_OLD_BOARD_MM_S * 10 : HOVER_MAX_TPS) / 10.0f;
        // Also while the board does not answer: it may still hear us, and then this is a smooth stop.
        d->set[i] = toward(d->set[i], tgt, ACCEL_MM_S2 * dt, DECEL_MM_S2 * dt);
        float r = raw ? (float)limit16(cmd->pwm[i], HOVER_MAX_RAW) : 0.0f;
        d->raw_set[i] = raw ? toward(d->raw_set[i], r, RAW_PER_S * dt, RAW_PER_S * dt) : 0.0f;
    }
    d->was_raw = raw;

    // Told to stop, the set speed at 0 and still rolling fast: the speed control
    // does not work. Motors off is all that is left.
    bool runaway = d->fault.code != FAULT_NONE && d->ready && d->set[0] == 0.0f && d->set[1] == 0.0f &&
                   (fabsf(v[0]) > RUNAWAY_MM_S || fabsf(v[1]) > RUNAWAY_MM_S);
    if (lasts(&d->runaway_s, runaway, dt, RUNAWAY_S)) { d->off = true; }

    d->seq++;
    out->seq = d->seq;
    out->mode = d->off ? HL_MODE_OFF : (raw ? HL_MODE_VOLTAGE : HL_MODE_SPEED);
    const float *s = raw ? d->raw_set : d->set;
    // A board that has just started gets 0 with its SETUP: if the wheels roll, it slows them down from there.
    bool none = d->off || (fresh && !setup);
    float c = turn_correction(d, cmd, b, !none && !raw && !stop, dt);
    out->left = none ? 0 : (int16_t)lroundf(s[0] - c);
    out->right = none ? 0 : (int16_t)lroundf(s[1] + c);
    if (old) {      // the test build's limit holds for what is sent, too
        out->left = limit16(out->left, HOVER_OLD_BOARD_MM_S);
        out->right = limit16(out->right, HOVER_OLD_BOARD_MM_S);
    }
}
