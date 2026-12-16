// Host tests for src/drive_ctrl.c: the firmware's own speed loop and fault
// monitor, driven against a friction model of the two wheels and against
// injected hardware failures. Build and run: test_host/run.sh
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/drive_ctrl.h"

#define MPT     0.00296   // m per tick
#define TRACK   0.5443
#define CTRL_DT 0.02

// Wheel on the ground: stuck until |PWM| beats static friction, then rolling
// friction k0 plus slope * speed, first-order with time constant tau.
// Measured 2026-11-24 (drive frame): left = robot right wheel breaks away at
// ~450, rolls at ~220 at 0.1 m/s; right = robot left wheel ~500 and ~300.
typedef struct { double stat, k0, slope, tau, v, pos; bool stuck; } plant_t;

// Deterministic noise in [-1, 1] (vibration on the accelerometer).
static uint32_t rng = 12345;
static double noise(void) {
    rng = rng * 1664525u + 1013904223u;
    return (double)(rng >> 8) / (double)(1u << 23) - 1.0;
}

static void plant_step(plant_t *p, double drive, double dt) {
    if (p->stuck) {
        if (fabs(drive) <= p->stat) { p->v = 0; return; }
        p->stuck = false;
        p->v = (drive > 0 ? 1 : -1) * 1.0;
    }
    double s = p->v > 0 ? 1 : -1;
    double acc = (drive - s * p->k0 - p->slope * p->v) / (p->slope * p->tau);
    double nv = p->v + acc * dt;
    if (nv * p->v <= 0) { p->v = 0; p->stuck = true; } else { p->v = nv; }
    p->pos += p->v * dt;
}

enum { F_NONE, F_MOTOR_DEAD, F_ENC_DEAD, F_MOTOR_SWAP, F_ENC_SWAP, F_DRIVER_ON, F_BOTH_ENC_DEAD };
static const char *FAULT_NAME[] = {"none", "STALL", "REVERSE", "OVERSPEED", "ENCODER_GYRO", "CONTROL_TIMEOUT",
                                   "ENCODER_ACCEL"};

typedef struct {
    const char *name;
    double v, w;            // robot command (drive frame), m/s and rad/s
    double dur;             // command time, then zero
    int fail, fail_wheel;   // failure and which wheel (0 drive left, 1 drive right)
    double fail_at;         // s
    bool gyro;              // IMU available
    double v2_at, v2;       // optional second command (reversal)
    bool abrupt_stop;       // commands drop to zero at once (PC lost: the board's 200 ms timeout)
    // Load (0 = the empty robot as measured): static and rolling friction per
    // wheel, time constant (a heavier robot responds slower).
    double stat[2], k0[2], tau;
    double unload_at;       // the load comes off at this time (s)
    double cycle, on_s;     // stop and go: command on for on_s of every cycle s
    double corrupt_at;      // a corrupted command frame: corrupt_tps on both wheels from this time ...
    double corrupt_s;       // ... for this long (the next good frame comes 50 ms later)
    int corrupt_tps;
    double gyro_bias;       // rad/s added to the gyro (a bias calibrated while moving)
    bool no_accel;          // the gyro answers, the accelerometer doesn't
    double accel_noise;     // m/s^2 peak vibration (default 0.3)
    double gyro_noise;      // rad/s peak vibration on the gyro (default 0.02)
} scen_t;

typedef struct {
    double fault_t; int code, wheel;
    double max_pwm[2], max_speed[2];   // |PWM|, |m/s| of the real wheel
    double avg_speed[2];               // over the last second of the command
    double clear_t;                    // when the fault cleared (after commands went to zero)
    double travel[2];
    double travel_to_fault[2];         // m each wheel rolled from the failure to the fault
    int starts;                        // stop and go: how long each start took (both wheels rolling)
    double start_delay[8];
    double fault_pwm;
    double yaw_fault, yaw_max;         // body turn (deg) at the fault, and the most it reached
} result_t;

static double slew(double cur, double tgt, double acc, double dec, double dt) {
    bool up = cur * tgt >= 0 && fabs(tgt) > fabs(cur);
    double step = (up ? acc : dec) * dt;
    double d = tgt - cur;
    return cur + (d > step ? step : (d < -step ? -step : d));
}

static result_t run(const scen_t *s, double total) {
    const plant_t empty[2] = {{450, 215, 0.8, 0.15, 0, 0, true}, {500, 270, 0.8, 0.15, 0, 0, true}};
    plant_t p[2] = {empty[0], empty[1]};
    for (int i = 0; i < 2; i++) {
        if (s->stat[i] > 0) { p[i].stat = s->stat[i]; p[i].k0 = s->k0[i]; }
        if (s->tau > 0) { p[i].tau = s->tau; }
    }
    bool cmd_on_prev = false, waiting_start = false;
    double start_t = 0, start_pos[2] = {0, 0};
    drive_t d;
    drive_init(&d, 215.0f, 270.0f);
    result_t r = {.fault_t = -1, .clear_t = -1};
    double out[2] = {0, 0}, v = 0, w = 0, n_avg = 0;
    int32_t frozen[2] = {0, 0};
    double pos_fail[2] = {0, 0};
    double v_body_prev = 0, yaw = 0;
    rng = 12345;
    // As on the robot: it stands powered for a while before the first command
    // (the IMU's rest reference is taken then).
    const uint64_t PRE_US = 1000000;
    for (uint64_t us = 0; us < PRE_US; us += 20000) {
        drive_cmd_t idle = {.gyro_valid = s->gyro, .gyro_z = (float)s->gyro_bias,
                            .accel_valid = s->gyro && !s->no_accel};
        idle.accel[0] = (float)(0.10 + 0.3 * noise());
        idle.accel[1] = (float)(-0.05 + 0.3 * noise());
        float o[2];
        drive_cycle(&d, &idle, 0, 0, us, (float)CTRL_DT, o);
    }
    bool fail_seen = false;
    for (int ms = 0; ms <= (int)(total * 1000); ms++) {
        double t = ms * 1e-3;
        bool failed = s->fail != F_NONE && t >= s->fail_at;
        if (failed && !fail_seen) {
            fail_seen = true;
            for (int i = 0; i < 2; i++) { pos_fail[i] = p[i].pos; }
        }
        if (s->unload_at > 0 && ms == (int)(s->unload_at * 1000)) {
            for (int i = 0; i < 2; i++) { p[i].stat = empty[i].stat; p[i].k0 = empty[i].k0; p[i].tau = empty[i].tau; }
        }
        if (ms % 20 == 0) {
            bool cmd_on = t < s->dur && (s->cycle <= 0 || fmod(t, s->cycle) < s->on_s);
            if (cmd_on && !cmd_on_prev) {
                waiting_start = true; start_t = t;
                for (int i = 0; i < 2; i++) { start_pos[i] = p[i].pos; }
            }
            cmd_on_prev = cmd_on;
            if (waiting_start && fabs(p[0].pos - start_pos[0]) > 2 && fabs(p[1].pos - start_pos[1]) > 2) {
                waiting_start = false;
                if (r.starts < 8) { r.start_delay[r.starts++] = t - start_t; }
            }
            double v_cmd = cmd_on ? ((s->v2_at > 0 && t >= s->v2_at) ? s->v2 : s->v) : 0;
            double w_cmd = cmd_on ? s->w : 0;
            v = (s->abrupt_stop && t >= s->dur) ? 0 : slew(v, v_cmd, 0.5, 1.0, CTRL_DT);
            w = slew(w, w_cmd, 1.0, 1.0, CTRL_DT);
            double vw[2] = {v - w * TRACK / 2, v + w * TRACK / 2};
            drive_cmd_t cmd = {0};
            for (int i = 0; i < 2; i++) { cmd.target[i] = (int16_t)lround(vw[i] / MPT); }
            if (s->corrupt_s > 0 && t >= s->corrupt_at && t < s->corrupt_at + s->corrupt_s) {
                cmd.target[0] = cmd.target[1] = (int16_t)s->corrupt_tps;
            }
            cmd.gyro_valid = s->gyro;
            double gvib = s->gyro_noise > 0 ? s->gyro_noise : 0.02;
            cmd.gyro_z = (float)((p[1].v - p[0].v) * MPT / TRACK + s->gyro_bias + gvib * noise());
            // Accelerometer, the IMU's x along the drive's forward: the body's
            // acceleration and centripetal term, a mounting tilt, vibration,
            // and the tilt the body takes while the motors strain against
            // static friction (~0.5 deg).
            double v_body = (p[0].v + p[1].v) / 2 * MPT, w_body = (p[1].v - p[0].v) * MPT / TRACK;
            double a_fwd = (v_body - v_body_prev) / CTRL_DT, a_lat = v_body * w_body;
            v_body_prev = v_body;
            double vib = s->accel_noise > 0 ? s->accel_noise : 0.3;
            bool strain = (fabs(out[0]) > 450 && p[0].stuck) || (fabs(out[1]) > 450 && p[1].stuck);
            cmd.accel_valid = s->gyro && !s->no_accel;
            cmd.accel[0] = (float)(0.10 + a_fwd + (strain ? 0.09 : 0.0) + vib * noise());
            cmd.accel[1] = (float)(-0.05 + a_lat + vib * noise());
            int32_t cnt[2];
            for (int i = 0; i < 2; i++) {
                cnt[i] = (int32_t)floor(p[i].pos);
                bool dead = (s->fail == F_ENC_DEAD && i == s->fail_wheel) || s->fail == F_BOTH_ENC_DEAD;
                if (failed && dead) { cnt[i] = frozen[i]; }
                else { frozen[i] = cnt[i]; }
                if (failed && i == s->fail_wheel && s->fail == F_ENC_SWAP) { cnt[i] = -cnt[i]; }
            }
            float o[2];
            bool was = d.mon.fault.code != FAULT_NONE;
            drive_cycle(&d, &cmd, cnt[0], cnt[1], PRE_US + (uint64_t)ms * 1000, (float)CTRL_DT, o);
            bool now = d.mon.fault.code != FAULT_NONE;
            if (!was && now && r.fault_t < 0) {
                r.fault_t = t; r.code = d.mon.fault.code; r.wheel = d.mon.fault.wheel;
                r.fault_pwm = d.mon.fault.pwm;
                r.yaw_fault = yaw * 57.29578;
                for (int i = 0; i < 2; i++) { r.travel_to_fault[i] = fabs(p[i].pos - pos_fail[i]) * MPT; }
            }
            if (was && !now && r.clear_t < 0) { r.clear_t = t; }
            for (int i = 0; i < 2; i++) {
                out[i] = o[i];
                if (fabs(o[i]) > r.max_pwm[i]) { r.max_pwm[i] = fabs(o[i]); }
            }
        }
        for (int i = 0; i < 2; i++) {
            double drive = out[i];
            if (failed && i == s->fail_wheel) {
                if (s->fail == F_MOTOR_DEAD) { drive = 0; }
                if (s->fail == F_MOTOR_SWAP) { drive = -drive; }
                if (s->fail == F_DRIVER_ON) { drive = MAX_PWM_LIMIT; }
            }
            plant_step(&p[i], drive, 1e-3);
            if (i == 1) {
                yaw += (p[1].v - p[0].v) * MPT / TRACK * 1e-3;
                if (fabs(yaw) * 57.29578 > r.yaw_max) { r.yaw_max = fabs(yaw) * 57.29578; }
            }
            double sp = fabs(p[i].v * MPT);
            if (sp > r.max_speed[i]) { r.max_speed[i] = sp; }
            if (t > s->dur - 1.0 && t < s->dur) { r.avg_speed[i] += p[i].v * MPT; }
        }
        if (t > s->dur - 1.0 && t < s->dur) { n_avg += 1; }
    }
    for (int i = 0; i < 2; i++) {
        if (n_avg > 0) { r.avg_speed[i] /= n_avg; }
        r.travel[i] = p[i].pos * MPT;
    }
    return r;
}

static int failures = 0;

static void check(bool ok, const char *name, const char *what) {
    printf("  %s  %-44s %s\n", ok ? "PASS" : "FAIL", name, what);
    if (!ok) { failures++; }
}

static void expect_clean(const scen_t *s, double min_ratio) {
    result_t r = run(s, s->dur + 2.0);
    char buf[200];
    double want = fabs(s->v) + fabs(s->w) * TRACK / 2;
    double got = fmax(fabs(r.avg_speed[0]), fabs(r.avg_speed[1]));
    snprintf(buf, sizeof buf, "fault %s, speed %.3f m/s (want %.3f), PWM max %.0f/%.0f",
             r.fault_t < 0 ? "none" : FAULT_NAME[r.code], got, want, r.max_pwm[0], r.max_pwm[1]);
    check(r.fault_t < 0 && got > min_ratio * want, s->name, buf);
}

static void expect_fault(const scen_t *s, int code, double within_s, double max_wheel_mps,
                         double max_travel_m) {
    result_t r = run(s, s->dur + 3.0);
    char buf[260];
    double after = r.fault_t - s->fail_at;
    int fw = s->fail_wheel;
    snprintf(buf, sizeof buf, "%s (wheel %d) %.2f s after failure; failed wheel %.2f m/s max, %.2f m rolled, "
             "PWM max %.0f, body %.0f deg max",
             r.fault_t < 0 ? "NONE" : FAULT_NAME[r.code], r.wheel, after, r.max_speed[fw],
             r.travel_to_fault[fw], r.max_pwm[fw], r.yaw_max);
    bool ok = r.fault_t >= 0 && (code < 0 || r.code == code) && after <= within_s
              && r.max_speed[fw] <= max_wheel_mps && r.travel_to_fault[fw] <= max_travel_m;
    check(ok, s->name, buf);
}

int main(void) {
    printf("Normal driving: no fault, speed reached\n");
    double speeds[] = {0.1, 0.2, 0.3, 0.5, 1.0, 1.39};
    for (int k = 0; k < 6; k++) {
        char *name = malloc(64);
        snprintf(name, 64, "straight %.2f m/s", speeds[k]);
        scen_t s = {.name = name, .v = speeds[k], .dur = 8.0, .gyro = true};
        expect_clean(&s, 0.6);
        snprintf(name = malloc(64), 64, "reverse %.2f m/s", speeds[k]);
        scen_t b = {.name = name, .v = -speeds[k], .dur = 8.0, .gyro = true};
        expect_clean(&b, 0.6);
    }
    scen_t noimu = {.name = "straight 0.3 m/s without IMU", .v = 0.3, .dur = 8.0};
    expect_clean(&noimu, 0.6);
    scen_t noimu2 = {.name = "straight 1.39 m/s without IMU", .v = 1.39, .dur = 8.0};
    expect_clean(&noimu2, 0.6);
    scen_t noimu3 = {.name = "spin 1.0 rad/s without IMU", .w = 1.0, .dur = 5.0};
    expect_clean(&noimu3, 0.6);
    scen_t spin1 = {.name = "spin in place 0.6 rad/s", .w = 0.6, .dur = 5.0, .gyro = true};
    expect_clean(&spin1, 0.6);
    scen_t spin2 = {.name = "spin in place -1.0 rad/s", .w = -1.0, .dur = 5.0, .gyro = true};
    expect_clean(&spin2, 0.6);
    scen_t arc = {.name = "arc 0.3 m/s + 0.5 rad/s", .v = 0.3, .w = 0.5, .dur = 6.0, .gyro = true};
    expect_clean(&arc, 0.6);
    scen_t stop = {.name = "PC lost at 1.39 m/s (targets drop to zero)", .v = 1.39, .dur = 6.0,
                   .abrupt_stop = true, .gyro = true};
    expect_clean(&stop, 0.6);
    scen_t stop2 = {.name = "PC lost at 0.5 m/s while turning", .v = 0.5, .w = 0.5, .dur = 6.0,
                    .abrupt_stop = true, .gyro = true};
    expect_clean(&stop2, 0.6);
    scen_t rev = {.name = "forward 0.5 then backward 0.5 m/s", .v = 0.5, .v2_at = 3.0, .v2 = -0.5,
                  .dur = 7.0, .gyro = true};
    expect_clean(&rev, 0.6);

    printf("Failures: caught by the board itself\n");
    for (int wh = 0; wh < 2; wh++) {
        char *n;
        // Today's problem: the motor gets no power. The wheel doesn't move, so
        // the only harm is a robot that doesn't do what it's told: STALL.
        snprintf(n = malloc(80), 80, "motor without power, wheel %d", wh);
        scen_t a = {.name = n, .v = 0.3, .dur = 6.0, .fail = F_MOTOR_DEAD, .fail_wheel = wh, .gyro = true};
        expect_fault(&a, FAULT_STALL, 1.7, 0.0, 0.0);
        snprintf(n = malloc(80), 80, "motor loses power while driving, wheel %d", wh);
        scen_t a2 = {.name = n, .v = 0.3, .dur = 6.0, .fail = F_MOTOR_DEAD, .fail_wheel = wh, .fail_at = 3.0,
                     .gyro = true};
        expect_fault(&a2, FAULT_STALL, 1.8, 0.4, 0.2);
        // Dead encoder: the loop thinks the wheel is stuck and pushes. The gyro
        // sees the body turn; the push is capped meanwhile.
        snprintf(n = malloc(80), 80, "encoder dead while driving, wheel %d", wh);
        scen_t b = {.name = n, .v = 0.3, .dur = 6.0, .fail = F_ENC_DEAD, .fail_wheel = wh, .fail_at = 3.0,
                    .gyro = true};
        expect_fault(&b, FAULT_ENCODER_GYRO, 0.8, 1.5, 0.5);
        snprintf(n = malloc(80), 80, "encoder dead, no IMU, wheel %d", wh);
        scen_t b2 = {.name = n, .v = 0.3, .dur = 6.0, .fail = F_ENC_DEAD, .fail_wheel = wh, .fail_at = 3.0};
        expect_fault(&b2, FAULT_STALL, 1.6, 1.6, 1.2);
        snprintf(n = malloc(80), 80, "encoder dead from start, wheel %d", wh);
        scen_t b3 = {.name = n, .v = 0.3, .dur = 6.0, .fail = F_ENC_DEAD, .fail_wheel = wh, .gyro = true};
        expect_fault(&b3, -1, 1.6, 2.0, 0.6);
        // Swapped wires (re-plugging): the loop would push the wheel ever
        // faster the wrong way.
        snprintf(n = malloc(80), 80, "motor wires swapped, wheel %d", wh);
        scen_t c = {.name = n, .v = 0.3, .dur = 6.0, .fail = F_MOTOR_SWAP, .fail_wheel = wh, .gyro = true};
        expect_fault(&c, FAULT_REVERSE, 1.0, 1.0, 0.10);
        snprintf(n = malloc(80), 80, "encoder A/B swapped, wheel %d", wh);
        scen_t c2 = {.name = n, .v = 0.3, .dur = 6.0, .fail = F_ENC_SWAP, .fail_wheel = wh, .gyro = true};
        expect_fault(&c2, FAULT_REVERSE, 1.0, 1.0, 0.10);
        // A driver that drives by itself, robot standing still.
        snprintf(n = malloc(80), 80, "driver stuck on, robot idle, wheel %d", wh);
        scen_t e = {.name = n, .v = 0.0, .dur = 4.0, .fail = F_DRIVER_ON, .fail_wheel = wh, .fail_at = 1.0,
                    .gyro = true};
        expect_fault(&e, FAULT_OVERSPEED, 1.2, 10.0, 10.0);
    }

    printf("Load on the robot (v6.1): push until it moves, learn, adapt\n");
    // Loaded: breaking away takes 750/800 instead of 450/500, rolling 330/380, slower response.
    {
        scen_t s = {.name = "loaded, 0.1 m/s from rest", .v = 0.1, .dur = 8.0, .gyro = true,
                    .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3};
        result_t r = run(&s, 10.0);
        char buf[200];
        double top = fmax(r.max_speed[0], r.max_speed[1]);
        snprintf(buf, sizeof buf, "fault %s, started in %.2f s, speed %.3f/%.3f m/s, top %.2f m/s, PWM max %.0f/%.0f",
                 r.fault_t < 0 ? "none" : FAULT_NAME[r.code], r.starts ? r.start_delay[0] : -1,
                 r.avg_speed[0], r.avg_speed[1], top, r.max_pwm[0], r.max_pwm[1]);
        check(r.fault_t < 0 && r.starts == 1 && r.start_delay[0] < 1.5 && fabs(r.avg_speed[1]) > 0.06
              && top < 0.35, s.name, buf);
    }
    {
        scen_t s = {.name = "loaded, 0.3 m/s from rest", .v = 0.3, .dur = 8.0, .gyro = true,
                    .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3};
        result_t r = run(&s, 10.0);
        char buf[200];
        double top = fmax(r.max_speed[0], r.max_speed[1]);
        snprintf(buf, sizeof buf, "fault %s, started in %.2f s, speed %.3f/%.3f m/s, top %.2f m/s",
                 r.fault_t < 0 ? "none" : FAULT_NAME[r.code], r.starts ? r.start_delay[0] : -1,
                 r.avg_speed[0], r.avg_speed[1], top);
        check(r.fault_t < 0 && r.starts == 1 && fabs(r.avg_speed[1]) > 0.18 && top < 0.6, s.name, buf);
    }
    {
        scen_t s = {.name = "loaded, stop and go: learns to start", .v = 0.1, .dur = 20.0, .cycle = 5.0,
                    .on_s = 3.0, .gyro = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3};
        result_t r = run(&s, 21.0);
        char buf[200];
        snprintf(buf, sizeof buf, "fault %s, starts %.2f %.2f %.2f %.2f s, top %.2f m/s",
                 r.fault_t < 0 ? "none" : FAULT_NAME[r.code], r.start_delay[0], r.start_delay[1],
                 r.start_delay[2], r.start_delay[3], fmax(r.max_speed[0], r.max_speed[1]));
        // v6.4: the push goes at break-away (it was 0.28 m/s with the fade).
        check(r.fault_t < 0 && r.starts == 4 && r.start_delay[3] < 0.55
              && fmax(r.max_speed[0], r.max_speed[1]) < 0.25, s.name, buf);
    }
    {
        scen_t s = {.name = "learned with load, then load taken off", .v = 0.1, .dur = 20.0, .cycle = 5.0,
                    .on_s = 3.0, .unload_at = 9.0, .gyro = true, .stat = {750, 800}, .k0 = {330, 380},
                    .tau = 0.3};
        result_t r = run(&s, 21.0);
        char buf[200];
        snprintf(buf, sizeof buf, "fault %s, starts %.2f %.2f %.2f %.2f s, top %.2f m/s",
                 r.fault_t < 0 ? "none" : FAULT_NAME[r.code], r.start_delay[0], r.start_delay[1],
                 r.start_delay[2], r.start_delay[3], fmax(r.max_speed[0], r.max_speed[1]));
        check(r.fault_t < 0 && r.starts == 4 && fmax(r.max_speed[0], r.max_speed[1]) < 0.35, s.name, buf);
    }
    {
        scen_t s = {.name = "heavy rolling friction (load adapts)", .v = 0.1, .dur = 12.0, .gyro = true,
                    .stat = {700, 750}, .k0 = {450, 500}, .tau = 0.3};
        result_t r = run(&s, 14.0);
        char buf[200];
        snprintf(buf, sizeof buf, "fault %s, speed %.3f/%.3f m/s over the last second",
                 r.fault_t < 0 ? "none" : FAULT_NAME[r.code], r.avg_speed[0], r.avg_speed[1]);
        check(r.fault_t < 0 && fabs(r.avg_speed[0]) > 0.07 && fabs(r.avg_speed[1]) > 0.07, s.name, buf);
    }
    {
        scen_t s = {.name = "overloaded: needs more than allowed", .v = 0.1, .dur = 6.0, .gyro = true,
                    .stat = {700, 1000}, .k0 = {330, 450}, .tau = 0.3};
        result_t r = run(&s, 8.0);
        char buf[200];
        snprintf(buf, sizeof buf, "%s (wheel %d) at %.2f s, PWM at the fault %.0f",
                 r.fault_t < 0 ? "NONE" : FAULT_NAME[r.code], r.wheel, r.fault_t, r.fault_pwm);
        check(r.code == FAULT_STALL && r.wheel == 2 && r.fault_t < 2.2 && r.fault_pwm >= 849, s.name, buf);
    }
    {
        scen_t s = {.name = "overloaded, no IMU: lower limit", .v = 0.1, .dur = 6.0,
                    .stat = {700, 1000}, .k0 = {330, 450}, .tau = 0.3};
        result_t r = run(&s, 8.0);
        char buf[200];
        snprintf(buf, sizeof buf, "%s (wheel %d) at %.2f s, PWM at the fault %.0f",
                 r.fault_t < 0 ? "NONE" : FAULT_NAME[r.code], r.wheel, r.fault_t, r.fault_pwm);
        check(r.code == FAULT_STALL && r.fault_t < 2.2 && r.fault_pwm >= 649 && r.fault_pwm < 651, s.name, buf);
    }
    {
        // v6.3 silent-encoder rule: while one wheel waits to break away the
        // other turns the body; the encoders explain that turn, no fault.
        scen_t cases[] = {
            {.name = "loaded spin 0.5 rad/s, stop and go", .w = 0.5, .dur = 20.0, .cycle = 5.0, .on_s = 3.0,
             .gyro = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3},
            {.name = "loaded spin -0.3 rad/s, stop and go", .w = -0.3, .dur = 20.0, .cycle = 5.0, .on_s = 3.0,
             .gyro = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3},
            {.name = "loaded arc 0.1 m/s + 0.3 rad/s, stop and go", .v = 0.1, .w = 0.3, .dur = 20.0,
             .cycle = 5.0, .on_s = 3.0, .gyro = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3},
            {.name = "uneven load: one wheel breaks away late", .v = 0.1, .dur = 20.0, .cycle = 5.0,
             .on_s = 3.0, .gyro = true, .stat = {450, 820}, .k0 = {215, 380}, .tau = 0.3},
            {.name = "loaded backward, stop and go, noisy gyro", .v = -0.1, .dur = 20.0, .cycle = 5.0,
             .on_s = 3.0, .gyro = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3,
             .gyro_noise = 0.08},
            {.name = "gyro offset 0.03 rad/s, loaded stop and go", .v = 0.1, .dur = 20.0, .cycle = 5.0,
             .on_s = 3.0, .gyro = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3,
             .gyro_bias = 0.03},
        };
        for (size_t k = 0; k < sizeof cases / sizeof cases[0]; k++) {
            result_t r = run(&cases[k], 21.0);
            char buf[200];
            snprintf(buf, sizeof buf, "fault %s, starts %d, top %.2f m/s",
                     r.fault_t < 0 ? "none" : FAULT_NAME[r.code], r.starts,
                     fmax(r.max_speed[0], r.max_speed[1]));
            check(r.fault_t < 0 && r.starts == 4, cases[k].name, buf);
        }
    }

    printf("Review 2026-11-25 (v6.2): common-mode and slow-command failures, corrupted frames\n");
    {
        scen_t s = {.name = "both encoders dead while driving", .v = 0.3, .dur = 6.0, .fail = F_BOTH_ENC_DEAD,
                    .fail_at = 3.0, .gyro = true};
        // The model's motors speed up far quicker than the robot: the distance counts.
        expect_fault(&s, FAULT_ENCODER_ACCEL, 0.5, 1.0, 0.2);
    }
    {
        scen_t s = {.name = "both encoders dead from start", .v = 0.3, .dur = 6.0, .fail = F_BOTH_ENC_DEAD,
                    .gyro = true};
        expect_fault(&s, FAULT_ENCODER_ACCEL, 1.5, 0.5, 0.15);
    }
    {
        // v6.3: the gyro sees the body turn as the two silent wheels drift apart.
        scen_t s = {.name = "both encoders dead, no accelerometer", .v = 0.3, .dur = 6.0,
                    .fail = F_BOTH_ENC_DEAD, .gyro = true, .no_accel = true};
        expect_fault(&s, -1, 1.5, 1.7, 0.9);
    }
    {
        scen_t s = {.name = "loaded start, strong vibration: no false fault", .v = 0.1, .dur = 8.0,
                    .gyro = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3, .accel_noise = 0.8};
        expect_clean(&s, 0.6);
    }
    {
        scen_t s = {.name = "loaded, no accelerometer: 650 is the limit", .v = 0.1, .dur = 6.0, .gyro = true,
                    .no_accel = true, .stat = {750, 800}, .k0 = {330, 380}, .tau = 0.3};
        result_t r = run(&s, 8.0);
        char buf[160];
        snprintf(buf, sizeof buf, "%s at %.2f s, PWM at the fault %.0f",
                 r.fault_t < 0 ? "NONE" : FAULT_NAME[r.code], r.fault_t, r.fault_pwm);
        check(r.code == FAULT_STALL && r.fault_pwm < 651, s.name, buf);
    }
    // 2026-11-25 ground test, firmware 6.2: robot-right wheel's encoder gave
    // no tick, 0.1 m/s with load; the push spun that wheel up and the robot
    // turned 27 deg before ENCODER_GYRO (0.94 s), 56 deg until it stood.
    for (int wh = 0; wh < 2; wh++) {
        for (int loaded = 0; loaded < 2; loaded++) {
            char *n = malloc(96);
            snprintf(n, 96, "encoder dead, 0.1 m/s%s, wheel %d", loaded ? " loaded" : "", wh);
            scen_t s = {.name = n, .v = 0.1, .dur = 6.0, .fail = F_ENC_DEAD, .fail_wheel = wh, .gyro = true};
            if (loaded) {
                s.stat[0] = 750; s.stat[1] = 800; s.k0[0] = 330; s.k0[1] = 380; s.tau = 0.3;
            }
            result_t r = run(&s, 9.0);
            char buf[200];
            snprintf(buf, sizeof buf, "%s (wheel %d) at %.2f s, wheel %.2f m/s max, %.3f m rolled, "
                     "body %.1f deg at the fault, %.1f deg max",
                     r.fault_t < 0 ? "NONE" : FAULT_NAME[r.code], r.wheel, r.fault_t, r.max_speed[wh],
                     r.travel_to_fault[wh], r.yaw_fault, r.yaw_max);
            check(r.code == FAULT_ENCODER_GYRO && r.travel_to_fault[wh] < 0.06 && r.yaw_max < 8.0,
                  s.name, buf);
        }
    }
    for (int g = 0; g < 2; g++) {
        char *n = malloc(80);
        snprintf(n, 80, "slow turn 0.05 rad/s, encoder dead, %s", g ? "IMU" : "no IMU");
        scen_t s = {.name = n, .w = 0.05, .dur = 8.0, .fail = F_ENC_DEAD, .fail_wheel = 1, .gyro = g};
        expect_fault(&s, -1, 3.0, 2.0, 1.5);
    }
    {
        scen_t s = {.name = "corrupted frame: 1000 ticks/s for 50 ms", .v = 0.1, .dur = 6.0, .gyro = true,
                    .corrupt_at = 3.0, .corrupt_s = 0.05, .corrupt_tps = 1000};
        result_t r = run(&s, 8.0);
        char buf[160];
        double top = fmax(r.max_speed[0], r.max_speed[1]);
        snprintf(buf, sizeof buf, "fault %s, top speed %.2f m/s (commanded 0.10)",
                 r.fault_t < 0 ? "none" : FAULT_NAME[r.code], top);
        check(top < 0.25, s.name, buf);
    }
    {
        scen_t s = {.name = "gyro bias 0.3 rad/s, straight 0.5 m/s", .v = 0.5, .dur = 8.0, .gyro = true,
                    .gyro_bias = 0.3};
        expect_clean(&s, 0.6);
    }

    printf("Board watchdog and fault record\n");
    {
        bool ok = !heartbeat_stale(1000, 1000, 100000) && !heartbeat_stale(150000, 100000, 100000)
                  && heartbeat_stale(200001, 100000, 100000);
        check(ok, "heartbeat: fresh, at the limit, stale", "");
        // The loop wrote its beat on the other core after the timer read the time.
        check(!heartbeat_stale(5000000, 5000004, 100000), "heartbeat a few us newer: not stale", "");
        // 32-bit microseconds wrap every 71.6 minutes.
        check(!heartbeat_stale(20000u, 4294957296u, 100000), "heartbeat across the 32-bit wrap", "");
        check(heartbeat_stale(150000u, 4294957296u, 100000), "stale across the wrap", "");
    }
    {
        fault_monitor_t m;
        memset(&m, 0, sizeof m);
        fault_inputs_t in = {.target = {100, 100}, .since_tick_s = {2.0f, 0.0f}, .at_limit = {true, false}};
        for (int i = 0; i < 40 && m.fault.code == FAULT_NONE; i++) { fault_monitor_update(&m, &in, 0.02f); }
        bool stall = m.fault.code == FAULT_STALL && m.count == 1;
        fault_monitor_trip(&m, FAULT_CONTROL_TIMEOUT);
        bool replaced = m.fault.code == FAULT_CONTROL_TIMEOUT && m.count == 2;
        fault_monitor_trip(&m, FAULT_CONTROL_TIMEOUT);
        check(stall && replaced && m.count == 2 && fault_disables_drivers(m.fault.code),
              "control timeout replaces a latched stall, once", "");
    }

    printf("Fault latch\n");
    {
        scen_t s = {.name = "latched while commanded, clears after stop", .v = 0.3, .dur = 5.0,
                    .fail = F_MOTOR_DEAD, .fail_wheel = 1, .gyro = true};
        result_t r = run(&s, 8.0);
        char buf[160];
        snprintf(buf, sizeof buf, "fault at %.2f s, cleared at %.2f s (commands zero from 5.0 s + slew)",
                 r.fault_t, r.clear_t);
        check(r.fault_t > 0 && r.fault_t < 5.0 && r.clear_t > 5.4 && r.clear_t < 6.5, s.name, buf);
        snprintf(buf, sizeof buf, "healthy wheel travelled %.2f m (stopped at the fault)", r.travel[0]);
        check(r.travel[0] < 0.6, "no drive while the fault is latched", buf);
    }

    printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "ALL PASSED", failures);
    return failures ? 1 : 0;
}
