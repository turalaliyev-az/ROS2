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

enum { F_NONE, F_MOTOR_DEAD, F_ENC_DEAD, F_MOTOR_SWAP, F_ENC_SWAP, F_DRIVER_ON };
static const char *FAULT_NAME[] = {"none", "STALL", "REVERSE", "OVERSPEED", "ENCODER_GYRO", "CONTROL_TIMEOUT"};

typedef struct {
    const char *name;
    double v, w;            // robot command (drive frame), m/s and rad/s
    double dur;             // command time, then zero
    int fail, fail_wheel;   // failure and which wheel (0 drive left, 1 drive right)
    double fail_at;         // s
    bool gyro;              // IMU available
    double v2_at, v2;       // optional second command (reversal)
    bool abrupt_stop;       // commands drop to zero at once (PC lost: the board's 200 ms timeout)
} scen_t;

typedef struct {
    double fault_t; int code, wheel;
    double max_pwm[2], max_speed[2];   // |PWM|, |m/s| of the real wheel
    double avg_speed[2];               // over the last second of the command
    double clear_t;                    // when the fault cleared (after commands went to zero)
    double travel[2];
    double travel_to_fault[2];         // m each wheel rolled from the failure to the fault
} result_t;

static double slew(double cur, double tgt, double acc, double dec, double dt) {
    bool up = cur * tgt >= 0 && fabs(tgt) > fabs(cur);
    double step = (up ? acc : dec) * dt;
    double d = tgt - cur;
    return cur + (d > step ? step : (d < -step ? -step : d));
}

static result_t run(const scen_t *s, double total) {
    plant_t p[2] = {{450, 215, 0.8, 0.15, 0, 0, true}, {500, 270, 0.8, 0.15, 0, 0, true}};
    drive_t d;
    drive_init(&d, 215.0f, 270.0f);
    result_t r = {.fault_t = -1, .clear_t = -1};
    double out[2] = {0, 0}, v = 0, w = 0, n_avg = 0;
    int32_t frozen[2] = {0, 0};
    double pos_fail[2] = {0, 0};
    bool fail_seen = false;
    for (int ms = 0; ms <= (int)(total * 1000); ms++) {
        double t = ms * 1e-3;
        bool failed = s->fail != F_NONE && t >= s->fail_at;
        if (failed && !fail_seen) {
            fail_seen = true;
            for (int i = 0; i < 2; i++) { pos_fail[i] = p[i].pos; }
        }
        if (ms % 20 == 0) {
            double v_cmd = (t < s->dur) ? ((s->v2_at > 0 && t >= s->v2_at) ? s->v2 : s->v) : 0;
            double w_cmd = (t < s->dur) ? s->w : 0;
            v = (s->abrupt_stop && t >= s->dur) ? 0 : slew(v, v_cmd, 0.5, 1.0, CTRL_DT);
            w = slew(w, w_cmd, 1.0, 1.0, CTRL_DT);
            double vw[2] = {v - w * TRACK / 2, v + w * TRACK / 2};
            drive_cmd_t cmd = {0};
            for (int i = 0; i < 2; i++) { cmd.target[i] = (int16_t)lround(vw[i] / MPT); }
            cmd.gyro_valid = s->gyro;
            cmd.gyro_z = (float)((p[1].v - p[0].v) * MPT / TRACK);
            int32_t cnt[2];
            for (int i = 0; i < 2; i++) {
                cnt[i] = (int32_t)floor(p[i].pos);
                if (failed && i == s->fail_wheel && s->fail == F_ENC_DEAD) { cnt[i] = frozen[i]; }
                else { frozen[i] = cnt[i]; }
                if (failed && i == s->fail_wheel && s->fail == F_ENC_SWAP) { cnt[i] = -cnt[i]; }
            }
            float o[2];
            bool was = d.mon.fault.code != FAULT_NONE;
            drive_cycle(&d, &cmd, cnt[0], cnt[1], (uint64_t)ms * 1000, (float)CTRL_DT, o);
            bool now = d.mon.fault.code != FAULT_NONE;
            if (!was && now && r.fault_t < 0) {
                r.fault_t = t; r.code = d.mon.fault.code; r.wheel = d.mon.fault.wheel;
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
    snprintf(buf, sizeof buf, "%s (wheel %d) %.2f s after failure; failed wheel %.2f m/s max, %.2f m rolled, PWM max %.0f",
             r.fault_t < 0 ? "NONE" : FAULT_NAME[r.code], r.wheel, after, r.max_speed[fw],
             r.travel_to_fault[fw], r.max_pwm[fw]);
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
        expect_fault(&b3, -1, 1.6, 1.5, 0.6);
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
