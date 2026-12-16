// Unit tests of the ESP32's side: frames (hover_link.c) and the drive logic (hover_drive.c) against
// reports made up here. The same logic against the board's real code: sim.c.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hover_drive.h"
#include "hover_link.h"

static int bad, checks;
#define CHECK(c) do { checks++; if (!(c)) { bad++; printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)

static void put(uint8_t *p, uint32_t v, int n) { for (int i = 0; i < n; i++) { p[i] = (uint8_t)(v >> (8 * i)); } }

// ---------------- frames
static void test_frames(void) {
    CHECK(hl_crc8((const uint8_t *)"123456789", 9) == 0xF4);      // the CRC-8 (poly 0x07) check value
    uint8_t f[HL_MAX_FRAME];
    CHECK(hl_build_drive(f, 2, -300, 1389, 7, 15) == 12);
    CHECK(f[0] == 0xA5 && f[1] == 0xC1 && f[2] == 0x87 && f[3] == 2 && f[4] == 0 && f[5] == 0xD4 && f[6] == 0xFE && f[7] == 0x6D && f[8] == 0x05 && f[9] == 7 && f[10] == 15);
    hl_parser_t p = {0}; hl_frame_t r; int got = 0;
    for (int i = 0; i < 12; i++) { hl_push(&p, f[i]); while (hl_next(&p, &r)) { got++; } }
    CHECK(got == 1 && r.id == HL_ID_DRIVE && r.len == 8 && hl_i16(&r.data[2]) == -300 && hl_i16(&r.data[4]) == 1389 && p.n == 0);
    CHECK(hl_build_setup(f, 70000, 2) == 12 && hl_i32(&f[3]) == 70000 && f[7] == 2);

    // Any byte lost or changed costs that frame only, never the next one.
    for (int kind = 0; kind < 2; kind++) {
        for (int at = 0; at < 12; at++) {
            uint8_t s[40]; int n = 0;
            for (int k = 0; k < 3; k++) { n += hl_build_drive(&s[n], 2, 0x0A5, -23131, (uint8_t)(0xA5 + k), 15); }
            if (kind) { s[12 + at] ^= 0x10; } else { memmove(&s[12 + at], &s[13 + at], (size_t)(n - 13 - at)); n--; }
            hl_parser_t q = {0}; int ok = 0;
            for (int i = 0; i < n; i++) { hl_push(&q, s[i]); while (hl_next(&q, &r)) { ok++; CHECK(r.id == HL_ID_DRIVE && hl_i16(r.data + 2) == 0x0A5); } }
            CHECK(ok == 2);
        }
    }
    // Noise never overruns the buffer, and a frame after it is found.
    srand(1); hl_parser_t q = {0}; int wrong = 0;
    for (int i = 0; i < 2000000; i++) { hl_push(&q, (uint8_t)(rand() >> 7)); while (hl_next(&q, &r)) { wrong++; CHECK(r.len <= 8); } CHECK(q.n < HL_MAX_FRAME); if (bad) { break; } }
    for (int i = 0; i < 12; i++) { hl_push(&q, 0); while (hl_next(&q, &r)) {} }
    hl_build_drive(f, 1, 1, 2, 3, 4); got = 0;
    for (int i = 0; i < 12; i++) { hl_push(&q, f[i]); while (hl_next(&q, &r)) { got += r.id == HL_ID_DRIVE; } }
    CHECK(got == 1);
}

// ---------------- a made-up board
typedef struct {
    hover_board_t b; hover_drive_t d; hover_cmd_t c; hover_out_t o;
    uint64_t t; float v[2]; double odo[2]; uint8_t flags, err[2], version; uint16_t batt; float follow;
    int silent, deaf; uint8_t seq; int setups, restart_info;
} rig_t;

static void send(rig_t *r, uint16_t id, const uint8_t d[8]) {
    hl_frame_t f = {.id = id, .len = 8}; memcpy(f.data, d, 8);
    if (!r->silent) { hover_board_frame(&r->b, &f, r->t); }
}
static void cycle(rig_t *r) {
    uint8_t d[8] = {0};
    for (int i = 0; i < 2; i++) { r->odo[i] += r->v[i] * 0.2; }       // mm/s for 20 ms -> 0.1 mm
    put(d, (uint32_t)(int32_t)lround(r->odo[0]), 4); put(d + 4, (uint32_t)(int32_t)lround(r->odo[1]), 4); send(r, HL_ID_ODOM, d);
    put(d, (uint32_t)(int32_t)lroundf(r->v[0]), 2); put(d + 2, (uint32_t)(int32_t)lroundf(r->v[1]), 2); put(d + 4, r->batt, 2); d[6] = r->flags; d[7] = r->seq; send(r, HL_ID_STATE, d);
    if (++r->restart_info % 10 == 0) { memset(d, 0, 8); put(d, 300, 2); d[2] = r->err[0]; d[3] = r->err[1]; send(r, HL_ID_INFO, d); }
    r->t += 10000;
    hover_drive_cycle(&r->d, &r->c, &r->b, r->t, 0.02f, &r->o);
    r->t += 10000;
    if (!r->deaf) {
        r->seq = r->o.seq;
        if (r->o.send_setup) { r->setups++; memset(d, 0, 8); d[7] = r->version; send(r, HL_ID_SETUP_ACK, d); if (r->version >= 2) { r->flags |= HL_ST_SETUP; } }
        if (r->flags & HL_ST_SETUP) { r->v[0] += r->follow * ((float)r->o.left - r->v[0]); r->v[1] += r->follow * ((float)r->o.right - r->v[1]); }
    }
}
static void run(rig_t *r, float s) { for (int i = 0; i < (int)(s / 0.02f + 0.5f); i++) { cycle(r); } }
static void speed(rig_t *r, float mm_s) { r->c.target[0] = r->c.target[1] = (int16_t)(mm_s * 10); }
static rig_t *fresh(void) {
    static rig_t r; memset(&r, 0, sizeof(r)); r.t = 1000000; r.version = 2; r.batt = 2500; r.follow = 0.5f; r.c.gyro_valid = true;
    run(&r, 0.5f); CHECK(r.d.ready && r.d.fault.code == 0); return &r;
}
static rig_t *driving(float mm_s) { rig_t *r = fresh(); speed(r, mm_s); run(r, 2.0f); CHECK(fabsf(r->v[0] - mm_s) < 2 && r->d.fault.code == 0); return r; }
static void clears(rig_t *r) { speed(r, 0); run(r, 2.0f); CHECK(r->d.fault.code == 0); speed(r, 200); run(r, 1.0f); CHECK(fabsf(r->v[0] - 200) < 2); }

static void test_drive(void) {
    rig_t *r = fresh(); CHECK(r->setups == 1 && r->o.mode == HL_MODE_SPEED && r->o.left == 0);

    // Acceleration limits: 2 m/s2 up, 3 m/s2 down, through zero without a step.
    speed(r, 1000); float prev = 0, up = 0, down = 0;
    for (int i = 0; i < 50; i++) { cycle(r); up = fmaxf(up, r->o.left - prev); prev = r->o.left; }
    CHECK(prev == 1000 && up <= 41); speed(r, -500);
    for (int i = 0; i < 60; i++) { cycle(r); down = fmaxf(down, prev - r->o.left); prev = r->o.left; }
    CHECK(prev == -500 && down <= 61 && r->d.fault.code == 0);
    r->c.target[0] = 32767; r->c.target[1] = -32768; r->c.gyro_valid = false; run(r, 4.0f); CHECK(r->o.left == 2000 && r->o.right == -2000);

    r = driving(500); r->silent = 1; run(r, 0.12f); CHECK(r->d.fault.code == 0); run(r, 0.08f); CHECK(r->d.fault.code == FAULT_BOARD_SILENT && r->o.left < 500);
    run(r, 3.0f); CHECK(r->d.fault.code == FAULT_BOARD_SILENT && r->o.left == 0); r->silent = 0; run(r, 2.0f); CHECK(r->d.fault.code == FAULT_BOARD_SILENT); clears(r);   // not while a speed is commanded

    r = driving(500); r->deaf = 1; run(r, 0.4f); CHECK(r->d.fault.code == FAULT_BOARD_SILENT);      // it reports but does not hear us
    r = driving(500); r->flags |= HL_ST_ERR_RIGHT; cycle(r); CHECK(r->o.right < 500 && r->o.left < 500);
    r->err[1] = HL_ERR_BLOCKED; run(r, 0.3f); CHECK(r->d.fault.code == FAULT_STALL && r->d.fault.wheel == 2); run(r, 1.0f); CHECK(r->d.fault.code == FAULT_STALL && r->o.left == 0);
    r->flags &= (uint8_t)~HL_ST_ERR_RIGHT; r->err[1] = 0; clears(r);
    r = driving(500); r->flags |= HL_ST_ERR_LEFT; r->err[0] = HL_ERR_HALL_LOW; run(r, 0.4f); CHECK(r->d.fault.code == FAULT_WHEEL_SENSOR && r->d.fault.wheel == 1);
    r = driving(500); r->flags |= HL_ST_HOT; cycle(r); CHECK(r->d.fault.code == FAULT_BOARD_HOT);
    r = driving(500); r->batt = HOVER_BATT_LOW_CV - 10; run(r, 4.5f); CHECK(r->d.fault.code == 0); r->batt = 2500; run(r, 0.1f); r->batt = 1800; run(r, 5.5f); CHECK(r->d.fault.code == FAULT_BATTERY_LOW);
    speed(r, 0); run(r, 3.0f); CHECK(r->d.fault.code == FAULT_BATTERY_LOW); r->batt = HOVER_BATT_LOW_CV + 60; clears(r);

    r = driving(500); r->follow = 0; r->v[1] = 0; r->c.gyro_z = (float)-500 / HOVER_TRACK_MM; run(r, 3.3f); CHECK(r->d.fault.code == FAULT_STALL && r->d.fault.wheel == 2);
    r = driving(500); r->follow = 0; r->v[0] = r->v[1] = -300; run(r, 0.5f); CHECK(r->d.fault.code == FAULT_REVERSE);
    r = driving(100); r->follow = 0; r->v[0] = r->v[1] = 700; run(r, 0.4f); CHECK(r->d.fault.code == FAULT_OVERSPEED && r->o.mode == HL_MODE_SPEED);
    run(r, 1.0f); CHECK(r->o.mode == HL_MODE_OFF); r->v[0] = r->v[1] = 0; r->follow = 0.5f; clears(r); CHECK(r->o.mode == HL_MODE_SPEED);   // would not stop: motors off
    r = driving(500); r->c.gyro_z = 0.6f; run(r, 0.5f); CHECK(r->d.fault.code == FAULT_TURN_MISMATCH); speed(r, 0); run(r, 3.0f); CHECK(r->d.fault.code == FAULT_TURN_MISMATCH); r->c.gyro_z = 0; clears(r);
    r = driving(500); r->c.gyro_valid = false; r->c.gyro_z = 9; run(r, 1.0f); CHECK(r->d.fault.code == 0);
    r = driving(500); hover_drive_trip(&r->d, FAULT_CONTROL_TIMEOUT); cycle(r); CHECK(r->d.fault.code == FAULT_CONTROL_TIMEOUT && r->o.left < 500); clears(r); CHECK(r->d.fault_count == 1);

    // Calibration mode: little voltage, no speed checks, back to speeds without a step.
    r = fresh(); r->follow = 0; r->c.raw = true; r->c.pwm[0] = 900; r->c.pwm[1] = -100; run(r, 1.0f); CHECK(r->o.mode == HL_MODE_VOLTAGE && r->o.left == 300 && r->o.right == -100 && r->d.fault.code == 0);
    r->v[0] = r->v[1] = 400; cycle(r); r->c.raw = false; memset(r->c.pwm, 0, sizeof(r->c.pwm)); cycle(r); CHECK(r->o.mode == HL_MODE_SPEED && r->o.left > 300 && r->o.left <= 400);

    // No board at all, or the firmware it came with.
    static rig_t n; memset(&n, 0, sizeof(n)); n.t = 1000000; n.silent = 1; run(&n, 2.5f); CHECK(n.d.fault.code == 0); run(&n, 1.0f); CHECK(n.d.fault.code == FAULT_BOARD_SILENT && n.setups == 0);
    memset(&n, 0, sizeof(n)); n.t = 1000000; n.version = 0; n.batt = 2500; speed(&n, 500); run(&n, 4.0f); CHECK(n.d.fault.code == FAULT_BOARD_OLD && !n.d.ready);
}

// ---------------- odometry
static void test_odometry(void) {
    rig_t *r = driving(1000); int32_t p0 = r->b.total[0]; run(r, 5.0f); CHECK(abs(r->b.total[0] - p0 - 50000) < 300);
    // The report is up to 20 ms old: the way rolled since is added, 25 ms at most.
    int32_t q[2]; hover_board_position(&r->b, r->b.t_odo + 10000, q); CHECK(q[0] - r->b.total[0] == 100); hover_board_position(&r->b, r->b.t_odo + 900000, q); CHECK(q[0] - r->b.total[0] == 250);
    hover_board_position(&r->b, r->b.t_odo - 5, q); CHECK(q[0] == r->b.total[0]);
    // Not heard for a while: the way rolled meanwhile is counted.
    p0 = r->b.total[0]; r->silent = 1; float keep = r->follow; r->follow = 0; run(r, 1.0f); r->silent = 0; cycle(r); CHECK(abs(r->b.total[0] - p0 - 10200) < 300 && r->b.restarts == 0);
    // The board started again: its counter is back at 0, ours goes on.
    r->follow = keep; p0 = r->b.total[0]; r->odo[0] = r->odo[1] = 0; r->flags = 0; r->v[0] = r->v[1] = 0; int s = r->setups; run(r, 1.0f);
    CHECK(r->b.restarts == 1 && r->setups == s + 1 && abs(r->b.total[0] - p0) < 300 && r->d.fault.code == FAULT_BOARD_SILENT); clears(r);
    // A counter that jumps is not a distance.
    r = fresh(); p0 = r->b.total[0]; r->odo[0] += 900000; run(r, 0.1f); CHECK(r->b.total[0] == p0 && r->b.restarts == 1); r->odo[0] += 100; run(r, 0.1f); CHECK(r->b.total[0] == p0 + 100);
    // Round the end of 32 bits.
    r = fresh(); r->b.total[0] = 2147483600; r->odo[0] += 100; cycle(r); CHECK(r->b.total[0] == (int32_t)(2147483600u + 100u));
    hl_frame_t f = {.id = HL_ID_STATE, .len = 3}; hover_board_t before = r->b; hover_board_frame(&r->b, &f, 1); CHECK(memcmp(&before, &r->b, sizeof(before)) == 0);
}

int main(void) {
    test_frames();
    test_drive();
    test_odometry();
    printf("%d checks, %d failed\n", checks, bad);
    return bad != 0;
}
