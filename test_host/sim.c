// The whole drive on the PC: the hoverboard board's own code (board/: motor.c, BLDC_controller.c,
// link_f103.c, unmodified for the test) turns two modelled hub motors under a modelled robot, and the
// ESP32's own code (esp32/src/hover_link.c, hover_drive.c) drives it through the bytes of the UART.
//
// The model's numbers are assumptions (30 kg robot, friction, inertia); the motor's no-load speed is the
// one of the bench log (357..375 rpm at 24 V). It proves the logic, not the real robot's distances.
#define _GNU_SOURCE
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include "regs.h"
#include "board.h"
#include "esc_config.h"
#include "esc.h"
#include "hover_link.h"
#include "hover_drive.h"

extern volatile dbg_t dbg0, dbg1;
void USART2_IRQHandler(void);
crash_t crash_rec; uint8_t crash_boot; volatile uint32_t ms_tick;
uint16_t stack_free_bytes(void) { return 9999; }
void motors_off(void) { TIM1->BDTR &= ~(1u << 15); TIM8->BDTR &= ~(1u << 15); }

// ---------------- the board's memory (objcopy renamed its sections): put back for a restart
#define SEC(n) extern char __start_##n[], __stop_##n[];
SEC(boarddata) SEC(boardbss) SEC(boarddbg)
static char *image;
static size_t sec_n(int i) { return i == 0 ? (size_t)(__stop_boarddata - __start_boarddata) : i == 1 ? (size_t)(__stop_boardbss - __start_boardbss) : (size_t)(__stop_boarddbg - __start_boarddbg); }
static char *sec_p(int i) { return i == 0 ? __start_boarddata : i == 1 ? __start_boardbss : __start_boarddbg; }
static void mem_save(void) { image = malloc(sec_n(0) + sec_n(1) + sec_n(2)); char *o = image; for (int i = 0; i < 3; i++) { memcpy(o, sec_p(i), sec_n(i)); o += sec_n(i); } }
static void mem_restore(void) { const char *o = image; for (int i = 0; i < 3; i++) { memcpy(sec_p(i), o, sec_n(i)); o += sec_n(i); } }

// ---------------- motors and robot
#define USR REG(0x40004400u)
#define UDR REG(0x40004404u)
#define UCR REG(0x4000440Cu)
static const double DT = 62.5e-6, PP = 15, TAU = 6.283185307179586;
static const double Ke = 0.36, L = 0.35e-3; static double R = 0.17;   // R: winding, MOSFETs, wires and battery
static double VB = 24.0, RW = 0.0825, MASS = 30, INERTIA = 1.2, FR = 0.25, FS = 0.40, COG = 0.08, VISC = 0.01;
static const double HALF = 0.261, JW = 0.012, HOFF = 1.5707963267948966;
static double th[2], v[2], cur[2][3], idc[2];       // wheel angle (motor sense), robot-forward speed m/s
static double pos_x[2], heading, slip;              // way rolled (robot sense) m, rad; slip: gyro error for a test
static int locked[2], hall_off[2], gyro_off; static double big[2] = {1, 1};   // big: a wheel larger than the ESP32 believes
static double push;                                  // outside force on the robot, N (a slope, a hand)
static double sgn(int k) { return k ? -1.0 : 1.0; } // the right wheel is mirrored

static void halls(void) {
  static const int code[6] = {1, 3, 2, 6, 4, 5};
  for (int k = 0; k < 2; k++) {
    double e = fmod(th[k] * PP, TAU); if (e < 0) e += TAU;
    int c = hall_off[k] ? 7 : code[(int)(e / (TAU / 6)) % 6] ^ 7;      // cable off: pull-ups
    if (k == 0) GPIOB->IDR = (uint32_t)c << 5; else GPIOC->IDR = (uint32_t)c << 10;
  }
}
static double wheel_torque(int k, double h) {
  TIM_t *t = k ? TIM1 : TIM8;
  int on = (t->BDTR >> 15) & 1;
  double d[3] = {t->CCR1 / 2000.0, t->CCR2 / 2000.0, t->CCR3 / 2000.0}, n = (d[0] + d[1] + d[2]) / 3;
  double w = v[k] * sgn(k) / (RW * big[k]), el = th[k] * PP + HOFF, T = 0; idc[k] = 0;
  for (int p = 0; p < 3; p++) {
    double sh = sin(el - p * TAU / 3);
    if (on) cur[k][p] += ((d[p] - n) * VB - Ke * w * sh - R * cur[k][p]) / L * h; else cur[k][p] = 0;
    T += Ke * cur[k][p] * sh; idc[k] += d[p] * cur[k][p];
  }
  return T + COG * sin(th[k] * 270) - VISC * w;
}
static void physics(void) {
  const double h = DT / 4, a = MASS / 4 + INERTIA / (4 * HALF * HALF) + JW / (RW * RW), c = MASS / 4 - INERTIA / (4 * HALF * HALF);
  const double det = a * a - c * c, ia = a / det, ic = -c / det;       // both wheels push one body
  for (int s = 0; s < 4; s++) {
    double f[2], fr[2], u[2];
    for (int k = 0; k < 2; k++) { f[k] = wheel_torque(k, h) * sgn(k) / RW + push / 2; fr[k] = (locked[k] ? 1e6 : fabs(v[k]) < 1e-4 ? FS : FR) / RW * h; }
    u[0] = v[0] + h * (ia * f[0] + ic * f[1]); u[1] = v[1] + h * (ic * f[0] + ia * f[1]);
    double im[2] = {0, 0};
    for (int it = 0; it < 4; it++) for (int k = 0; k < 2; k++) {        // dry friction as a bounded impulse
      double j = fmax(-fr[k], fmin(fr[k], im[k] - u[k] / ia)), dj = j - im[k]; im[k] = j;
      u[k] += ia * dj; u[!k] += ic * dj;
    }
    for (int k = 0; k < 2; k++) { v[k] = u[k]; th[k] += v[k] * sgn(k) / (RW * big[k]) * h; pos_x[k] += v[k] * h; }
    heading += (v[1] - v[0]) / (2 * HALF) * h;
  }
}

// ---------------- the UART between them
static int cut_to_board, cut_to_esp; static double noise;               // noise: chance of a damaged byte
static unsigned rnd = 12345; static double rnd01(void) { rnd = rnd * 1103515245u + 12345u; return ((rnd >> 8) & 0xFFFFFF) / 16777216.0; }
static hl_parser_t esp_parser; static hover_board_t brd; static hover_drive_t drv; static hover_cmd_t cmd;
static long ticks; static int esp_on = 1, board_on = 1;
static uint64_t now_us(void) { return 5000000u + (uint64_t)ticks * 1000u; }
static void to_board(const uint8_t *b, int n) {
  for (int i = 0; i < n && !cut_to_board && board_on; i++) { uint8_t x = b[i]; if (noise > 0 && rnd01() < noise) x ^= (uint8_t)(1u << (int)(rnd01() * 8)); USR = 1u << 5; UDR = x; USART2_IRQHandler(); }
}
static void from_board(void) {
  hl_frame_t f;
  for (int g = 0; g < 600 && (UCR & 0x80u); g++) {
    UDR = 0xFFFFu; USR = 0x80u; USART2_IRQHandler();
    if (UDR == 0xFFFFu || cut_to_esp || !esp_on) continue;
    uint8_t x = (uint8_t)UDR; if (noise > 0 && rnd01() < noise) x ^= (uint8_t)(1u << (int)(rnd01() * 8));
    hl_push(&esp_parser, x);
    while (hl_next(&esp_parser, &f)) hover_board_frame(&brd, &f, now_us());
  }
}
static hover_out_t out;
static void esp_cycle(void) {                                            // what control_task does
  cmd.gyro_valid = !gyro_off;
  cmd.gyro_z = (float)((v[1] - v[0]) / (2 * HALF) + slip);
  hover_drive_cycle(&drv, &cmd, &brd, now_us(), 0.02f, &out);
  uint8_t f[HL_MAX_FRAME];
  if (out.send_setup) to_board(f, hl_build_setup(f, HOVER_CIRC_01MM, HOVER_SETUP_FLAGS));
  to_board(f, hl_build_drive(f, out.mode, out.left, out.right, out.seq, HOVER_TTL_10MS));
}
static double goal[2], pc[2]; static const double PC_ACC = 0.8;          // the PC: m/s, its own ramp
static void (*hook)(void);
static void step_1ms(void) {
  for (int i = 0; i < 16; i++) {
    halls();
    if (board_on) {
      uint16_t dc0 = (uint16_t)fmax(0, fmin(4095, 2000 - idc[0] * 50)), dc1 = (uint16_t)fmax(0, fmin(4095, 2000 - idc[1] * 50));
      motor_isr0(2000, dc0, (uint16_t)(VB * 37)); motor_isr1(2000, dc1, (uint16_t)(VB * 37));
    }
    physics();
  }
  ms_tick++; ticks++;
  if (board_on) { link_poll(); link_1ms(); motor_1ms0(); motor_1ms1(); from_board(); }
  if (esp_on && ticks % 20 == 7) {
    for (int k = 0; k < 2; k++) {
      double d = goal[k] - pc[k], s = PC_ACC * 0.02; pc[k] += fmax(-s, fmin(s, d));
      if (drv.fault.code) pc[k] = 0;                                     // motor_bridge zeroes its command on a fault
      cmd.target[k] = cmd.raw ? 0 : (int16_t)lround(pc[k] * 10000);
    }
    esp_cycle();
  }
  if (hook) hook();
}
static void run(int ms) { for (int i = 0; i < ms; i++) step_1ms(); }
static void go(double l, double r) { goal[0] = l; goal[1] = r; }
static void PC_now(double l, double r) { go(l, r); pc[0] = l; pc[1] = r; }   // without the PC's ramp
static int try_kp, try_ki;                                               // gains to try instead of the board's own
static void board_boot(void) {
  mem_restore(); motor_init0(); motor_init1(); link_init();
  if (try_kp) { dbg0.spd_kp = dbg1.spd_kp = try_kp; dbg0.spd_ki = dbg1.spd_ki = try_ki; }
}
static void esp_boot(void) { memset(&brd, 0, sizeof brd); memset(&drv, 0, sizeof drv); memset(&esp_parser, 0, sizeof esp_parser); pc[0] = pc[1] = 0; }

// ---------------- checks
static int bad; static const char *name;
#define CHECK(c, ...) do { if (!(c)) { bad++; printf("  FAILED (%s, line %d): ", name, __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)
static double vmax_dec;                                                  // hardest braking over 20 ms, m/s2
static void watch_dec(void) {
  static double last[20]; static long n; double m = fabs(v[0] + v[1]) / 2;
  if (n >= 20) vmax_dec = fmax(vmax_dec, (last[n % 20] - m) / 0.02);
  last[n++ % 20] = m;
}
static double vmin, swing;                                               // after a stop from forward driving: fastest backwards m/s, way back m
// rolls until both wheels stand; returns the way of the robot's centre, m
static double until_still(int max_ms, double *t) {
  double x = (pos_x[0] + pos_x[1]) / 2, far = x; int i = 0, st = 0; vmin = 0;
  for (; i < max_ms && st < 100; i++) { step_1ms(); vmin = fmin(vmin, (v[0] + v[1]) / 2); far = fmax(far, (pos_x[0] + pos_x[1]) / 2); st = (fabs(v[0]) < 0.01 && fabs(v[1]) < 0.01) ? st + 1 : 0; }
  if (t) *t = (i - st) / 1000.0;
  swing = far - (pos_x[0] + pos_x[1]) / 2;
  return (pos_x[0] + pos_x[1]) / 2 - x;
}
static void cruise(double s) { go(s, s); run(4000); CHECK(drv.fault.code == 0 && fabs(v[0] - s) < 0.06 && fabs(v[1] - s) < 0.06, "cruise: fault %d, %.3f %.3f m/s", drv.fault.code, v[0], v[1]); }
// after a fault: nothing moves while it is there, it goes once the commands are zero, then the robot drives again
static void drives_again(void) {
  go(0, 0); run(2500); CHECK(drv.fault.code == 0, "fault %d did not go", drv.fault.code);
  go(0.3, 0.3); run(2000); CHECK(fabs(v[0] - 0.3) < 0.06 && fabs(v[1] - 0.3) < 0.06, "does not drive again: %.3f %.3f, fault %d", v[0], v[1], drv.fault.code);
  go(0, 0); run(1500); CHECK(fabs(v[0]) < 0.01 && fabs(v[1]) < 0.01, "does not stop: %.3f %.3f", v[0], v[1]);
}

int main(int argc, char **argv) {
  setvbuf(stdout, NULL, _IOLBF, 0);
  struct { uintptr_t a; size_t n; } map[] = {{0x08000000, 0x40000}, {0x40000000, 0x30000}, {0xE000E000, 0x1000}};
  for (int i = 0; i < 3; i++) if (mmap((void *)map[i].a, map[i].n, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) != (void *)map[i].a) { perror("mmap"); return 2; }
  memset((void *)0x0803E000, 0xFF, 0x2000);
  name = argc > 1 ? argv[1] : "start"; double arg = argc > 2 ? atof(argv[2]) : 0;
  if (getenv("FR")) FR = atof(getenv("FR"));                                  // rolling friction and breakaway, Nm per wheel
  if (getenv("FS")) FS = atof(getenv("FS"));  if (getenv("RES")) R = atof(getenv("RES"));
  if (getenv("GAINS")) sscanf(getenv("GAINS"), "%d,%d", &try_kp, &try_ki);
  if (getenv("MASS")) { MASS = atof(getenv("MASS")); INERTIA = MASS * 0.04; }
  mem_save(); th[0] = 0.01; th[1] = 0.013;
  board_boot(); run(100); esp_boot(); run(400);
#define IS(s) (!strcmp(name, s))

  if (IS("trace")) {                                                     // for a look at one run: t, true speeds, reported speeds
    double sec = argc > 4 ? atof(argv[4]) : 5; run(3000); PC_now(arg, argc > 3 ? atof(argv[3]) : arg);
    for (int i = 0; i < sec * 1000 + 800; i++) { if (i == (int)(sec * 1000)) PC_now(0, 0); if (i % 20 == 0) printf("%.2f %.1f %.1f %d %d %.1f %.1f %.4f\n", i / 1000.0, v[0] * 1000, v[1] * 1000, brd.speed[0], brd.speed[1], pos_x[0] * 1000, pos_x[1] * 1000, heading); step_1ms(); }
    return 0;
  }
#if HOVER_OLD_BOARD_MM_S > 0
  if (IS("old_slow")) {                                                  // test build: the original firmware, slowly
    run(3000); CHECK(drv.ready && drv.fault.code == 0, "not ready, fault %d", drv.fault.code);
    go(arg, arg); run(3000); double xa = pos_x[0], xb = pos_x[1], lo = 9, hi = -9; int32_t a = brd.total[0], b = brd.total[1];
    for (int i = 0; i < 5000; i++) { step_1ms(); lo = fmin(lo, v[0]); hi = fmax(hi, v[0]); }
    double e0 = (brd.total[0] - a) / 10.0 - (pos_x[0] - xa) * 1000, e1 = (brd.total[1] - b) / 10.0 - (pos_x[1] - xb) * 1000;
    printf("original board firmware, asked %.2f m/s: %.3f %.3f (%.3f to %.3f), odometry off by %.1f %.1f mm; ", arg, (pos_x[0] - xa) / 5, (pos_x[1] - xb) / 5, lo, hi, e0, e1);
    CHECK(fabs(v[0]) < 0.13 && drv.fault.code == 0, "%.3f m/s, fault %d", v[0], drv.fault.code);
    go(0, 0); double t, d = until_still(8000, &t); printf("stop: %.3f m, %.2f s; ", d, t); run(1000);
    go(arg, arg); run(3000); cut_to_board = 1; d = until_still(60000, &t); printf("wire off: %.2f m, %.1f s, fault %d\n", d, t, drv.fault.code);
    CHECK(drv.fault.code == FAULT_BOARD_SILENT || drv.fault.code != 0, "no fault"); return bad != 0;
  }
#endif
  if (IS("old_board")) {                                                 // the firmware as it came: never driven
    run(3000); go(0.3, 0.3); run(3000);
    CHECK(drv.fault.code == FAULT_BOARD_OLD && fabs(v[0]) < 0.005, "fault %d, v %.3f", drv.fault.code, v[0]);
    printf("board with the original firmware: fault %d, the robot stands\n", drv.fault.code); return bad != 0;
  }
  CHECK(drv.ready && drv.fault.code == 0 && brd.version == 2, "not ready after the start: fault %d version %d flags %02x", drv.fault.code, brd.version, brd.flags);

  if (IS("start")) printf("ready after power-up, no fault, battery %.2f V\n", brd.battery_cv / 100.0);
  else if (IS("speed")) {
    go(arg, arg); run(4000); double xa = pos_x[0], xb = pos_x[1]; int32_t a = brd.total[0], b = brd.total[1]; double lo = 9, hi = -9;
    for (int i = 0; i < 8000; i++) { step_1ms(); lo = fmin(lo, v[0]); hi = fmax(hi, v[0]); }
    double m0 = (pos_x[0] - xa) / 8, m1 = (pos_x[1] - xb) / 8, e0 = (brd.total[0] - a) / 10.0 - (pos_x[0] - xa) * 1000, e1 = (brd.total[1] - b) / 10.0 - (pos_x[1] - xb) * 1000;
    printf("asked %.3f m/s: left %.4f right %.4f (between %.3f and %.3f), odometry off by %.1f %.1f mm in %.1f m\n", arg, m0, m1, lo, hi, e0, e1, m0 * 8);
    CHECK(fabs(m0 - arg) < 0.004 && fabs(m1 - arg) < 0.004, "mean speed"); CHECK(fabs(e0) < 8 && fabs(e1) < 8, "odometry"); CHECK(drv.fault.code == 0, "fault %d", drv.fault.code);
  } else if (IS("trip")) {                                               // there, turn, back, curves
    double p[][3] = {{0.8, 0.8, 5000}, {0.27, -0.27, 3000}, {-0.5, -0.5, 4000}, {0.3, 0.6, 4000}, {-0.1, 0.1, 3000}, {0, 0, 2500}};
    double peak = 0; for (unsigned i = 0; i < 6; i++) { go(p[i][0], p[i][1]); for (int k = 0; k < p[i][2]; k++) { step_1ms(); if (drv.fault.code) break; peak = fmax(peak, fabs(v[0])); } }
    int32_t q[2]; hover_board_position(&brd, now_us(), q);
    double e0 = q[0] / 10.0 - pos_x[0] * 1000, e1 = q[1] / 10.0 - pos_x[1] * 1000, eh = (q[1] - q[0]) / 10000.0 / (2 * HALF) - heading;
    printf("21 s of driving and turning: odometry off by %.1f %.1f mm, heading by %.2f deg, fault %d\n", e0, e1, eh * 57.3, drv.fault.code);
    CHECK(fabs(e0) < 12 && fabs(e1) < 12 && drv.fault.code == 0, "odometry or fault %d"   /* two hall steps */, drv.fault.code);
  } else if (IS("uneven")) {                                             // the left tyre is 3 % larger: without the gyro a curve
    double h[2]; big[0] = 1.03;
    for (int g = 0; g < 2; g++) { gyro_off = g; double a = heading; go(arg, arg); run(8000); h[g] = (heading - a) * 57.3; go(0, 0); run(2000); }
    double a = heading; gyro_off = 0; go(-0.1, 0.1); run(4000); go(0, 0); run(2000); double turned = (heading - a) * 57.3, want = 0.2 / (2 * HALF) * 3.9 * 57.3;
    printf("left tyre 3 %% larger, 8 s at %.2f m/s: heading %.1f deg with the gyro, %.1f deg without; turn on the spot %.1f deg (asked for %.0f)\n", arg, h[0], h[1], turned, want);
    CHECK(fabs(h[0]) < 1.5 && fabs(h[1]) > 2 * fabs(h[0]) && drv.fault.code == 0, "heading, fault %d", drv.fault.code); CHECK(fabs(turned - want) < 4, "turn");
  } else if (IS("smooth")) {                                             // the speed under load must not swing (RES, FS, FR as found on the robot)
    go(arg, arg); run(3000); double lo = 9, hi = -9, x = pos_x[0]; for (int i = 0; i < 6000; i++) { step_1ms(); for (int k = 0; k < 2; k++) { lo = fmin(lo, v[k]); hi = fmax(hi, v[k]); } }
    printf("asked %.2f m/s, %.0f kg, friction of the real robot: %.3f m/s, between %.3f and %.3f\n", arg, MASS, (pos_x[0] - x) / 6, lo, hi);
    CHECK(lo > arg - 0.02 && hi < arg + 0.02 && drv.fault.code == 0, "swings, fault %d", drv.fault.code);
  } else if (IS("stop")) {
    cruise(1.389); double t; go(0, 0); pc[0] = pc[1] = 0; hook = watch_dec; vmax_dec = 0; double d = until_still(8000, &t);
    printf("command 0 at 1.39 m/s: stands after %.2f m, %.2f s, hardest braking %.1f m/s2, then back %.0f mm (%.2f m/s)\n", d, t, vmax_dec, swing * 1000, -vmin); CHECK(d < (R > 1 ? 0.75 : 0.6) && vmax_dec < 5, "stop"); CHECK(swing < 0.02, "swings back");
  } else if (IS("cut") || IS("cut_tx") || IS("cut_rx")) {                // both wires, ESP->board only, board->ESP only
    cruise(1.389); cut_to_board = !IS("cut_rx"); cut_to_esp = !IS("cut_tx"); hook = watch_dec; vmax_dec = 0; double t, d = until_still(60000, &t); hook = NULL;
    printf("%s at 1.39 m/s: stands after %.2f m, %.2f s, hardest braking %.1f m/s2, ESP32 fault %d, body turned %.0f deg, then back %.0f mm (%.2f m/s)\n", IS("cut") ? "link cable off" : IS("cut_tx") ? "only ESP32->board wire off" : "only board->ESP32 wire off", d, t, vmax_dec, drv.fault.code, heading * 57.3, swing * 1000, -vmin);
    CHECK(d < 0.9, "%.2f m", d); CHECK(swing < 0.02, "swings back"); CHECK(vmax_dec < 5, "braking %.1f", vmax_dec); CHECK(drv.fault.code == FAULT_BOARD_SILENT, "fault %d", drv.fault.code);
    double x = pos_x[0]; go(0.5, 0.5); run(1500); CHECK(fabs(pos_x[0] - x) < 0.005, "moved with the cable off");
    cut_to_board = cut_to_esp = 0; go(0, 0); run(1500);
    double e = brd.total[0] / 10.0 - pos_x[0] * 1000; CHECK(fabs(e) < 8, "the way rolled meanwhile is lost: %.1f mm", e);
    drives_again();
  } else if (IS("hall")) {
    cruise(arg ? arg : 1.389); double h0 = heading, t; hall_off[0] = 1; hook = watch_dec; vmax_dec = 0; double d = until_still(20000, &t); hook = NULL;
    printf("left motor's hall cable off at %.2f m/s: stands after %.2f m, %.2f s, turned %.0f deg, fault %d wheel %d (board error %d)\n", arg ? arg : 1.389, d, t, (heading - h0) * 57.3, drv.fault.code, drv.fault.wheel, brd.err[0]);
    CHECK(drv.fault.code == FAULT_WHEEL_SENSOR && drv.fault.wheel == 1, "fault %d wheel %d", drv.fault.code, drv.fault.wheel); CHECK(d < 1.2, "%.2f m", d);
    go(0.5, 0.5); double x = pos_x[1]; run(4000); CHECK(fabs(pos_x[1] - x) < 0.02, "the good wheel moved %.3f m", pos_x[1] - x);
    go(0, 0); run(4000); CHECK(drv.fault.code == FAULT_WHEEL_SENSOR, "fault went with the cable still off");
    hall_off[0] = 0; drives_again();
  } else if (IS("blocked")) {
    cruise(arg); double h0 = heading, x1 = pos_x[1], t; locked[0] = 1; until_still(20000, &t);
    printf("left wheel blocked at %.2f m/s: right one stands after %.2f s and %.2f m, turned %.0f deg, fault %d wheel %d\n", arg, t, pos_x[1] - x1, (heading - h0) * 57.3, drv.fault.code, drv.fault.wheel);
    CHECK((drv.fault.code == FAULT_STALL && drv.fault.wheel == 1) || drv.fault.code == FAULT_TURN_MISMATCH, "fault %d wheel %d", drv.fault.code, drv.fault.wheel);
    locked[0] = 0; drives_again();
  } else if (IS("board_restart")) {                                      // a brown-out of the board at speed
    cruise(1.389); double x0 = (pos_x[0] + pos_x[1]) / 2; TIM1->BDTR = TIM8->BDTR = 0; board_on = 0; run((int)arg); board_on = 1; board_boot(); hook = watch_dec; vmax_dec = 0; double t; until_still(20000, &t); hook = NULL;
    double d = (pos_x[0] + pos_x[1]) / 2 - x0; printf("board off for %.0f ms at 1.39 m/s: stands after %.2f m in all, hardest braking %.1f m/s2, fault %d, restarts seen %d\n", arg, d, vmax_dec, drv.fault.code, brd.restarts);
    CHECK(drv.fault.code == FAULT_BOARD_SILENT, "fault %d", drv.fault.code); CHECK(vmax_dec < 5, "braking %.1f", vmax_dec); CHECK(brd.restarts == 1, "restarts %d", brd.restarts);
    CHECK(fabs(brd.total[0] / 10.0 - pos_x[0] * 1000) < 1.39 * (arg + 500), "odometry jumped"); drives_again();
  } else if (IS("esp_restart")) {
    cruise(1.389); esp_on = 0; hook = watch_dec; vmax_dec = 0; run((int)arg); go(0, 0); esp_on = 1; esp_boot(); double t; until_still(20000, &t); hook = NULL; run(500);
    printf("ESP32 restarts at 1.39 m/s (%.0f ms away): stands, hardest braking %.1f m/s2, fault %d\n", arg, vmax_dec, drv.fault.code);
    CHECK(vmax_dec < 5, "braking %.1f", vmax_dec); CHECK(drv.fault.code == 0 && drv.ready, "fault %d ready %d", drv.fault.code, drv.ready); drives_again();
  } else if (IS("hot")) {
    cruise(1.0); motor_temp0(810); motor_temp1(810); double t, d = until_still(20000, &t); printf("board at 81 C at 1 m/s: stands after %.2f m, %.2f s, fault %d\n", d, t, drv.fault.code);
    CHECK(d < 0.5 && drv.fault.code == FAULT_BOARD_HOT, "%.2f m fault %d", d, drv.fault.code); go(0, 0); run(3000); CHECK(drv.fault.code == FAULT_BOARD_HOT, "went while hot");
    motor_temp0(600); motor_temp1(600); drives_again();
  } else if (IS("battery")) {
    cruise(0.5); VB = 18.5; run(4000); CHECK(drv.fault.code == 0, "too early"); run(3000); printf("battery 18.5 V: fault %d, %.3f m/s\n", drv.fault.code, v[0]);
    CHECK(drv.fault.code == FAULT_BATTERY_LOW && fabs(v[0]) < 0.01, "fault %d", drv.fault.code); go(0, 0); run(3000); CHECK(drv.fault.code == FAULT_BATTERY_LOW, "went while low"); VB = 22; run(1000); drives_again();
  } else if (IS("gyro")) {
    cruise(0.5); slip = 0.8; run(1500); printf("body turns 0.8 rad/s, the wheels do not say so: fault %d, %.3f m/s\n", drv.fault.code, v[0]); CHECK(drv.fault.code == FAULT_TURN_MISMATCH && fabs(v[0]) < 0.01, "fault %d", drv.fault.code); slip = 0; drives_again();
  } else if (IS("noise")) {                                              // damaged bytes both ways
    noise = arg; double worst = 0; go(0.5, 0.5); run(3000); int f = 0; for (int i = 0; i < 60000; i++) { step_1ms(); worst = fmax(worst, fabs(v[0] - 0.5)); if (drv.fault.code) f++; }
    go(0, 0); run(2000);
    double e = brd.total[0] / 10.0 - pos_x[0] * 1000; printf("%.1f %% of the bytes damaged for 60 s: speed off by at most %.3f m/s, odometry by %.1f mm, %u + %u frames lost, fault %d\n", arg * 100, worst, e, (unsigned)esp_parser.bad, brd.bad_frames, drv.fault.code);
    CHECK(f == 0 && worst < 0.06 && fabs(e) < 10, "noise");
  } else if (IS("slope")) {                                              // stands on it, starts on it
    push = -MASS * 9.81 * arg / 100; cruise(0.3); go(0, 0); run(3000); double x = pos_x[0], back = 0; run(10000); double p = 0; for (int i = 0; i < 1000; i++) { step_1ms(); for (int k = 0; k < 3; k++) p += R * cur[0][k] * cur[0][k] / 1000; }
    double m = pos_x[0] - x; CHECK(fabs(m) < 0.006 && p < 10, "stand: %.1f mm %.1f W", m * 1000, p); x = pos_x[0]; go(0.2, 0.2); for (int i = 0; i < 3000; i++) { step_1ms(); back = fmin(back, pos_x[0] - x); }
    printf("%.0f %% slope: standing 10 s it moves %.1f mm, %.2f W in a motor; driving up again it rolls back %.1f mm first, then %.2f m/s\n", arg, m * 1000, p, -back * 1000, v[0]); CHECK(fabs(v[0] - 0.2) < 0.06 && back > -0.02, "start");
  } else if (IS("push")) {                                               // somebody pushes the standing robot
    double x = pos_x[0]; push = arg; run(1000); double a = pos_x[0] - x; push = 0; run(1500); printf("pushed with %.0f N for 1 s: gives way %.0f mm, springs back %.0f mm, fault %d\n", arg, a * 1000, (a - (pos_x[0] - x)) * 1000, drv.fault.code);
    CHECK(drv.fault.code == 0 && a - (pos_x[0] - x) < 0.09, "push"); drives_again();
  } else if (IS("settle")) {                                             // what the wheel does after a stop
    cruise(arg); go(0, 0); double x = 0; int w = 0; for (int i = 0; i < 6000; i++) { step_1ms(); if (v[0] < 0.002 && !w) { w = i; x = pos_x[0]; } if (w && (i - w) % 100 == 0 && i - w < 3000) printf("%.1f ", (pos_x[0] - x) * 1000); } puts("mm");
  } else if (IS("raw")) {
    cmd.raw = true; cmd.pwm[0] = 1000; cmd.pwm[1] = 150; run(3000); printf("raw 1000 / 150: left %.2f right %.2f m/s (at most 30 %% is given)\n", v[0], v[1]);
    CHECK(out.left == 300 && out.right == 150 && drv.fault.code == 0, "raw %d %d fault %d", out.left, out.right, drv.fault.code); cmd.raw = false; memset(cmd.pwm, 0, sizeof cmd.pwm); double t; until_still(8000, &t); drives_again();
  } else { printf("unknown scenario %s\n", name); return 2; }
  return bad != 0;
}
