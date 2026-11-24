// Wheel speed loop and drive fault monitor: plain C, no ESP-IDF, so the very
// same code runs in the firmware and in the host tests (test_host/).
//
// Everything here is in the DRIVE's frame: wheel 0 = drive left (firmware
// "SOL"), wheel 1 = drive right ("SAĞ"); speeds in encoder ticks/s,
// forward-positive on each wheel. With the robot's reversed drive, the
// robot's left wheel is the drive's right one.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define FW_VERSION_MAJOR      6
#define FW_VERSION_MINOR      0
#define PROTOCOL_VERSION      2

#define MAX_PWM_LIMIT         950

// ---------------- speed measurement ----------------
// Speed over a window of control cycles: at the robot's low speeds a single
// cycle sees 0 or 1 encoder tick, so per-cycle speed is pure quantization noise.
#define SPEED_WINDOW          5

typedef struct {
    int32_t l[SPEED_WINDOW + 1], r[SPEED_WINDOW + 1];
    uint64_t t[SPEED_WINDOW + 1];
    int head, count;
} speed_window_t;

void speed_window_update(speed_window_t *w, int32_t tot_l, int32_t tot_r, uint64_t t_us,
                         float *spd_l, float *spd_r);

// ---------------- per-wheel speed loop ----------------
typedef struct {
    float kinetic;        // PWM that keeps this wheel rolling (PWM_KINETIC_*)
    float integral;
    float boost;          // break-away push, PWM
    float since_tick_s;   // time since the last encoder tick in the commanded direction
    int32_t last_count;
    int16_t last_target;
    bool stuck;           // commanded, but no tick for several expected tick intervals
    int32_t against;      // ticks moved against the command since the last tick along it
} wheel_ctrl_t;

// Returns PWM in the wheel's forward-positive sense; the caller applies the
// motor's mounting direction.
float wheel_ctrl_update(wheel_ctrl_t *c, int16_t target, float measured, int32_t count, float dt);
// Forget the loop's state (after calibration mode or a fault): it starts afresh.
void wheel_ctrl_reset(wheel_ctrl_t *c, int32_t count);

// ---------------- drive fault monitor ----------------
// Catches, on the board itself and whatever the PC does, a drive that does not
// do what it is told. A fault latches: both motors get no drive until the
// commands have been zero, and both wheels still, for FAULT_CLEAR_S.
typedef enum {
    FAULT_NONE = 0,
    FAULT_STALL = 1,            // commanded, no encoder tick for FAULT_STALL_S: no power, blocked, dead encoder
    FAULT_REVERSE = 2,          // turning against the command: motor or encoder wires swapped
    FAULT_OVERSPEED = 3,        // far faster than commanded, or faster than the robot can go
    FAULT_ENCODER_GYRO = 4,     // the body turns but the encoders don't show it: dead encoder
    FAULT_CONTROL_TIMEOUT = 5,  // the control loop stopped running (set by the board's watchdog)
} fault_code_t;

typedef struct {
    uint8_t code;         // fault_code_t
    uint8_t wheel;        // 0 = not one wheel, 1 = drive left, 2 = drive right
    int16_t target;       // ticks/s at the moment of the fault
    int16_t measured;     // ticks/s
    int16_t pwm;          // the loop's output
} fault_info_t;

typedef struct {
    float over_s[2], abs_over_s[2], idle_over_s[2], capped_s[2], mismatch_s, idle_s;
    fault_info_t fault;   // fault.code == FAULT_NONE while all is well
    uint16_t count;       // faults since boot
} fault_monitor_t;

typedef struct {
    int16_t target[2];    // speed mode targets (0 in calibration mode)
    float measured[2];
    float out[2];
    float since_tick_s[2];
    int32_t against[2];   // ticks moved against the command (wheel_ctrl_t.against)
    bool stuck[2];        // wheel_ctrl_t.stuck
    bool raw;             // calibration (raw PWM) mode: only the absolute speed limit applies
    bool cmd_zero;        // every command is zero (targets and raw PWM)
    bool gyro_valid;
    float gyro_z;         // body yaw rate, rad/s, counter-clockwise positive
} fault_inputs_t;

// One control cycle; returns true while a fault is latched (no drive allowed).
bool fault_monitor_update(fault_monitor_t *m, const fault_inputs_t *in, float dt);
// A fault found outside the monitor (the control watchdog).
void fault_monitor_trip(fault_monitor_t *m, fault_code_t code);
// Faults after which the motor drivers are disabled, not just given zero PWM.
bool fault_disables_drivers(uint8_t code);

// ---------------- one control cycle ----------------
// Both wheels' speed loops plus the fault monitor: what the firmware's
// control task runs every CTRL period, and what the host tests run.
typedef struct {
    wheel_ctrl_t wheel[2];
    speed_window_t speed;
    fault_monitor_t mon;
    float measured[2];    // ticks/s, last cycle
} drive_t;

typedef struct {
    int16_t target[2];    // speed mode, ticks/s
    int16_t pwm[2];       // calibration mode, raw PWM
    bool raw;             // calibration mode
    bool gyro_valid;
    float gyro_z;         // rad/s, counter-clockwise positive
} drive_cmd_t;

void drive_init(drive_t *d, float kinetic_left, float kinetic_right);
// out[]: PWM per wheel in the drive frame, forward-positive (before the
// motors' mounting directions). Zero on both while a fault is latched.
void drive_cycle(drive_t *d, const drive_cmd_t *cmd, int32_t count_l, int32_t count_r,
                 uint64_t t_us, float dt, float out[2]);
