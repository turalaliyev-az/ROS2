// The drive through the hoverboard main board: odometry, commands and faults.
// Plain C, no ESP-IDF: the same code runs in the firmware and in test_host/.
//
// The board closes the speed loop of each wheel by itself. This file decides
// what it is asked for, keeps the odometry across restarts of the board, and
// stops the robot when the drive does not do what it is told.
//
// DRIVE frame: wheel 0 = the board's left motor, 1 = its right one; speeds
// forward-positive on each wheel. One "tick" for the PC is 0.1 mm of rolling.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "hover_link.h"

#define FW_VERSION_MAJOR       7
// A test build only (-DHOVER_OLD_BOARD_MM_S=100, reports itself as 7.9): drives a board that still has its
// original firmware, at most this fast, mm/s. That firmware lets the wheels go when the link is lost and
// stops only the wheel with the error, so the normal build (0) does not drive it at all.
#ifndef HOVER_OLD_BOARD_MM_S
#define HOVER_OLD_BOARD_MM_S   0
#endif
#define FW_VERSION_MINOR       (HOVER_OLD_BOARD_MM_S > 0 ? 9 : 0)
#define PROTOCOL_VERSION       2

// ---------------- the robot: check these when the hardware is fitted ----------------
#define HOVER_CIRC_01MM        5184      // wheel circumference, 0.1 mm (165 mm, measured 2026-12-16)
#define HOVER_SETUP_FLAGS      HL_RIGHT_REVERSED   // which wheel runs mirrored
#define HOVER_TRACK_MM         522.0f    // between the wheels' contact points: from turns on the spot, lidar and gyro against the wheels (2026-12-16; over the tyres 590)
#define HOVER_BATT_LOW_CV      2100      // 0.01 V: below this for BATT_LOW_S the robot stops (a 24 V battery; its type is still to be confirmed)

// ---------------- limits ----------------
#define HOVER_MAX_TPS          20000     // 0.1 mm/s: 2 m/s, the PC's top speed setting is lower
#define HOVER_MAX_RAW          300       // calibration mode: at most 30 % of the battery voltage
#define HOVER_TTL_10MS         15        // the board brakes by itself after 150 ms without a command

typedef enum {
    FAULT_NONE = 0,
    FAULT_STALL = 1,            // a wheel is blocked or does not turn
    FAULT_REVERSE = 2,          // turning against the command
    FAULT_OVERSPEED = 3,        // far faster than commanded
    // 4 and 6: the encoder checks of the BTS7960 drive (firmware 6)
    FAULT_CONTROL_TIMEOUT = 5,  // the control loop stopped running for a while
    FAULT_BOARD_SILENT = 7,     // the hoverboard board does not answer (power, RX/TX wires) or restarted
    FAULT_WHEEL_SENSOR = 8,     // a motor's hall sensors are dead (its 5-wire cable)
    FAULT_BOARD_HOT = 9,
    FAULT_BATTERY_LOW = 10,
    FAULT_BOARD_OLD = 11,       // the board runs a firmware without its own brake: not driven
    FAULT_TURN_MISMATCH = 12,   // the body turns otherwise than the wheels say: slipping, or halls miscount
} fault_code_t;

// ---------------- what the board reports (written by the receive task) ----------------
typedef struct {
    int32_t total[2];     // 0.1 mm since the ESP32's boot, forward positive
    int32_t odo[2];       // the board's own counters, as last received
    bool odo_new;         // an ODOM whose STATE has not come yet
    bool odo_ok;          // total[] follows odo_prev[]
    int32_t odo_prev[2];
    uint64_t t_odo, t_state;   // us; 0 = never
    uint64_t t_odo_new;
    int16_t speed[2];     // mm/s
    uint16_t battery_cv;  // 0.01 V
    uint8_t flags, seq;
    int16_t temp_c10;
    uint8_t err[2];
    uint16_t bad_frames, uptime_s;
    uint8_t version;      // LINK_VERSION from the SETUP answer
    bool answered;        // a SETUP answer came since the board's start
    uint16_t restarts;    // times the board started again, or its odometry jumped
} hover_board_t;

void hover_board_frame(hover_board_t *b, const hl_frame_t *f, uint64_t now_us);
// Odometry at this moment: the last report plus the way rolled since.
void hover_board_position(const hover_board_t *b, uint64_t now_us, int32_t pos[2]);

// ---------------- one control cycle ----------------
typedef struct {
    uint8_t code;         // fault_code_t
    uint8_t wheel;        // 0 = not one wheel, 1 = drive left, 2 = drive right
    int16_t target;       // 0.1 mm/s at the moment of the fault
    int16_t measured;
} fault_info_t;

typedef struct {
    int16_t target[2];    // 0.1 mm/s
    int16_t pwm[2];       // calibration mode: +-1000 = battery voltage
    bool raw;             // calibration mode
    bool gyro_valid;
    float gyro_z;         // rad/s, counter-clockwise positive
} hover_cmd_t;

typedef struct {
    uint8_t mode;         // HL_MODE_*
    int16_t left, right;  // mm/s, or voltage in calibration mode
    uint8_t seq;
    bool send_setup;
} hover_out_t;

typedef struct {
    float set[2];         // mm/s, the command after the acceleration limits
    float raw_set[2];
    bool ready;           // the board answers, is set up and follows our commands
    bool was_raw;
    bool off;             // a wheel would not stop: motors off
    float not_ready_s, healthy_s, idle_s, err_s, setup_s, low_s, runaway_s;
    float stall_s[2], reverse_s[2], over_s[2], mismatch_s;
    float turn_i;         // rad: the turn still owed, by the gyro
    uint8_t seq;
    fault_info_t fault;
    uint16_t fault_count;
} hover_drive_t;

void hover_drive_cycle(hover_drive_t *d, const hover_cmd_t *cmd, const hover_board_t *b, uint64_t now_us,
                       float dt, hover_out_t *out);
// A fault found outside (the control loop's own gap).
void hover_drive_trip(hover_drive_t *d, fault_code_t code);
