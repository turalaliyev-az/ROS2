// What the Gazebo plugin and the firmware process tell each other, once per millisecond.
// The firmwares use fixed memory addresses (the microcontroller's registers), so they cannot
// live inside Gazebo's own process: they run in one of their own, in lockstep.
#pragma once
#include <cstdint>

namespace hover
{
constexpr int kLeft = 0, kRight = 1;

struct StepIn
{
  double angle[2];        // wheel angle, rad, + = robot forward
  double speed[2];        // rad/s
  double gyro_z;          // rad/s
  double battery_v;
  double noise;           // chance that a byte on the UART is damaged
  int32_t temperature_c10;
  uint8_t cut_to_board, cut_to_esp;   // the two signal wires between the boards
  uint8_t hall_off[2];    // a motor's sensor cable is unplugged
  uint8_t board_off;      // the hoverboard board has no power
  uint8_t esp_restart;    // start the ESP32 again in this step
};

struct StepOut
{
  double torque[2];       // Nm on the wheel, + = robot forward
  double current[2];      // battery current of a motor, A
  double set[2];          // what the ESP32 asks for, m/s
  double reported[2];     // speed the board reports, m/s
  double odometry[2];     // the ESP32's odometry, m
  double battery_v;
  int32_t fault, fault_wheel;
  int32_t lost_frames;
  uint8_t ready, outputs_on, board_flags, uart_cut;
};
}  // namespace hover
