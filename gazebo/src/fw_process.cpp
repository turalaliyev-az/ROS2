// The two firmwares on the PC, for the Gazebo demo:
//   the hoverboard board's own code (board/: motor.c, BLDC_controller.c, link_f103.c) with the
//   electrical side of its two hub motors, and the ESP32's own drive logic (esp32/src/hover_link.c,
//   hover_drive.c), joined by the bytes of the UART. The wheels and the robot are Gazebo's.
// The ESP32's side to the PC is a pseudo terminal that speaks the firmware's protocol, so the
// robot's real motor_bridge node connects to it as it would to the board.
//   fw_process <socket fd> <path for the link to the pseudo terminal>
#include <fcntl.h>
#include <pty.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

// the terminal header's names for delays: regs.h calls the timers' registers so
#undef CR1
#undef CR2
#undef CR3

extern "C" {
#include "regs.h"
#include "board.h"
#include "esc_config.h"
#include "esc.h"
#include "hover_link.h"
#include "hover_drive.h"

extern volatile dbg_t dbg0, dbg1;
void USART2_IRQHandler(void);
crash_t crash_rec;
uint8_t crash_boot;
volatile uint32_t ms_tick;
uint16_t stack_free_bytes(void) {return 9999;}
void motors_off(void) {TIM1->BDTR &= ~(1u << 15); TIM8->BDTR &= ~(1u << 15);}
extern char __start_boarddata[], __stop_boarddata[], __start_boardbss[], __stop_boardbss[],
  __start_boarddbg[], __stop_boarddbg[];
}
#include "fw_link.hpp"

namespace
{
#define USR REG(0x40004400u)
#define UDR REG(0x40004404u)
#define UCR REG(0x4000440Cu)

// ---------------- the board's memory: put back as at power-up for a restart
struct Section {char * from; char * to;};
const Section kSections[] = {{__start_boarddata, __stop_boarddata}, {__start_boardbss, __stop_boardbss},
  {__start_boarddbg, __stop_boarddbg}};
std::vector<char> image;
void mem_save() {for (const auto & s : kSections) {image.insert(image.end(), s.from, s.to);}}
void mem_restore()
{
  const char * p = image.data();
  for (const auto & s : kSections) {std::memcpy(s.from, p, size_t(s.to - s.from)); p += s.to - s.from;}
}

// ---------------- the motors, as in test_host/sim.c (no-load speed as in the bench log)
constexpr double kDt = 62.5e-6, kPolePairs = 15, kTau = 2 * M_PI, kOffset = M_PI / 2;
constexpr double kKe = 0.36, kR = 0.17, kL = 0.35e-3;
double angle[2], speed[2], current[2][3], dc[2];       // motor sense (the right one is mirrored)
double sgn(int k) {return k ? -1.0 : 1.0;}

void halls(const hover::StepIn & in)
{
  static const int code[6] = {1, 3, 2, 6, 4, 5};
  for (int k = 0; k < 2; k++) {
    double e = std::fmod(angle[k] * kPolePairs, kTau);
    if (e < 0) {e += kTau;}
    const int c = in.hall_off[k] ? 7 : code[int(e / (kTau / 6)) % 6] ^ 7;
    if (k == 0) {GPIOB->IDR = uint32_t(c) << 5;} else {GPIOC->IDR = uint32_t(c) << 10;}
  }
}

double motor_torque(int k, double battery)             // over one PWM period
{
  TIM_t * t = k ? TIM1 : TIM8;
  const bool on = (t->BDTR >> 15) & 1;
  const double d[3] = {t->CCR1 / 2000.0, t->CCR2 / 2000.0, t->CCR3 / 2000.0};
  const double n = (d[0] + d[1] + d[2]) / 3;
  double sum = 0;
  for (int s = 0; s < 4; s++) {
    const double h = kDt / 4, el = angle[k] * kPolePairs + kOffset;
    double torque = 0;
    dc[k] = 0;
    for (int p = 0; p < 3; p++) {
      const double sh = std::sin(el - p * kTau / 3);
      if (on) {
        current[k][p] += ((d[p] - n) * battery - kKe * speed[k] * sh - kR * current[k][p]) / kL * h;
      } else {
        current[k][p] = 0;
      }
      torque += kKe * current[k][p] * sh;
      dc[k] += d[p] * current[k][p];
    }
    angle[k] += speed[k] * h;
    sum += torque / 4;
  }
  return sum;
}

// ---------------- the UART between the boards
hl_parser_t esp_parser;
hover_board_t board;
hover_drive_t drive;
hover_cmd_t cmd;
hover_out_t out;
uint64_t ms_total;
double noise;
uint64_t now_us() {return 5000000u + ms_total * 1000u;}
uint8_t line(uint8_t x)
{
  if (noise > 0 && drand48() < noise) {x = uint8_t(x ^ (1u << int(drand48() * 8)));}
  return x;
}
void to_board(const uint8_t * b, int n, const hover::StepIn & in)
{
  for (int i = 0; i < n && !in.cut_to_board && !in.board_off; i++) {
    USR = 1u << 5; UDR = line(b[i]); USART2_IRQHandler();
  }
}
void from_board(const hover::StepIn & in)
{
  hl_frame_t f;
  for (int g = 0; g < 600 && (UCR & 0x80u); g++) {
    UDR = 0xFFFFu; USR = 0x80u; USART2_IRQHandler();
    if (UDR == 0xFFFFu || in.cut_to_esp) {continue;}
    hl_push(&esp_parser, line(uint8_t(UDR)));
    while (hl_next(&esp_parser, &f)) {hover_board_frame(&board, &f, now_us());}
  }
}

// ---------------- the ESP32's side to the PC: the frames of esp32/src/main.c
int pty_master = -1;
std::vector<uint8_t> pc_rx;
uint64_t pc_last_ms, esp_boot_ms;
double yaw;

void pc_send(uint8_t type, const uint8_t (& data)[26])
{
  uint8_t f[29] = {0xAA, type};
  std::memcpy(&f[2], data, 26);
  for (uint8_t b : data) {f[28] ^= b;}
  if (write(pty_master, f, sizeof(f)) < 0) {return;}   // nobody reads: lost, like on the wire
}
template<typename T> void put(uint8_t (& d)[26], int at, T v) {std::memcpy(&d[at], &v, sizeof(v));}

void pc_receive()
{
  uint8_t buf[256];
  ssize_t n;
  while ((n = read(pty_master, buf, sizeof(buf))) > 0) {pc_rx.insert(pc_rx.end(), buf, buf + n);}
  size_t i = 0;
  while (pc_rx.size() - i >= 7) {
    const uint8_t * f = &pc_rx[i];
    if (f[0] != 0xCC || f[1] != 0x34 || uint8_t(f[2] ^ f[3] ^ f[4] ^ f[5]) != f[6]) {i++; continue;}
    for (int k = 0; k < 2; k++) {
      const int v = int16_t(f[2 + 2 * k] | (f[3 + 2 * k] << 8));
      cmd.target[k] = int16_t(std::clamp(v, -HOVER_MAX_TPS, HOVER_MAX_TPS));
    }
    pc_last_ms = ms_total;
    i += 7;
  }
  pc_rx.erase(pc_rx.begin(), pc_rx.begin() + long(i));
}

void pc_telemetry(const hover::StepIn & in)
{
  int32_t pos[2];
  hover_board_position(&board, now_us(), pos);
  uint8_t d[26] = {};
  put(d, 4, int16_t(1000));                            // az, mg
  put(d, 10, int16_t(in.gyro_z * 572.957795));
  put(d, 16, int16_t(yaw * 5729.57795));
  put(d, 18, pos[0]);
  put(d, 22, pos[1]);
  pc_send(0x55, d);
}

void pc_status()
{
  uint8_t d[26] = {PROTOCOL_VERSION, FW_VERSION_MAJOR, FW_VERSION_MINOR, drive.fault.code, drive.fault.wheel};
  d[5] = uint8_t(0x01 | ((board.flags & 3) ? 0x02 : 0) | (ms_total - pc_last_ms > 200 ? 0x08 : 0));
  d[6] = 1;
  put(d, 7, uint32_t(ms_total - esp_boot_ms));
  put(d, 15, uint16_t(20));
  put(d, 17, drive.fault.target);
  put(d, 19, drive.fault.measured);
  put(d, 23, drive.fault_count);
  d[25] = 0xD1;
  pc_send(0x57, d);
}

void pc_board()
{
  uint8_t d[26] = {board.version, board.flags};
  put(d, 2, board.battery_cv);
  put(d, 4, board.temp_c10);
  d[6] = board.err[0];
  d[7] = board.err[1];
  put(d, 8, board.uptime_s);
  put(d, 10, board.bad_frames);
  put(d, 12, uint16_t(std::min<uint32_t>(esp_parser.bad, 65535)));
  put(d, 14, board.restarts);
  put(d, 16, board.speed[0]);
  put(d, 18, board.speed[1]);
  d[20] = uint8_t((now_us() - board.t_state < 500000 ? 1 : 0) | (drive.ready ? 2 : 0) | (drive.off ? 4 : 0));
  pc_send(0x59, d);
}

void esp_boot()
{
  std::memset(&board, 0, sizeof(board));
  std::memset(&drive, 0, sizeof(drive));
  std::memset(&esp_parser, 0, sizeof(esp_parser));
  std::memset(&cmd, 0, sizeof(cmd));
  esp_boot_ms = ms_total;
}

void esp_1ms(const hover::StepIn & in)
{
  yaw = std::remainder(yaw + in.gyro_z * 1e-3, kTau);
  pc_receive();
  if (ms_total % 20 == 7) {                            // control_task
    if (ms_total - pc_last_ms > 200) {cmd.target[0] = cmd.target[1] = 0;}
    cmd.gyro_valid = true;
    cmd.gyro_z = float(in.gyro_z);
    hover_drive_cycle(&drive, &cmd, &board, now_us(), 0.02f, &out);
    uint8_t f[HL_MAX_FRAME];
    if (out.send_setup) {to_board(f, hl_build_setup(f, HOVER_CIRC_01MM, HOVER_SETUP_FLAGS), in);}
    to_board(f, hl_build_drive(f, out.mode, out.left, out.right, out.seq, HOVER_TTL_10MS), in);
  }
  if (ms_total % 10 == 3) {pc_telemetry(in);}
  if (ms_total % 100 == 5) {pc_status();}
  if (ms_total % 500 == 9) {pc_board();}
}

void open_pty(const char * link)
{
  int slave = -1;
  if (openpty(&pty_master, &slave, nullptr, nullptr, nullptr) != 0) {perror("openpty"); std::exit(1);}
  termios t;
  tcgetattr(slave, &t);
  cfmakeraw(&t);
  tcsetattr(slave, TCSANOW, &t);                       // `slave` stays open: the line exists without a reader
  fcntl(pty_master, F_SETFL, O_NONBLOCK);
  unlink(link);
  if (symlink(ttyname(slave), link) != 0) {perror("symlink"); std::exit(1);}
}

uint16_t adc(double v) {return uint16_t(std::clamp(v, 0.0, 4095.0));}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {std::fprintf(stderr, "usage: fw_process <socket fd> <pty link>\n"); return 2;}
  prctl(PR_SET_PDEATHSIG, SIGKILL);                    // Gazebo gone: so are we
  const int fd = std::atoi(argv[1]);
  const struct {uintptr_t at; size_t size;} map[] = {{0x08000000, 0x40000}, {0x40000000, 0x30000}, {0xE000E000, 0x1000}};
  for (const auto & m : map) {
    if (mmap(reinterpret_cast<void *>(m.at), m.size, PROT_READ | PROT_WRITE,
      MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) != reinterpret_cast<void *>(m.at))
    {
      perror("the microcontroller's addresses are taken");
      return 1;
    }
  }
  std::memset(reinterpret_cast<void *>(0x0803E000), 0xFF, 0x2000);
  open_pty(argv[2]);
  mem_save();
  bool board_runs = false;
  esp_boot();

  hover::StepIn in;
  while (recv(fd, &in, sizeof(in), 0) == ssize_t(sizeof(in))) {
    noise = in.noise;
    for (int k = 0; k < 2; k++) {angle[k] = in.angle[k] * sgn(k); speed[k] = in.speed[k] * sgn(k);}
    if (in.board_off && board_runs) {TIM1->BDTR = TIM8->BDTR = 0; board_runs = false;}
    if (!in.board_off && !board_runs) {
      mem_restore();
      motor_init0(); motor_init1(); link_init();
      board_runs = true;
    }
    if (in.esp_restart) {esp_boot();}
    if (board_runs) {motor_temp0(int16_t(in.temperature_c10)); motor_temp1(int16_t(in.temperature_c10));}

    double torque[2] = {0, 0}, amps[2] = {0, 0};
    for (int i = 0; i < 16; i++) {                     // 16 PWM periods a millisecond
      halls(in);
      if (board_runs) {
        const uint16_t bat = uint16_t(in.battery_v * 37);
        motor_isr0(2000, adc(2000 - dc[0] * 50), bat);
        motor_isr1(2000, adc(2000 - dc[1] * 50), bat);
      }
      for (int k = 0; k < 2; k++) {torque[k] += motor_torque(k, in.battery_v) / 16; amps[k] += dc[k] / 16;}
    }
    ms_tick = ms_tick + 1;
    ms_total++;
    if (board_runs) {link_poll(); link_1ms(); motor_1ms0(); motor_1ms1(); from_board(in);}
    esp_1ms(in);

    hover::StepOut o = {};
    for (int k = 0; k < 2; k++) {
      o.torque[k] = torque[k] * sgn(k);
      o.current[k] = amps[k];
      o.set[k] = drive.set[k] / 1000.0;
      o.reported[k] = board.speed[k] / 1000.0;
      o.odometry[k] = board.total[k] / 10000.0;
    }
    o.battery_v = board.battery_cv / 100.0;
    o.fault = drive.fault.code;
    o.fault_wheel = drive.fault.wheel;
    o.lost_frames = int32_t(esp_parser.bad) + board.bad_frames;
    o.ready = drive.ready;
    o.outputs_on = board_runs ? uint8_t(((TIM8->BDTR >> 15) & 1) | (((TIM1->BDTR >> 15) & 1) << 1)) : 0;
    o.board_flags = board.flags;
    o.uart_cut = in.cut_to_board || in.cut_to_esp;
    if (send(fd, &o, sizeof(o), MSG_NOSIGNAL) != ssize_t(sizeof(o))) {break;}
  }
  unlink(argv[2]);
  return 0;
}
