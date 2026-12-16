// Break-away measurement on the robot (rover service STOPPED: this tool owns
// the drive board's serial port, and no lidar or collision monitor watches).
//
// For each robot wheel and direction, raw PWM rises from --start-pwm at
// --rate PWM/s until the wheel's encoder moves 4 ticks (~1.2 cm); that PWM is
// recorded and the wheel is switched off. "both" ramps the two wheels
// together (a straight start), each recorded as it moves. Forward and back
// alternate, so the robot ends about where it began. A wheel that travels
// more than ~7 cm, or turns against its command, stops everything; if this
// tool dies the board stops the wheels by itself after 200 ms.
//
// Usage: breakaway [--dry] [--rounds N] [--wheels left,right,both] [--dirs fwd,back]
//                  [--start-pwm P] [--rate P/s] [--max-pwm P] [--port DEV]
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "breakaway.hpp"

namespace
{

using breakaway::DriveMap;
using breakaway::Outcome;
using breakaway::RampConfig;
using breakaway::Telemetry;
using breakaway::Trial;
using Clock = std::chrono::steady_clock;

std::atomic<bool> g_stop{false};
void on_signal(int) {g_stop = true;}

const char * kDefaultPort = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4E000865-if00";
constexpr double kCycle = 0.02;   // s between commands (the board stops after 0.2 s without)

double secs(Clock::time_point a, Clock::time_point b)
{
  return std::chrono::duration<double>(b - a).count();
}

class Board
{
public:
  explicit Board(const std::string & port)
  {
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error("port açılmadı: " + port + " (" + std::strerror(errno) +
              "): rover servisi dayandırılıbmı?");
    }
    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
      throw std::runtime_error("tcgetattr alınmadı");
    }
    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
      throw std::runtime_error("tcsetattr alınmadı");
    }
    tcflush(fd_, TCIFLUSH);
  }
  ~Board()
  {
    if (fd_ >= 0) {
      for (int i = 0; i < 10; ++i) {
        send(0, 0);
        usleep(20000);
      }
      ::close(fd_);
    }
  }
  Board(const Board &) = delete;
  Board & operator=(const Board &) = delete;

  void send(int16_t left, int16_t right)
  {
    const auto f = breakaway::pwm_frame(left, right);
    std::size_t done = 0;
    while (done < f.size()) {
      const ssize_t n = ::write(fd_, f.data() + done, f.size() - done);
      if (n > 0) {
        done += static_cast<std::size_t>(n);
      } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
        throw std::runtime_error(std::string("yazmaq alınmadı: ") + std::strerror(errno));
      }
    }
  }

  // Reads for up to `timeout` s; keeps the latest telemetry and integrates the gyro.
  void read(double timeout)
  {
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, static_cast<int>(timeout * 1000.0)) <= 0) {
      return;
    }
    uint8_t buf[512];
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n <= 0) {
      return;
    }
    const auto now = Clock::now();
    for (const Telemetry & t : parser_.feed(buf, static_cast<std::size_t>(n))) {
      if (have_) {
        yaw_ += t.gyro_z * std::min(0.05, secs(last_t_, now));
      }
      last_ = t;
      last_t_ = now;
      have_ = true;
    }
  }

  bool fresh(double max_age = 0.3) const {return have_ && secs(last_t_, Clock::now()) < max_age;}
  const Telemetry & last() const {return last_;}
  double yaw() const {return yaw_;}

private:
  int fd_ = -1;
  breakaway::FrameParser parser_;
  Telemetry last_;
  Clock::time_point last_t_;
  bool have_ = false;
  double yaw_ = 0.0;   // deg, integrated since open
};

// Sends zeros for `seconds` while reading.
void idle(Board & b, double seconds)
{
  const auto end = Clock::now() + std::chrono::duration<double>(seconds);
  while (Clock::now() < end) {
    b.send(0, 0);
    b.read(kCycle);
  }
}

std::vector<std::string> split(const std::string & s)
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    if (!item.empty()) {
      out.push_back(item);
    }
  }
  return out;
}

struct Result
{
  std::string wheels;   // left | right | both
  int dir = 0;          // robot +1 forward / -1 back
  int round = 0;
  std::array<Outcome, 2> outcome{};   // robot left, robot right
  std::array<double, 2> pwm{};
  std::array<double, 2> travel_cm{};
  double yaw_deg = 0.0;
  std::string aborted;
};

const char * wheel_name(int robot_side) {return robot_side == 0 ? "sol" : "sağ";}
const char * dir_name(int dir) {return dir > 0 ? "irəli" : "geri";}

}  // namespace

int main(int argc, char ** argv)
{
  RampConfig cfg;
  std::string port = kDefaultPort;
  int rounds = 3;
  bool dry = false;
  std::vector<std::string> wheels{"left", "right", "both"};
  std::vector<std::string> dirs{"fwd", "back"};
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {
          std::cerr << a << " üçün dəyər lazımdır\n";
          std::exit(2);
        }
        return argv[++i];
      };
    if (a == "--dry") {dry = true;} else if (a == "--rounds") {rounds = std::stoi(next());} else if (
      a == "--wheels") {wheels = split(next());} else if (a == "--dirs") {dirs = split(next());} else if (
      a == "--start-pwm") {cfg.start_pwm = std::stod(next());} else if (a == "--rate") {
      cfg.rate = std::stod(next());
    } else if (a == "--max-pwm") {cfg.max_pwm = std::stod(next());} else if (a == "--port") {
      port = next();
    } else {
      std::cerr << "naməlum: " << a << "\n";
      return 2;
    }
  }
  if (cfg.max_pwm > 950.0 || cfg.max_pwm <= cfg.start_pwm || cfg.rate <= 0.0 || rounds < 1) {
    std::cerr << "yanlış parametrlər (max-pwm ≤ 950, start < max, rate > 0)\n";
    return 2;
  }
  for (const auto & w : wheels) {
    if (w != "left" && w != "right" && w != "both") {
      std::cerr << "--wheels: left, right, both\n";
      return 2;
    }
  }
  for (const auto & d : dirs) {
    if (d != "fwd" && d != "back") {
      std::cerr << "--dirs: fwd, back\n";
      return 2;
    }
  }

  const std::string home = std::getenv("HOME") ? std::getenv("HOME") : ".";
  DriveMap map;
  double m_per_tick[2] = {0.0, 0.0};   // drive frame
  try {
    const YAML::Node drive = YAML::LoadFile(home + "/.rover/robot.yaml")["drive"];
    map.reversed = drive["reversed"] && drive["reversed"].as<bool>();
    const double circ = M_PI * drive["wheel_diameter"].as<double>();
    // ticks_per_rev_left/right are the robot's wheels; turn them into channels.
    m_per_tick[map.channel(breakaway::kLeft)] = circ / drive["ticks_per_rev_left"].as<double>();
    m_per_tick[map.channel(breakaway::kRight)] = circ / drive["ticks_per_rev_right"].as<double>();
  } catch (const std::exception & e) {
    std::cerr << "~/.rover/robot.yaml oxunmadı: " << e.what() << "\n";
    return 2;
  }

  struct sigaction sa{};
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);

  std::vector<Result> results;
  // A wheel that did not move at max_pwm is not driven again: repeating it
  // only holds a stalled motor at high power (2026-12-10: 12 such ramps).
  std::array<bool, 2> stuck{false, false};   // robot left, right
  try {
    Board board(port);
    const auto t_wait = Clock::now();
    while (!board.fresh() && secs(t_wait, Clock::now()) < 3.0) {
      board.read(0.1);
    }
    if (!board.fresh()) {
      std::cerr << "lövhədən telemetriya gəlmir\n";
      return 3;
    }
    std::printf("lövhə cavab verir; ötürücü %s; enkoderlər %d / %d\n",
      map.reversed ? "çevrilmiş (reversed)" : "düz", board.last().enc[0], board.last().enc[1]);
    if (dry) {
      const auto t0 = Clock::now();
      while (secs(t0, Clock::now()) < 2.0) {
        board.read(0.1);   // nothing is sent: the board keeps the wheels stopped
      }
      std::printf("2 s sonra enkoderlər %d / %d, dönmə %.2f°\n",
        board.last().enc[0], board.last().enc[1], board.yaw());
      return 0;
    }

    for (int round = 1; round <= rounds && !g_stop; ++round) {
      for (const auto & w : wheels) {
        for (const auto & d : dirs) {
          if (g_stop) {
            break;
          }
          Result r;
          r.wheels = w;
          r.dir = d == "fwd" ? 1 : -1;
          r.round = round;
          std::array<int, 2> sign{0, 0};   // drive frame
          bool skip = false;
          for (int side = 0; side < 2; ++side) {
            const bool driven = w == "both" || (w == "left") == (side == 0);
            if (driven) {
              sign[map.channel(static_cast<breakaway::Side>(side))] = map.sign(r.dir);
              skip = skip || stuck[side];
            }
          }
          if (skip) {
            std::printf("  %d. dövr  %-5s %-5s  atlandı: tərpənməyən təkər bir daha sürülmür\n",
              round, w.c_str(), dir_name(r.dir));
            continue;
          }
          idle(board, 0.8);
          if (!board.fresh()) {
            throw std::runtime_error("telemetriya kəsildi");
          }
          const auto start = board.last().enc;
          const double yaw0 = board.yaw();
          Trial trial(cfg, sign, start);
          const auto t0 = Clock::now();
          while (!trial.done() && !g_stop) {
            const double t = secs(t0, Clock::now());
            if (t > trial.max_duration()) {
              break;
            }
            if (!board.fresh()) {
              board.send(0, 0);
              throw std::runtime_error("sınaq zamanı telemetriya kəsildi");
            }
            const auto out = trial.step(t, board.last().enc);
            board.send(out[0], out[1]);
            board.read(kCycle);
          }
          idle(board, 0.8);   // let it coast to rest before measuring the travel
          r.aborted = g_stop ? "dayandırıldı (Ctrl-C)" : trial.aborted();
          r.yaw_deg = board.yaw() - yaw0;
          for (int side = 0; side < 2; ++side) {
            const int ch = map.channel(static_cast<breakaway::Side>(side));
            r.outcome[side] = trial.outcome(ch);
            r.pwm[side] = trial.moved_at(ch);
            r.travel_cm[side] = 100.0 * (board.last().enc[ch] - start[ch]) * m_per_tick[ch] *
              (map.reversed ? -1.0 : 1.0);
          }
          std::printf("  %d. dövr  %-5s %-5s ", round, w.c_str(), dir_name(r.dir));
          for (int side = 0; side < 2; ++side) {
            if (sign[map.channel(static_cast<breakaway::Side>(side))] == 0) {
              continue;
            }
            if (r.outcome[side] == Outcome::kMoved) {
              std::printf(" %s: %4.0f PWM", wheel_name(side), r.pwm[side]);
            } else if (r.outcome[side] == Outcome::kNoMove) {
              std::printf(" %s: %4.0f-də TƏRPƏNMƏDİ", wheel_name(side), cfg.max_pwm);
            } else {
              std::printf(" %s: —", wheel_name(side));
            }
          }
          std::printf("   yol sol %+.1f sm, sağ %+.1f sm, dönmə %+.1f°%s%s\n",
            r.travel_cm[0], r.travel_cm[1], r.yaw_deg,
            r.aborted.empty() ? "" : "  DAYANDIRILDI: ", r.aborted.c_str());
          std::fflush(stdout);
          results.push_back(r);
          for (int side = 0; side < 2; ++side) {
            stuck[side] = stuck[side] || r.outcome[side] == Outcome::kNoMove;
          }
          if (!r.aborted.empty()) {
            g_stop = true;
          }
        }
      }
    }
  } catch (const std::exception & e) {
    std::cerr << "XƏTA: " << e.what() << "\n";   // Board's destructor has sent zeros
    return 4;
  }

  // Summary: median per wheel, direction and mode.
  std::printf("\nYEKUN (tərpənmə gücü, PWM; tam güc 1023):\n");
  std::ostringstream js;
  char stamp[32];
  const std::time_t now = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y-%m-%dT%H:%M:%S", std::localtime(&now));
  js << "{\"time\":\"" << stamp << "\",\"rate\":" << cfg.rate << ",\"start_pwm\":" << cfg.start_pwm
     << ",\"max_pwm\":" << cfg.max_pwm << ",\"results\":{";
  bool first = true;
  for (const auto & w : wheels) {
    for (const auto & d : dirs) {
      const int dir = d == "fwd" ? 1 : -1;
      for (int side = 0; side < 2; ++side) {
        if (w != "both" && (w == "left") != (side == 0)) {
          continue;
        }
        std::vector<double> got;
        int nomove = 0;
        for (const auto & r : results) {
          if (r.wheels != w || r.dir != dir) {
            continue;
          }
          if (r.outcome[side] == Outcome::kMoved) {
            got.push_back(r.pwm[side]);
          } else if (r.outcome[side] == Outcome::kNoMove) {
            ++nomove;
          }
        }
        if (got.empty() && nomove == 0) {
          continue;
        }
        const std::string label = std::string(w == "both" ? "ikisi birlikdə, " : "tək, ") +
          wheel_name(side) + " " + dir_name(dir);
        if (got.empty()) {
          std::printf("  %-24s median    —  (", label.c_str());
        } else {
          std::printf("  %-24s median %4.0f  (", label.c_str(), breakaway::median(got));
        }
        for (std::size_t k = 0; k < got.size(); ++k) {
          std::printf("%s%.0f", k ? " " : "", got[k]);
        }
        std::printf(")%s\n", nomove ? (" + " + std::to_string(nomove) + " dəfə tərpənmədi").c_str() :
          "");
        js << (first ? "" : ",") << "\"" << w << "_" << (side == 0 ? "left" : "right") << "_" << d <<
          "\":{\"median\":" << (got.empty() ? std::string("null") :
        std::to_string(breakaway::median(got))) << ",\"n\":" << got.size() << ",\"no_move\":" <<
          nomove << "}";
        first = false;
      }
    }
  }
  js << "}}";
  const std::string log = std::string(argv[0]).substr(0, std::string(argv[0]).rfind('/') + 1) +
    "../logs/breakaway.jsonl";
  std::ofstream(log, std::ios::app) << js.str() << "\n";
  std::printf("qeyd: %s\n", log.c_str());
  return g_stop ? 1 : 0;
}
