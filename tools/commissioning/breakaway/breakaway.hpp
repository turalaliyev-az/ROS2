// Break-away measurement: the least PWM that starts each wheel moving.
//
// Talks to the ESP32 drive board directly (rover service STOPPED): raw PWM
// (0xCC 0x35) ramps up slowly until the wheel's encoder shows it moved, and
// that PWM is recorded. Everything here is free of I/O so it can be tested.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

namespace breakaway
{

// PC -> board: 0xCC, type, int16 left, int16 right (drive frame, LE), XOR of the 4 payload bytes.
constexpr uint8_t kCmdSync = 0xCC;
constexpr uint8_t kCmdRawPwm = 0x35;
// Board -> PC: 29 bytes, 0xAA, type, 26 data bytes, XOR of the data bytes.
constexpr uint8_t kSync = 0xAA;
constexpr uint8_t kTelemetry = 0x55;
constexpr std::size_t kFrameLen = 29;

inline std::array<uint8_t, 7> pwm_frame(int16_t left, int16_t right)
{
  const auto a = static_cast<uint16_t>(left);
  const auto b = static_cast<uint16_t>(right);
  std::array<uint8_t, 7> f{kCmdSync, kCmdRawPwm,
    static_cast<uint8_t>(a & 0xFF), static_cast<uint8_t>(a >> 8),
    static_cast<uint8_t>(b & 0xFF), static_cast<uint8_t>(b >> 8), 0};
  f[6] = static_cast<uint8_t>(f[2] ^ f[3] ^ f[4] ^ f[5]);
  return f;
}

struct Telemetry
{
  std::array<int32_t, 2> enc{};  // encoder totals, drive frame, forward-positive
  double gyro_z = 0.0;           // deg/s
};

namespace detail
{
inline int16_t i16(const uint8_t * p) {return static_cast<int16_t>(p[0] | (p[1] << 8));}
inline int32_t i32(const uint8_t * p)
{
  return static_cast<int32_t>(static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24));
}
}  // namespace detail

// Telemetry frames (0x55) out of the board's byte stream. Other frame types
// and line noise are skipped; the checksum keeps a stray 0xAA 0x55 inside
// them from being taken for a frame.
class FrameParser
{
public:
  std::vector<Telemetry> feed(const uint8_t * data, std::size_t n)
  {
    buf_.insert(buf_.end(), data, data + n);
    std::vector<Telemetry> out;
    std::size_t i = 0;
    while (buf_.size() - i >= 2) {
      if (buf_[i] != kSync || buf_[i + 1] != kTelemetry) {
        ++i;
        continue;
      }
      if (buf_.size() - i < kFrameLen) {
        break;
      }
      const uint8_t * f = buf_.data() + i;
      uint8_t chk = 0;
      for (std::size_t k = 2; k < kFrameLen - 1; ++k) {
        chk ^= f[k];
      }
      if (chk != f[kFrameLen - 1]) {
        ++i;
        continue;
      }
      Telemetry t;
      t.gyro_z = detail::i16(f + 12) / 10.0;
      t.enc = {detail::i32(f + 20), detail::i32(f + 24)};
      out.push_back(t);
      i += kFrameLen;
    }
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(i));
    if (buf_.size() > 4 * kFrameLen) {  // no sync for that long: keep only the tail
      buf_.erase(buf_.begin(), buf_.end() - kFrameLen);
    }
    return out;
  }

private:
  std::vector<uint8_t> buf_;
};

enum Side { kLeft = 0, kRight = 1 };

// Robot wheels and directions vs the board's channels. A drive mounted turned
// round (profile drive.reversed) has its left channel on the robot's right
// and its forward is the robot's backward.
struct DriveMap
{
  bool reversed = false;
  int channel(Side robot_side) const
  {
    const int same = robot_side == kLeft ? 0 : 1;
    return reversed ? 1 - same : same;
  }
  int sign(int robot_dir) const {return reversed ? -robot_dir : robot_dir;}
};

struct RampConfig
{
  double start_pwm = 150.0;     // below any break-away on the ground (in the air ~150 turns them)
  double rate = 100.0;          // PWM/s: slow, so the reading is a few PWM above the true one
  double max_pwm = 900.0;
  double hold_at_max = 0.5;     // s at max_pwm without motion: "does not move"
  int move_ticks = 4;           // ~1.2 cm: past gear backlash and 4x edge spacing
  int max_travel_ticks = 25;    // ~7 cm of any wheel: stop everything
  int wrong_way_ticks = 4;      // a driven wheel turning against its command
};

enum class Outcome { kPending, kMoved, kNoMove };

// One ramp: the given channels rise together from start_pwm; each one that
// moves is recorded at the PWM it had and switched off, the others go on.
class Trial
{
public:
  Trial(const RampConfig & cfg, std::array<int, 2> sign, std::array<int32_t, 2> start)
  : cfg_(cfg), sign_(sign), start_(start)
  {
    for (int i = 0; i < 2; ++i) {
      outcome_[i] = sign_[i] != 0 ? Outcome::kPending : Outcome::kMoved;
    }
  }

  // t: seconds since the ramp began; enc: latest encoder totals. Returns the
  // PWM per channel to send now (drive frame).
  std::array<int16_t, 2> step(double t, const std::array<int32_t, 2> & enc)
  {
    std::array<int16_t, 2> out{0, 0};
    if (!aborted_.empty()) {
      return out;
    }
    for (int i = 0; i < 2; ++i) {
      const int32_t moved = enc[i] - start_[i];
      if (std::abs(moved) > cfg_.max_travel_ticks) {
        aborted_ = "təkər " + std::to_string(std::abs(moved)) + " impuls getdi (həd " +
          std::to_string(cfg_.max_travel_ticks) + ")";
        return out;
      }
      if (sign_[i] != 0 && moved * sign_[i] <= -cfg_.wrong_way_ticks) {
        aborted_ = "təkər əmrin əksinə fırlandı (naqillər?)";
        return out;
      }
    }
    for (int i = 0; i < 2; ++i) {
      if (outcome_[i] != Outcome::kPending) {
        continue;
      }
      if ((enc[i] - start_[i]) * sign_[i] >= cfg_.move_ticks) {
        outcome_[i] = Outcome::kMoved;
        moved_at_[i] = last_pwm_[i];
        continue;
      }
      const double pwm = std::min(cfg_.max_pwm, cfg_.start_pwm + cfg_.rate * t);
      if (pwm >= cfg_.max_pwm) {
        if (at_max_since_[i] < 0.0) {
          at_max_since_[i] = t;
        } else if (t - at_max_since_[i] >= cfg_.hold_at_max) {
          outcome_[i] = Outcome::kNoMove;
          continue;
        }
      }
      last_pwm_[i] = pwm;
      out[i] = static_cast<int16_t>(std::lround(pwm * sign_[i]));
    }
    return out;
  }

  bool done() const
  {
    return !aborted_.empty() ||
           (outcome_[0] != Outcome::kPending && outcome_[1] != Outcome::kPending);
  }
  const std::string & aborted() const {return aborted_;}
  Outcome outcome(int channel) const {return outcome_[channel];}
  double moved_at(int channel) const {return moved_at_[channel];}
  // The longest the ramp can take before every channel has an answer.
  double max_duration() const
  {
    return (cfg_.max_pwm - cfg_.start_pwm) / cfg_.rate + cfg_.hold_at_max + 0.5;
  }

private:
  RampConfig cfg_;
  std::array<int, 2> sign_;
  std::array<int32_t, 2> start_;
  std::array<Outcome, 2> outcome_{};
  std::array<double, 2> moved_at_{0.0, 0.0};
  std::array<double, 2> last_pwm_{0.0, 0.0};
  std::array<double, 2> at_max_since_{-1.0, -1.0};
  std::string aborted_;
};

inline double median(std::vector<double> v)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  const std::size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

}  // namespace breakaway
