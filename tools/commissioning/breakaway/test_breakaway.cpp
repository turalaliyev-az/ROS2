// Tests for breakaway.hpp (no board needed): make test
#include <cstdio>
#include <vector>

#include "breakaway.hpp"

using namespace breakaway;

static int failures = 0;
#define CHECK(cond) do { \
    if (!(cond)) {std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures;} \
} while (0)

static std::vector<uint8_t> telemetry(int32_t l, int32_t r, int16_t gz_tenths, uint8_t type = kTelemetry)
{
  std::vector<uint8_t> f(kFrameLen, 0);
  f[0] = kSync;
  f[1] = type;
  f[12] = static_cast<uint8_t>(gz_tenths & 0xFF);
  f[13] = static_cast<uint8_t>((gz_tenths >> 8) & 0xFF);
  for (int k = 0; k < 4; ++k) {
    f[20 + k] = static_cast<uint8_t>((static_cast<uint32_t>(l) >> (8 * k)) & 0xFF);
    f[24 + k] = static_cast<uint8_t>((static_cast<uint32_t>(r) >> (8 * k)) & 0xFF);
  }
  uint8_t chk = 0;
  for (std::size_t k = 2; k < kFrameLen - 1; ++k) {
    chk ^= f[k];
  }
  f[kFrameLen - 1] = chk;
  return f;
}

static void test_pwm_frame()
{
  const auto f = pwm_frame(-300, 450);
  CHECK(f[0] == 0xCC && f[1] == 0x35);
  CHECK(f[2] == 0xD4 && f[3] == 0xFE);   // -300 = 0xFED4
  CHECK(f[4] == 0xC2 && f[5] == 0x01);   // 450 = 0x01C2
  CHECK(f[6] == (0xD4 ^ 0xFE ^ 0xC2 ^ 0x01));
}

static void test_parser()
{
  FrameParser p;
  // Noise, a status frame, then telemetry split across two reads.
  std::vector<uint8_t> s{0x00, 0xAA, 0x13};
  const auto st = telemetry(1, 2, 3, 0x57);
  s.insert(s.end(), st.begin(), st.end());
  const auto t = telemetry(1234, -5678, -123);
  s.insert(s.end(), t.begin(), t.end());
  auto got = p.feed(s.data(), s.size() - 10);
  CHECK(got.empty());
  got = p.feed(s.data() + s.size() - 10, 10);
  CHECK(got.size() == 1);
  if (got.size() == 1) {
    CHECK(got[0].enc[0] == 1234 && got[0].enc[1] == -5678);
    CHECK(got[0].gyro_z > -12.31 && got[0].gyro_z < -12.29);
  }
  // A corrupted checksum is not a frame; the next good one is.
  auto bad = telemetry(7, 7, 0);
  bad[22] ^= 0x40;
  const auto good = telemetry(8, 9, 0);
  bad.insert(bad.end(), good.begin(), good.end());
  got = p.feed(bad.data(), bad.size());
  CHECK(got.size() == 1 && got[0].enc[0] == 8 && got[0].enc[1] == 9);
}

static void test_drive_map()
{
  DriveMap straight{false}, turned{true};
  CHECK(straight.channel(kLeft) == 0 && straight.channel(kRight) == 1);
  CHECK(straight.sign(1) == 1 && straight.sign(-1) == -1);
  // Turned round: the robot's left wheel is the drive's right channel and
  // robot forward is drive backward (motor_bridge to_robot_frame).
  CHECK(turned.channel(kLeft) == 1 && turned.channel(kRight) == 0);
  CHECK(turned.sign(1) == -1);
}

static void test_ramp_records_the_pwm_that_moved_it()
{
  RampConfig cfg;   // 150 + 100/s
  Trial tr(cfg, {1, 0}, {1000, 50});
  auto out = tr.step(0.0, {1000, 50});
  CHECK(out[0] == 150 && out[1] == 0);
  out = tr.step(4.0, {1000, 50});
  CHECK(out[0] == 550);
  out = tr.step(4.02, {1003, 50});   // 3 ticks: not yet
  CHECK(out[0] == 552 && !tr.done());
  out = tr.step(4.04, {1004, 50});   // 4 ticks: moved under the 552 just sent
  CHECK(out[0] == 0 && tr.done() && tr.aborted().empty());
  CHECK(tr.outcome(0) == Outcome::kMoved && tr.moved_at(0) == 552.0);
}

static void test_ramp_backwards_on_the_other_channel()
{
  RampConfig cfg;
  Trial tr(cfg, {0, -1}, {0, 0});
  auto out = tr.step(1.0, {0, 0});
  CHECK(out[0] == 0 && out[1] == -250);
  out = tr.step(1.02, {0, -4});
  CHECK(tr.done() && tr.outcome(1) == Outcome::kMoved && tr.moved_at(1) == 250.0);
}

static void test_wheel_that_never_moves()
{
  RampConfig cfg;
  cfg.max_pwm = 300;
  Trial tr(cfg, {1, 0}, {0, 0});
  CHECK(tr.step(1.5, {0, 0})[0] == 300);   // reaches the top
  CHECK(tr.step(1.9, {0, 0})[0] == 300);   // held there
  const auto out = tr.step(2.01, {0, 0});  // 0.5 s at the top
  CHECK(out[0] == 0 && tr.done() && tr.outcome(0) == Outcome::kNoMove);
}

static void test_both_wheels_each_recorded()
{
  RampConfig cfg;
  Trial tr(cfg, {1, 1}, {0, 0});
  tr.step(2.0, {0, 0});                      // both at 350
  auto out = tr.step(2.02, {0, 5});          // right moved first
  CHECK(out[1] == 0 && out[0] == 352 && !tr.done());
  CHECK(tr.moved_at(1) == 350.0);
  out = tr.step(3.0, {0, 6});                // left goes on rising
  CHECK(out[0] == 450 && out[1] == 0);
  out = tr.step(3.02, {4, 6});
  CHECK(tr.done() && tr.moved_at(0) == 450.0);
}

static void test_wrong_way_stops_everything()
{
  RampConfig cfg;
  Trial tr(cfg, {1, 1}, {0, 0});
  tr.step(1.0, {0, 0});
  const auto out = tr.step(1.02, {0, -4});
  CHECK(out[0] == 0 && out[1] == 0 && tr.done() && !tr.aborted().empty());
}

static void test_travel_limit_includes_the_undriven_wheel()
{
  RampConfig cfg;
  Trial tr(cfg, {1, 0}, {0, 0});
  tr.step(1.0, {2, 0});
  const auto out = tr.step(1.02, {2, -26});   // dragged along by the pivot
  CHECK(out[0] == 0 && tr.done() && !tr.aborted().empty());
  // Even after it stops, nothing more is sent.
  CHECK(tr.step(1.04, {2, 0})[0] == 0);
}

static void test_median()
{
  CHECK(median({3, 1, 2}) == 2.0);
  CHECK(median({4, 1, 2, 3}) == 2.5);
  CHECK(std::isnan(median({})));
}

int main()
{
  test_pwm_frame();
  test_parser();
  test_drive_map();
  test_ramp_records_the_pwm_that_moved_it();
  test_ramp_backwards_on_the_other_channel();
  test_wheel_that_never_moves();
  test_both_wheels_each_recorded();
  test_wrong_way_stops_everything();
  test_travel_limit_includes_the_undriven_wheel();
  test_median();
  std::printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures ? 1 : 0;
}
