#include "warehouse_sim/axis.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace warehouse_sim
{

Axis::Axis(double max_speed, double max_accel, double position)
: vmax_(max_speed), amax_(max_accel), pos_(position), target_(position)
{
  if (!(max_speed > 0.0) || !(max_accel > 0.0)) {
    throw std::invalid_argument("axis: speed and acceleration must be positive");
  }
}

void Axis::set_target(double target)
{
  target_ = target;
}

void Axis::stop()
{
  // Where it comes to rest braking at full deceleration.
  const double brake = vel_ * vel_ / (2.0 * amax_);
  target_ = pos_ + (vel_ >= 0.0 ? brake : -brake);
}

bool Axis::done(double tolerance) const
{
  return std::abs(target_ - pos_) <= tolerance && std::abs(vel_) <= 1e-9;
}

void Axis::step(double dt)
{
  if (dt <= 0.0) {
    return;
  }
  const double d = target_ - pos_;
  const double dir = (d > 0.0) ? 1.0 : (d < 0.0 ? -1.0 : 0.0);
  // The fastest speed for this step from which braking at amax still stops
  // on the target, the step's own travel included (v dt + v^2 / 2a <= d):
  // the discrete form of sqrt(2 a d), which would creep in at the end.
  const double adt = amax_ * dt;
  const double v_stop = -adt + std::sqrt(adt * adt + 2.0 * amax_ * std::abs(d));
  const double v_want = dir * std::min(vmax_, v_stop);
  const double v_new = vel_ + std::clamp(v_want - vel_, -adt, adt);
  const double p_new = pos_ + v_new * dt;
  // Reaching (or passing) the target this step at a crawl: stop on it. A
  // fast axis whose target jumped behind it overshoots and comes back.
  const bool reached = (target_ - p_new) * d <= 0.0;
  if (reached && std::abs(v_new) <= 2.0 * adt + 1e-9) {
    pos_ = target_;
    vel_ = 0.0;
    return;
  }
  pos_ = p_new;
  vel_ = v_new;
}

double Axis::move_time(double distance, double max_speed, double max_accel)
{
  const double d = std::abs(distance);
  const double d_ramp = max_speed * max_speed / max_accel;   // up and down to full speed
  if (d <= d_ramp) {
    return 2.0 * std::sqrt(d / max_accel);
  }
  return 2.0 * max_speed / max_accel + (d - d_ramp) / max_speed;
}

}  // namespace warehouse_sim
