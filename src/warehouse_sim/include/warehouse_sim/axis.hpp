// One driven axis of the stacker (travel, lift or fork): moves to a target
// with limited speed and acceleration, braking so it stops on the target
// (a trapezoidal profile, or a triangle for short moves). No ROS here.
#pragma once

namespace warehouse_sim
{

class Axis
{
public:
  Axis(double max_speed, double max_accel, double position = 0.0);

  void set_target(double target);
  // Brake to a standstill as hard as allowed; the target becomes where it stops.
  void stop();
  void step(double dt);

  double position() const {return pos_;}
  double velocity() const {return vel_;}
  double target() const {return target_;}
  bool done(double tolerance = 1e-6) const;

  // Time a move of `distance` takes from rest to rest.
  static double move_time(double distance, double max_speed, double max_accel);

private:
  double vmax_;
  double amax_;
  double pos_;
  double vel_ = 0.0;
  double target_;
};

}  // namespace warehouse_sim
