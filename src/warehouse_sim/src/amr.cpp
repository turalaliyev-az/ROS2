#include "warehouse_sim/amr.hpp"

#include <cmath>

namespace warehouse_sim
{

namespace
{
constexpr double kTurnTol = 1e-3;   // rad: no turn needed below this

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
}  // namespace

Amr::Amr(const RouteGraph & graph, const AmrConfig & config, const std::string & start)
: graph_(graph), cfg_(config), node_(graph.find(start))
{
  if (node_ < 0) {
    node_ = 0;
  }
  const GraphNode & n = graph_.node(node_);
  x_ = n.x;
  y_ = n.y;
  yaw_ = std::isnan(n.heading) ? 0.0 : n.heading;
}

double Amr::yaw() const
{
  return wrap(yaw_);
}

const std::string & Amr::node() const
{
  return graph_.node(node_).name;
}

Amr::Mode Amr::mode() const
{
  if (busy()) {
    return (!turning_final_ && phase_ == Phase::Gate && idx_ < route_.size()) ? Mode::Waiting :
           Mode::Moving;
  }
  return node() == "io" ? Mode::Docked : Mode::Idle;
}

bool Amr::go(const std::string & station, std::string & why)
{
  if (busy()) {
    why = "the robot is on its way";
    return false;
  }
  const int to = graph_.find(station);
  if (to < 0) {
    why = "no station " + station;
    return false;
  }
  dest_ = station;
  finished_ = false;
  canceled_ = false;
  stop_at_node_ = false;
  if (to == node_) {
    start_final_turn();
    if (!turning_final_) {
      finished_ = true;
    }
    return true;
  }
  route_ = graph_.route(node_, to);
  if (route_.empty()) {
    why = "no route to " + station;
    return false;
  }
  idx_ = 0;
  begin_step();
  return true;
}

void Amr::cancel()
{
  if (busy()) {
    stop_at_node_ = true;
  }
}

const RouteStep * Amr::gate() const
{
  if (!turning_final_ && idx_ < route_.size() && phase_ == Phase::Gate) {
    return &route_[idx_];
  }
  return nullptr;
}

void Amr::grant()
{
  if (gate() != nullptr) {
    granted_ = true;
  }
}

void Amr::begin_step()
{
  granted_ = false;
  if (route_[idx_].gated) {
    phase_ = Phase::Gate;
  } else {
    start_turn();
  }
}

void Amr::start_turn()
{
  // Face along the edge (backwards on a reverse edge: the nose stays where it was).
  const RouteStep & s = route_[idx_];
  const double travel = std::atan2(s.y1 - s.y0, s.x1 - s.x0);
  const double facing = s.reverse ? travel + M_PI : travel;
  phase_ = Phase::Turn;
  turn_ = std::make_unique<Axis>(cfg_.turn_speed, cfg_.turn_accel, yaw_);
  turn_->set_target(yaw_ + wrap(facing - yaw_));
}

void Amr::end_step()
{
  node_ = graph_.edges()[static_cast<size_t>(route_[idx_].edge)].to;
  ++idx_;
  if (idx_ >= route_.size() || stop_at_node_) {
    const bool stopped = stop_at_node_ && idx_ < route_.size();
    route_.clear();
    idx_ = 0;
    if (stopped) {
      canceled_ = true;
      finished_ = true;
    } else {
      start_final_turn();
      finished_ = !turning_final_;
    }
    return;
  }
  begin_step();
}

void Amr::start_final_turn()
{
  const double h = graph_.node(node_).heading;
  turning_final_ = !std::isnan(h) && std::abs(wrap(h - yaw_)) > kTurnTol;
  if (turning_final_) {
    turn_ = std::make_unique<Axis>(cfg_.turn_speed, cfg_.turn_accel, yaw_);
    turn_->set_target(yaw_ + wrap(h - yaw_));
  }
}

double Amr::remaining() const
{
  double r = 0.0;
  for (size_t i = idx_; i < route_.size(); ++i) {
    const RouteStep & s = route_[i];
    r += std::hypot(s.x1 - s.x0, s.y1 - s.y0);
  }
  if (idx_ < route_.size() && phase_ == Phase::Drive && drive_) {
    r -= drive_->position();
  }
  return r;
}

void Amr::step(double dt)
{
  v_ = 0.0;
  w_ = 0.0;
  if (turning_final_) {
    turn_->step(dt);
    yaw_ = turn_->position();
    w_ = turn_->velocity();
    if (turn_->done()) {
      turning_final_ = false;
      finished_ = true;
    }
    return;
  }
  if (route_.empty()) {
    return;
  }
  const RouteStep & s = route_[idx_];
  switch (phase_) {
    case Phase::Gate:
      if (stop_at_node_) {
        // Asked to stop while waiting at a node: stop here.
        route_.clear();
        idx_ = 0;
        canceled_ = true;
        finished_ = true;
        return;
      }
      if (granted_) {
        start_turn();
      }
      return;
    case Phase::Turn:
      turn_->step(dt);
      yaw_ = turn_->position();
      w_ = turn_->velocity();
      if (turn_->done()) {
        phase_ = Phase::Drive;
        drive_ = std::make_unique<Axis>(s.max_speed, cfg_.accel, 0.0);
        drive_->set_target(std::hypot(s.x1 - s.x0, s.y1 - s.y0));
      }
      return;
    case Phase::Drive: {
        drive_->step(dt);
        const double len = std::hypot(s.x1 - s.x0, s.y1 - s.y0);
        const double f = len > 0.0 ? drive_->position() / len : 1.0;
        x_ = s.x0 + f * (s.x1 - s.x0);
        y_ = s.y0 + f * (s.y1 - s.y0);
        v_ = s.reverse ? -drive_->velocity() : drive_->velocity();
        if (drive_->done()) {
          x_ = s.x1;
          y_ = s.y1;
          end_step();
        }
        return;
      }
  }
}

}  // namespace warehouse_sim
