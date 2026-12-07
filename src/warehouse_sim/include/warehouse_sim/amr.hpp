// The floor robot on its route network: it turns on the spot to each edge's
// direction and drives it straight, within the edge's speed limit; gated
// edges (into and out of the I/O bay) start only once given leave. A stop
// request is honoured at the next node, as AGVs do. No ROS here: the real
// rover takes the same orders through its own navigation.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "warehouse_sim/axis.hpp"
#include "warehouse_sim/route_graph.hpp"

namespace warehouse_sim
{

struct AmrConfig
{
  double accel = 0.5;          // m/s^2
  double turn_speed = 1.0;     // rad/s
  double turn_accel = 1.0;     // rad/s^2
};

class Amr
{
public:
  enum class Mode : uint8_t {Idle = 0, Moving = 1, Waiting = 2, Docked = 3, Fault = 4};

  Amr(const RouteGraph & graph, const AmrConfig & config, const std::string & start);

  // Head for a station; false (and why) for an unknown one, no route, or busy.
  bool go(const std::string & station, std::string & why);
  // Stop at the next node.
  void cancel();
  void step(double dt);

  // Waiting in front of a gated edge for leave; the edge it waits for.
  const RouteStep * gate() const;
  void grant();

  Mode mode() const;
  bool busy() const {return !route_.empty() || turning_final_;}
  bool finished() const {return finished_;}      // the last order ended
  bool canceled() const {return canceled_;}
  void clear_finished() {finished_ = false;}
  double x() const {return x_;}
  double y() const {return y_;}
  double yaw() const;                            // -pi..pi
  double v() const {return v_;}
  double w() const {return w_;}
  const std::string & node() const;              // where it is (or last was)
  const std::string & destination() const {return dest_;}
  double remaining() const;                      // m to go
  const std::vector<RouteStep> & route() const {return route_;}
  size_t route_index() const {return idx_;}

private:
  enum class Phase : uint8_t {Gate, Turn, Drive};

  void begin_step();
  void start_turn();
  void end_step();
  void start_final_turn();

  const RouteGraph & graph_;
  AmrConfig cfg_;
  int node_;
  double x_, y_;
  double yaw_ = 0.0;           // unwrapped
  double v_ = 0.0, w_ = 0.0;
  std::vector<RouteStep> route_;
  size_t idx_ = 0;
  Phase phase_ = Phase::Turn;
  bool granted_ = false;
  bool stop_at_node_ = false;
  bool finished_ = false;
  bool canceled_ = false;
  bool turning_final_ = false;
  std::string dest_;
  std::unique_ptr<Axis> turn_;
  std::unique_ptr<Axis> drive_;
};

}  // namespace warehouse_sim
