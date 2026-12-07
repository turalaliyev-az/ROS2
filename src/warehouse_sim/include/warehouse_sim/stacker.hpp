// The stacker: a mast travelling on a rail in the aisle in front of the rack,
// a carriage lifting along it and telescopic forks reaching into the rack
// (+y) or into the I/O bay on the other side of the aisle (-y). It moves one
// box per order, source to target, and checks every step against what is
// really there. No ROS here: the same logic runs in the simulator and, with
// real drives behind the axes, on the machine.
#pragma once

#include <cstdint>
#include <string>

#include "warehouse_sim/axis.hpp"
#include "warehouse_sim/rack.hpp"

namespace warehouse_sim
{

// The bay at the aisle's front end where the rover docks.
struct IoStation
{
  bool rover_docked = false;   // in the bay and standing still
  bool box_present = false;
  std::string item;
};

struct StackerConfig
{
  double rail_y = -0.45;       // the mast's centre line (aisle centre), warehouse y
  double io_x = -0.60;         // the I/O bay, in front of column 0's side
  double io_z = 0.40;          // the rover's deck surface (m)
  double rack_reach = 0.675;   // fork extension to a stored box's centre (rack side)
  double io_reach = 0.60;      // ... to the box's centre on the rover (I/O side)
  double clearance = 0.02;     // forks below a box's bottom when sliding under it
  double lift = 0.03;          // a picked box is lifted this far clear
  double x_speed = 2.0, x_accel = 1.0;      // travel (m/s, m/s^2)
  double z_speed = 1.0, z_accel = 1.0;      // lift
  double fork_speed = 0.5, fork_accel = 1.0;
  double park_x = -0.60;       // where it waits (in front of the I/O bay)
  double park_z = 0.40;
};

// Where a location puts the forks: travel x, fork height for the box resting
// there (surface), and the fork's reach (signed).
struct Spot
{
  double x = 0.0;
  double surface = 0.0;
  double reach = 0.0;
};

class Stacker
{
public:
  enum class Mode : uint8_t {Idle = 0, Moving = 1, Picking = 2, Placing = 3, Fault = 4};
  enum class Error : uint8_t
  {
    None = 0, SourceEmpty = 1, TargetOccupied = 2, IoNotReady = 3, WrongItem = 4,
    InvalidLocation = 5, Interlock = 6, Canceled = 7, Fault = 8, Busy = 9
  };
  struct Location
  {
    bool io = false;
    int column = 0;
    int level = 0;
  };

  Stacker(Rack & rack, IoStation & io, const StackerConfig & config);

  // Start an order. Error::None: accepted; anything else: refused, nothing moves.
  Error start(const Location & source, const Location & target, const std::string & item);
  // Advance the simulation by dt seconds (axes, phases, checks).
  void step(double dt);
  // Stop the order: the axes brake; a box on the forks stays on them.
  void cancel();
  // Clear a fault once the cause is gone (an operator's acknowledgement).
  bool reset();

  bool busy() const {return phase_ != Phase::Idle;}
  Mode mode() const;
  Error error() const {return error_;}
  const std::string & message() const {return message_;}
  const char * phase_name() const;
  bool finished() const {return finished_;}   // the last order ended (see error())
  void clear_finished() {finished_ = false;}

  double x() const {return x_.position();}
  double z() const {return z_.position();}
  double fork() const {return fork_.position();}
  double vx() const {return x_.velocity();}
  double vz() const {return z_.velocity();}
  bool carrying() const {return carrying_;}
  const std::string & item() const {return item_;}
  const std::string & last_item() const {return last_item_;}
  bool fork_in_bay() const {return fork_.position() < -1e-3;}
  double elapsed() const {return elapsed_;}
  // The running (or last) order's source and target.
  const Location & source() const {return source_;}
  const Location & target() const {return target_;}

  Spot spot(const Location & where) const;
  bool valid(const Location & where) const;

private:
  enum class Phase : uint8_t
  {
    Idle, Retract, ToSource, ExtendPick, LiftPick, RetractPick, ToTarget, ExtendPlace,
    LowerPlace, RetractPlace, Stopping
  };

  void set_phase(Phase p);
  void fail(Error e, const std::string & why);
  bool axes_done() const;
  Error check_source(std::string & why) const;
  Error check_target(std::string & why) const;

  Rack & rack_;
  IoStation & io_;
  StackerConfig cfg_;
  Axis x_;
  Axis z_;
  Axis fork_;
  Phase phase_ = Phase::Idle;
  Phase after_retract_ = Phase::ToSource;   // where an order goes once the forks are in
  bool was_in_bay_ = false;
  bool bay_docked_ = false;                  // the rover's state when the forks went in
  Location source_;
  Location target_;
  std::string expected_;
  bool carrying_ = false;
  std::string item_;
  std::string last_item_;
  Error error_ = Error::None;
  std::string message_;
  bool faulted_ = false;
  bool finished_ = false;
  double elapsed_ = 0.0;
};

const char * error_text(Stacker::Error e);

}  // namespace warehouse_sim
