#include "warehouse_sim/stacker.hpp"

#include <cmath>

namespace warehouse_sim
{

namespace
{
constexpr double kAtRest = 1e-9;      // m/s
constexpr double kRetracted = 1e-3;   // m
}  // namespace

const char * error_text(Stacker::Error e)
{
  switch (e) {
    case Stacker::Error::None: return "ok";
    case Stacker::Error::SourceEmpty: return "source empty";
    case Stacker::Error::TargetOccupied: return "target occupied";
    case Stacker::Error::IoNotReady: return "I/O station not ready";
    case Stacker::Error::WrongItem: return "wrong item";
    case Stacker::Error::InvalidLocation: return "invalid location";
    case Stacker::Error::Interlock: return "interlock";
    case Stacker::Error::Canceled: return "canceled";
    case Stacker::Error::Fault: return "fault";
    case Stacker::Error::Busy: return "busy";
  }
  return "?";
}

Stacker::Stacker(Rack & rack, IoStation & io, const StackerConfig & config)
: rack_(rack), io_(io), cfg_(config),
  x_(config.x_speed, config.x_accel, config.park_x),
  z_(config.z_speed, config.z_accel, config.park_z),
  fork_(config.fork_speed, config.fork_accel, 0.0)
{
}

bool Stacker::valid(const Location & where) const
{
  return where.io || rack_.valid(where.column, where.level);
}

Spot Stacker::spot(const Location & where) const
{
  if (where.io) {
    return Spot{cfg_.io_x, cfg_.io_z, -cfg_.io_reach};
  }
  return Spot{rack_.cell_x(where.column), rack_.shelf_z(where.level), cfg_.rack_reach};
}

Stacker::Mode Stacker::mode() const
{
  if (faulted_) {
    return Mode::Fault;
  }
  switch (phase_) {
    case Phase::Idle: return Mode::Idle;
    case Phase::ExtendPick: case Phase::LiftPick: case Phase::RetractPick: return Mode::Picking;
    case Phase::ExtendPlace: case Phase::LowerPlace: case Phase::RetractPlace: return Mode::Placing;
    default: return Mode::Moving;
  }
}

const char * Stacker::phase_name() const
{
  switch (phase_) {
    case Phase::Idle: return "idle";
    case Phase::Retract: case Phase::ToSource: return "to_source";
    case Phase::ExtendPick: case Phase::LiftPick: case Phase::RetractPick: return "picking";
    case Phase::ToTarget: return "to_target";
    case Phase::ExtendPlace: case Phase::LowerPlace: case Phase::RetractPlace: return "placing";
    case Phase::Stopping: return "stopping";
  }
  return "?";
}

Stacker::Error Stacker::check_source(std::string & why) const
{
  const std::string have = source_.io ? io_.item : rack_.at(source_.column, source_.level).item;
  if (source_.io) {
    if (!io_.rover_docked) {
      why = "no rover docked in the I/O bay";
      return Error::IoNotReady;
    }
    if (!io_.box_present) {
      why = "no box on the rover's deck";
      return Error::SourceEmpty;
    }
  } else if (!rack_.at(source_.column, source_.level).occupied) {
    why = "the source cell is empty";
    return Error::SourceEmpty;
  }
  if (!expected_.empty() && have != expected_) {
    why = "expected " + expected_ + ", found " + (have.empty() ? std::string("no id") : have);
    return Error::WrongItem;
  }
  return Error::None;
}

Stacker::Error Stacker::check_target(std::string & why) const
{
  if (target_.io) {
    if (!io_.rover_docked) {
      why = "no rover docked in the I/O bay";
      return Error::IoNotReady;
    }
    if (io_.box_present) {
      why = "the rover's deck is not empty";
      return Error::TargetOccupied;
    }
  } else if (rack_.at(target_.column, target_.level).occupied) {
    why = "the target cell is occupied";
    return Error::TargetOccupied;
  }
  return Error::None;
}

Stacker::Error Stacker::start(
  const Location & source, const Location & target, const std::string & item)
{
  if (busy()) {
    message_ = "an order is running";
    return Error::Busy;
  }
  if (faulted_) {
    message_ = "fault not reset: " + message_;
    return Error::Fault;
  }
  const bool same = source.io == target.io &&
    (source.io || (source.column == target.column && source.level == target.level));
  if (!valid(source) || !valid(target) || same) {
    message_ = "invalid source or target";
    return Error::InvalidLocation;
  }
  source_ = source;
  target_ = target;
  expected_ = item;
  std::string why;
  Error e = Error::None;
  if (carrying_) {
    // A box left on the forks by a stopped order goes to this order's target.
    if (!expected_.empty() && item_ != expected_) {
      why = "expected " + expected_ + " on the forks, carrying " + item_;
      e = Error::WrongItem;
    }
  } else {
    e = check_source(why);
  }
  if (e == Error::None) {
    e = check_target(why);
  }
  if (e != Error::None) {
    message_ = why;
    return e;
  }
  error_ = Error::None;
  message_.clear();
  finished_ = false;
  elapsed_ = 0.0;
  after_retract_ = carrying_ ? Phase::ToTarget : Phase::ToSource;
  set_phase(std::abs(fork_.position()) > kRetracted ? Phase::Retract : after_retract_);
  return Error::None;
}

void Stacker::set_phase(Phase p)
{
  phase_ = p;
  const Spot s = spot(source_);
  const Spot t = spot(target_);
  switch (p) {
    case Phase::Idle:
      break;
    case Phase::Retract:
      fork_.set_target(0.0);
      break;
    case Phase::ToSource:
      x_.set_target(s.x);
      z_.set_target(s.surface - cfg_.clearance);
      break;
    case Phase::ExtendPick:
      fork_.set_target(s.reach);
      break;
    case Phase::LiftPick:
      z_.set_target(s.surface + cfg_.lift);
      break;
    case Phase::RetractPick:
    case Phase::RetractPlace:
      fork_.set_target(0.0);
      break;
    case Phase::ToTarget:
      x_.set_target(t.x);
      z_.set_target(t.surface + cfg_.lift);
      break;
    case Phase::ExtendPlace:
      fork_.set_target(t.reach);
      break;
    case Phase::LowerPlace:
      z_.set_target(t.surface - cfg_.clearance);
      break;
    case Phase::Stopping:
      x_.stop();
      z_.stop();
      fork_.stop();
      break;
  }
}

void Stacker::fail(Error e, const std::string & why)
{
  error_ = e;
  message_ = why;
  if (e == Error::Interlock || e == Error::Fault) {
    faulted_ = true;
  }
  set_phase(Phase::Stopping);
}

void Stacker::cancel()
{
  if (busy() && phase_ != Phase::Stopping) {
    fail(Error::Canceled, "order canceled");
  }
}

bool Stacker::reset()
{
  if (busy() || !faulted_) {
    return false;
  }
  faulted_ = false;
  error_ = Error::None;
  message_.clear();
  // The bay as it is now is the reference while the forks come back out.
  bay_docked_ = io_.rover_docked;
  was_in_bay_ = fork_in_bay();
  return true;
}

bool Stacker::axes_done() const
{
  return x_.done() && z_.done() && fork_.done();
}

void Stacker::step(double dt)
{
  if (busy()) {
    elapsed_ += dt;
  }
  // Interlock: while the forks are in the bay, the rover must stay as it was
  // when they went in (docked and still). The forks under a moving rover's
  // deck, or reaching for a rover that left, is the accident to prevent.
  const bool in_bay = fork_in_bay();
  if (in_bay && !was_in_bay_) {
    bay_docked_ = io_.rover_docked;
  }
  was_in_bay_ = in_bay;
  // (A rover docking into a bay with the forks in it is the rover side's to
  // refuse: IoState.fork_in_bay.)
  const bool running = busy() && phase_ != Phase::Stopping;
  if (in_bay && running && io_.rover_docked != bay_docked_) {
    fail(Error::Interlock, "the rover moved while the forks were in the I/O bay");
  }

  x_.step(dt);
  z_.step(dt);
  fork_.step(dt);

  if (phase_ == Phase::Stopping) {
    const bool still = std::abs(x_.velocity()) <= kAtRest && std::abs(z_.velocity()) <= kAtRest &&
      std::abs(fork_.velocity()) <= kAtRest;
    if (still) {
      phase_ = Phase::Idle;
      finished_ = true;
    }
    return;
  }
  if (phase_ == Phase::Idle || !axes_done()) {
    return;
  }

  std::string why;
  Error e = Error::None;
  switch (phase_) {
    case Phase::Retract:
      set_phase(after_retract_);
      break;
    case Phase::ToSource:
      // Check again on arrival: the source may have changed on the way.
      e = check_source(why);
      if (e != Error::None) {
        fail(e, why);
      } else {
        set_phase(Phase::ExtendPick);
      }
      break;
    case Phase::ExtendPick:
      set_phase(Phase::LiftPick);
      break;
    case Phase::LiftPick:
      // The box is on the forks now.
      if (source_.io) {
        item_ = io_.item;
        io_.box_present = false;
        io_.item.clear();
      } else {
        Cell & c = rack_.at(source_.column, source_.level);
        item_ = c.item;
        c = Cell{};
      }
      carrying_ = true;
      set_phase(Phase::RetractPick);
      break;
    case Phase::RetractPick:
      set_phase(Phase::ToTarget);
      break;
    case Phase::ToTarget:
      e = check_target(why);
      if (e != Error::None) {
        fail(e, why);   // the box stays on the forks
      } else {
        set_phase(Phase::ExtendPlace);
      }
      break;
    case Phase::ExtendPlace:
      set_phase(Phase::LowerPlace);
      break;
    case Phase::LowerPlace:
      if (target_.io) {
        io_.box_present = true;
        io_.item = item_;
      } else {
        Cell & c = rack_.at(target_.column, target_.level);
        c.occupied = true;
        c.item = item_;
      }
      carrying_ = false;
      last_item_ = item_;
      item_.clear();
      set_phase(Phase::RetractPlace);
      break;
    case Phase::RetractPlace:
      phase_ = Phase::Idle;
      error_ = Error::None;
      message_ = "ok";
      finished_ = true;
      break;
    case Phase::Idle:
    case Phase::Stopping:
      break;
  }
}

}  // namespace warehouse_sim
