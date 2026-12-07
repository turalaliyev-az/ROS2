// The warehouse manager's order flow: what the floor robot and the stacker do
// for each order, one order at a time. No ROS here: the machines are behind
// Ports, each request ending later with an on_*() call (the ROS node wires them
// to the actions; the tests to fakes).
//
//   inbound    rover to receiving -> box put on its deck -> rover to the I/O bay
//              -> the free cell reached soonest from the bay (k-d tree; reserved
//              so no other order takes it) -> stacker: bay -> cell
//   outbound   the box's cell (hash lookup) -> rover to the I/O bay, deck empty
//              -> stacker: cell -> bay -> rover to dispatch -> box taken off
//
// With nothing to do the rover goes to its park spot. The rack's own state is
// the truth: on_rack() brings the index (and the records) in line with it.
//
// The rover refusing or failing its first trip of an order (nothing moved yet:
// the box still at receiving, or still in the rack) puts the order back at the
// queue's head, up to kAttempts tries; after any rover failure the engine
// waits kRetryAfter before it asks the rover for anything again.
//
// With operator_confirm, a person confirms on the panel that the box has been
// put on the rover at receiving / taken off it at dispatch (confirm()); without
// it that is taken as done when the rover gets there (the simulation).
#pragma once

#include <deque>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "warehouse_manager/inventory.hpp"
#include "warehouse_manager/types.hpp"
#include "warehouse_sim/rack.hpp"
#include "warehouse_sim/rack_index.hpp"

namespace warehouse_manager
{

struct Ports
{
  std::function<void(const std::string & station)> amr_go;                  // -> on_amr()
  std::function<void(bool box, const std::string & item)> set_deck;         // -> on_deck()
  std::function<void(const Loc & from, const Loc & to, const std::string & item)> transfer;
  std::function<double()> now;                                              // unix seconds
};

class Engine
{
public:
  enum class Step
  {
    Idle, ToReceiving, Loading, ToIo, Transferring, ToDispatch, Unloading, ToPark
  };

  Engine(
    const warehouse_sim::RackGeometry & geometry, const warehouse_sim::TravelModel & model,
    double io_x, double io_z, Inventory & inventory, Ports ports);

  bool submit(OrderType type, std::string item, uint32_t & id, std::string & why);
  bool cancel(uint32_t id, std::string & why);           // queued orders only

  void on_rack(const std::vector<CellRecord> & cells);   // what the rack holds
  void on_amr(bool ok, const std::string & why);
  void on_deck(bool ok, const std::string & why);
  void on_transfer(bool ok, const std::string & why);
  void tick();                                           // start what can start

  void set_operator_confirm(bool on) {operator_confirm_ = on;}
  bool awaiting_operator() const {return awaiting_operator_;}
  bool confirm(std::string & why);                       // the operator: box on / off the deck

  static constexpr int kAttempts = 3;
  static constexpr double kRetryAfter = 5.0;             // s

  const std::deque<Order> & queue() const {return queue_;}
  const Order * running() const {return running_ ? running_.get() : nullptr;}
  const std::deque<Order> & history() const {return history_;}   // newest first
  Step step() const {return step_;}
  const char * step_text() const;
  bool reserved(int column, int level) const;
  const warehouse_sim::RackIndex & index() const {return *index_;}
  bool has_rack() const {return has_rack_;}

private:
  void start_next();
  void begin(Step s);
  void finish(OrderState state, const std::string & message);
  void apply_cell(int column, int level);
  bool queued_item(const std::string & item) const;

  warehouse_sim::Rack rack_;
  std::unique_ptr<warehouse_sim::RackIndex> index_;
  double io_x_, io_z_;
  Inventory & inv_;
  Ports ports_;
  std::deque<Order> queue_;
  std::unique_ptr<Order> running_;
  std::deque<Order> history_;
  Step step_ = Step::Idle;
  bool waiting_ = false;          // a request to a machine is outstanding
  bool parked_ = false;
  bool operator_confirm_ = false;
  bool awaiting_operator_ = false;
  double hold_until_ = 0.0;       // no new rover trip before this (after a rover failure)
  int attempts_ = 0;              // the running order's tries at its first trip
  uint32_t running_id_ = 0;
  bool has_rack_ = false;
  std::set<int> reserved_;        // cells promised to inbound boxes on their way
  uint32_t next_id_ = 1;
  int next_item_ = 1;
};

}  // namespace warehouse_manager
