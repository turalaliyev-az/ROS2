#include <gtest/gtest.h>

#include <cstdio>
#include <string>
#include <unistd.h>
#include <vector>

#include "warehouse_manager/inventory.hpp"
#include "warehouse_manager/order_engine.hpp"
#include "warehouse_sim/rack.hpp"

using warehouse_manager::CellRecord;
using warehouse_manager::Engine;
using warehouse_manager::Inventory;
using warehouse_manager::Loc;
using warehouse_manager::OrderState;
using warehouse_manager::OrderType;
using warehouse_manager::Ports;

namespace
{

constexpr double kIoX = -0.60, kIoZ = 0.40;

struct Calls
{
  std::vector<std::string> log;      // "go receiving", "deck 1 KLT-..", "transfer io->3,0 KLT-.."
  Loc from, to;
  double t = 1000.0;
};

Ports fake_ports(Calls & calls)
{
  Ports p;
  p.amr_go = [&calls](const std::string & s) {calls.log.push_back("go " + s);};
  p.set_deck = [&calls](bool box, const std::string & item) {
      calls.log.push_back(std::string("deck ") + (box ? "1 " : "0 ") + item);
    };
  p.transfer = [&calls](const Loc & from, const Loc & to, const std::string & item) {
      calls.from = from;
      calls.to = to;
      auto name = [](const Loc & l) {
          return l.io ? std::string("io") : std::to_string(l.column) + "," +
                 std::to_string(l.level);
        };
      calls.log.push_back("transfer " + name(from) + "->" + name(to) + " " + item);
    };
  p.now = [&calls] {return calls.t += 1.0;};
  return p;
}

std::vector<CellRecord> rack_cells(warehouse_sim::Rack & rack)
{
  std::vector<CellRecord> cells;
  for (int l = 0; l < rack.geometry().levels; ++l) {
    for (int c = 0; c < rack.geometry().columns; ++c) {
      cells.push_back(CellRecord{c, l, rack.at(c, l).occupied, rack.at(c, l).item});
    }
  }
  return cells;
}

struct Fixture
{
  warehouse_sim::Rack rack{warehouse_sim::RackGeometry{}};
  Inventory inv{":memory:"};
  Calls calls;
  Engine engine{warehouse_sim::RackGeometry{}, warehouse_sim::TravelModel{}, kIoX, kIoZ, inv,
    fake_ports(calls)};

  explicit Fixture(double fill = 0.8)
  {
    rack.fill(fill, 1);
    engine.on_rack(rack_cells(rack));
  }
  const std::string & last() const {return calls.log.back();}
};

}  // namespace

TEST(Engine, InboundFromReceivingIntoTheNearestFreeCell)
{
  Fixture f;
  uint32_t id = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "", id, why)) << why;
  const std::string item = f.engine.queue().front().item;
  EXPECT_EQ(item.rfind("KLT-", 0), 0u);
  int c = -1, l = -1;
  EXPECT_FALSE(f.engine.index().find_item(item, c, l));   // a new name
  f.engine.tick();
  EXPECT_EQ(f.last(), "go receiving");
  f.engine.on_amr(true, "");
  EXPECT_EQ(f.last(), "deck 1 " + item);
  f.engine.on_deck(true, "");
  EXPECT_EQ(f.last(), "go io");
  f.engine.on_amr(true, "");
  // The stacker gets bay -> a cell, promised to this box until the rack shows it there.
  ASSERT_TRUE(f.calls.from.io);
  ASSERT_FALSE(f.calls.to.io);
  EXPECT_TRUE(f.engine.reserved(f.calls.to.column, f.calls.to.level));
  EXPECT_FALSE(f.rack.at(f.calls.to.column, f.calls.to.level).occupied);
  f.engine.on_transfer(true, "");
  ASSERT_EQ(f.engine.running(), nullptr);
  EXPECT_EQ(f.engine.history().front().state, OrderState::Done);
  warehouse_manager::BoxRecord b;
  ASSERT_TRUE(f.inv.box(item, b));
  EXPECT_EQ(b.state, "stored");
  EXPECT_EQ(b.column, f.calls.to.column);
  // Nothing left to do: to the park spot.
  f.engine.tick();
  EXPECT_EQ(f.last(), "go park");
}

TEST(Engine, TheChosenCellIsTheQuickestFreeOne)
{
  Fixture f;
  // Expected: the free cell nearest in stacker time from the bay, before any reservation.
  const auto expect = f.engine.index().nearest_brute(kIoX, kIoZ, false);
  uint32_t id = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "NEW-1", id, why));
  f.engine.tick();
  f.engine.on_amr(true, "");
  f.engine.on_deck(true, "");
  f.engine.on_amr(true, "");
  EXPECT_EQ(f.calls.to.column, expect.column);
  EXPECT_EQ(f.calls.to.level, expect.level);
}

TEST(Engine, TwoInboundBoxesNeverGetTheSameCell)
{
  Fixture f;
  uint32_t id = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "A", id, why));
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "B", id, why));
  std::vector<std::pair<int, int>> cells;
  for (int k = 0; k < 2; ++k) {
    f.engine.tick();
    f.engine.on_amr(true, "");
    f.engine.on_deck(true, "");
    f.engine.on_amr(true, "");
    cells.emplace_back(f.calls.to.column, f.calls.to.level);
    // Done, but the rack has not reported the box yet: the cell stays promised.
    f.engine.on_transfer(true, "");
  }
  EXPECT_NE(cells[0], cells[1]);
}

TEST(Engine, OutboundFromItsCellToDispatch)
{
  Fixture f;
  // A box that is in the rack.
  std::string item;
  int c0 = -1, l0 = -1;
  for (int l = 9; l >= 0 && item.empty(); --l) {
    for (int c = 9; c >= 0 && item.empty(); --c) {
      if (f.rack.at(c, l).occupied) {
        item = f.rack.at(c, l).item;
        c0 = c;
        l0 = l;
      }
    }
  }
  uint32_t id = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Outbound, item, id, why)) << why;
  f.engine.tick();
  EXPECT_EQ(f.last(), "go io");
  f.engine.on_amr(true, "");
  EXPECT_EQ(f.last(), "transfer " + std::to_string(c0) + "," + std::to_string(l0) + "->io " + item);
  f.engine.on_transfer(true, "");
  EXPECT_EQ(f.last(), "go dispatch");
  f.engine.on_amr(true, "");
  EXPECT_EQ(f.last(), "deck 0 ");
  f.engine.on_deck(true, "");
  EXPECT_EQ(f.engine.history().front().state, OrderState::Done);
  warehouse_manager::BoxRecord b;
  ASSERT_TRUE(f.inv.box(item, b));
  EXPECT_EQ(b.state, "dispatched");
}

TEST(Engine, RefusesWhatCannotBeDone)
{
  Fixture f;
  uint32_t id = 0;
  std::string why;
  EXPECT_FALSE(f.engine.submit(OrderType::Outbound, "NOPE", id, why));
  const std::string stored = f.rack.at(2, 0).occupied ? f.rack.at(2, 0).item : f.rack.at(2, 1).item;
  EXPECT_FALSE(f.engine.submit(OrderType::Inbound, stored, id, why));   // already in the rack
  ASSERT_TRUE(f.engine.submit(OrderType::Outbound, stored, id, why));
  EXPECT_FALSE(f.engine.submit(OrderType::Outbound, stored, id, why));  // ordered twice
  Fixture full(1.0);
  EXPECT_FALSE(full.engine.submit(OrderType::Inbound, "", id, why));
  EXPECT_EQ(why, "rəf doludur");
}

TEST(Engine, AStackerFaultFailsTheOrderAndFreesTheCell)
{
  Fixture f;
  uint32_t id = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "X", id, why));
  f.engine.tick();
  f.engine.on_amr(true, "");
  f.engine.on_deck(true, "");
  f.engine.on_amr(true, "");
  const Loc cell = f.calls.to;
  ASSERT_TRUE(f.engine.reserved(cell.column, cell.level));
  f.engine.on_transfer(false, "interlock: the rover moved");
  EXPECT_EQ(f.engine.history().front().state, OrderState::Failed);
  EXPECT_NE(f.engine.history().front().message.find("interlock"), std::string::npos);
  EXPECT_FALSE(f.engine.reserved(cell.column, cell.level));
}

TEST(Engine, OnlyQueuedOrdersCanBeCanceled)
{
  Fixture f;
  uint32_t a = 0, b = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "A", a, why));
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "B", b, why));
  f.engine.tick();   // A runs
  EXPECT_FALSE(f.engine.cancel(a, why));
  EXPECT_TRUE(f.engine.cancel(b, why));
  EXPECT_TRUE(f.engine.queue().empty());
  EXPECT_EQ(f.engine.history().front().state, OrderState::Canceled);
}

TEST(Engine, ARoverRefusalRetriesTheFirstTripThenFails)
{
  Fixture f;
  uint32_t id = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "R-1", id, why));
  for (int attempt = 1; attempt <= Engine::kAttempts; ++attempt) {
    // Not before kRetryAfter has passed since the last refusal (now() runs 1 s per call).
    size_t calls = f.calls.log.size();
    int ticks = 0;
    while (f.calls.log.size() == calls && ticks < 20) {
      f.engine.tick();
      ++ticks;
    }
    EXPECT_EQ(f.last(), "go receiving") << attempt;
    if (attempt > 1) {
      EXPECT_GE(ticks, 3) << "retried without waiting";
    }
    f.engine.on_amr(false, "position unknown");
    if (attempt < Engine::kAttempts) {
      // Back at the head of the queue: nothing had moved.
      EXPECT_EQ(f.engine.running(), nullptr);
      ASSERT_EQ(f.engine.queue().size(), 1u);
      EXPECT_EQ(f.engine.queue().front().id, id);
      EXPECT_EQ(f.engine.queue().front().state, OrderState::Queued);
    }
  }
  EXPECT_TRUE(f.engine.queue().empty());
  ASSERT_FALSE(f.engine.history().empty());
  EXPECT_EQ(f.engine.history().front().state, OrderState::Failed);
  EXPECT_EQ(f.engine.history().front().message, "rover: position unknown");
}

TEST(Engine, ARoverFailureLaterInTheOrderFailsIt)
{
  Fixture f;
  uint32_t id = 0;
  std::string why;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "R-2", id, why));
  f.engine.tick();
  f.engine.on_amr(true, "");
  f.engine.on_deck(true, "");
  EXPECT_EQ(f.last(), "go io");
  f.engine.on_amr(false, "could not dock in the bay");   // the box is on the rover now
  EXPECT_EQ(f.engine.running(), nullptr);
  EXPECT_TRUE(f.engine.queue().empty());
  EXPECT_EQ(f.engine.history().front().state, OrderState::Failed);
}

TEST(Engine, TheOperatorConfirmsTheBoxOnAndOffTheRover)
{
  Fixture f;
  f.engine.set_operator_confirm(true);
  std::string why;
  EXPECT_FALSE(f.engine.confirm(why));   // nothing to confirm
  uint32_t id = 0;
  ASSERT_TRUE(f.engine.submit(OrderType::Inbound, "OP-1", id, why));
  f.engine.tick();
  f.engine.on_amr(true, "");
  // At receiving: waits for the person, the deck is not set by itself.
  EXPECT_EQ(f.last(), "go receiving");
  EXPECT_TRUE(f.engine.awaiting_operator());
  EXPECT_NE(f.engine.running()->step.find("təsdiq"), std::string::npos);
  ASSERT_TRUE(f.engine.confirm(why)) << why;
  EXPECT_FALSE(f.engine.awaiting_operator());
  EXPECT_EQ(f.last(), "deck 1 OP-1");
  f.engine.on_deck(true, "");
  EXPECT_EQ(f.last(), "go io");
  f.engine.on_amr(true, "");
  f.engine.on_transfer(true, "");
  EXPECT_EQ(f.engine.history().front().state, OrderState::Done);

  // Outbound: at dispatch the person takes the box off.
  std::string item;
  for (int c = 9; c >= 0 && item.empty(); --c) {
    if (f.rack.at(c, 9).occupied) {
      item = f.rack.at(c, 9).item;
    }
  }
  ASSERT_FALSE(item.empty());
  ASSERT_TRUE(f.engine.submit(OrderType::Outbound, item, id, why)) << why;
  f.engine.tick();
  f.engine.on_amr(true, "");
  f.engine.on_transfer(true, "");
  EXPECT_EQ(f.last(), "go dispatch");
  f.engine.on_amr(true, "");
  EXPECT_TRUE(f.engine.awaiting_operator());
  EXPECT_EQ(f.last(), "go dispatch");
  ASSERT_TRUE(f.engine.confirm(why));
  EXPECT_EQ(f.last(), "deck 0 ");
  f.engine.on_deck(true, "");
  EXPECT_EQ(f.engine.history().front().state, OrderState::Done);
}

TEST(Inventory, KeepsOrdersAcrossARestart)
{
  char path[] = "/tmp/warehouse_test_XXXXXX";
  const int fd = mkstemp(path);
  ASSERT_GE(fd, 0);
  close(fd);
  uint32_t id = 0;
  {
    Inventory inv(path);
    Calls calls;
    Engine e(warehouse_sim::RackGeometry{}, warehouse_sim::TravelModel{}, kIoX, kIoZ, inv,
      fake_ports(calls));
    warehouse_sim::Rack rack{warehouse_sim::RackGeometry{}};
    rack.fill(0.5, 2);
    e.on_rack(rack_cells(rack));
    std::string why;
    ASSERT_TRUE(e.submit(OrderType::Inbound, "", id, why));
    e.tick();   // running when the program "stops"
  }
  Inventory inv(path);
  EXPECT_EQ(inv.close_interrupted(5000.0), 1);
  const auto orders = inv.orders(10);
  ASSERT_EQ(orders.size(), 1u);
  EXPECT_EQ(orders[0].state, OrderState::Failed);
  EXPECT_EQ(inv.max_order_id(), id);
  EXPECT_GT(inv.max_item_number(), 0);
  std::remove(path);
  std::remove((std::string(path) + "-wal").c_str());
  std::remove((std::string(path) + "-shm").c_str());
}

TEST(Inventory, FollowsTheRack)
{
  Inventory inv(":memory:");
  std::vector<CellRecord> cells{{0, 0, true, "A"}, {1, 0, true, "B"}, {2, 0, false, ""}};
  EXPECT_EQ(inv.sync_rack(cells, 1.0), 2);
  EXPECT_EQ(inv.sync_rack(cells, 2.0), 0);   // nothing new
  cells[1] = {1, 0, false, ""};              // B gone from the rack
  cells[2] = {2, 0, true, "A"};              // A moved
  EXPECT_EQ(inv.sync_rack(cells, 3.0), 2);
  warehouse_manager::BoxRecord b;
  ASSERT_TRUE(inv.box("B", b));
  EXPECT_EQ(b.state, "missing");
  ASSERT_TRUE(inv.box("A", b));
  EXPECT_EQ(b.column, 2);
  EXPECT_EQ(inv.count_boxes("stored"), 1);
}
