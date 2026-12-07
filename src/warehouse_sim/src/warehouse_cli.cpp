// Command line for the warehouse simulator (and, later, the real stacker).
//
//   warehouse_cli status                       rack from the front, I/O bay
//   warehouse_cli matrix                       occupancy (0/1) and coordinate matrices
//   warehouse_cli find free|occupied [io]      cell the stacker reaches soonest (k-d tree)
//   warehouse_cli find item <id>               cell holding a box (hash lookup)
//   warehouse_cli transfer <from> <to> [item]  locations: io, or column,level (0-based)
//   warehouse_cli store <item>                 the rover brings a box: nearest free cell
//   warehouse_cli retrieve <item>              out of the rack onto the rover
//   warehouse_cli demo [cycles]                store and retrieve in turn, for watching
//   warehouse_cli io dock | undock | load <item> | unload
//   warehouse_cli reset

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "warehouse_interfaces/action/transfer_box.hpp"
#include "warehouse_interfaces/msg/io_state.hpp"
#include "warehouse_interfaces/msg/rack_state.hpp"
#include "warehouse_interfaces/srv/find_cell.hpp"
#include "warehouse_interfaces/srv/set_io.hpp"

using namespace std::chrono_literals;
using TransferBox = warehouse_interfaces::action::TransferBox;
using warehouse_interfaces::msg::IoState;
using warehouse_interfaces::msg::Location;
using warehouse_interfaces::msg::RackState;
using warehouse_interfaces::srv::FindCell;
using warehouse_interfaces::srv::SetIo;

namespace
{

int usage()
{
  std::fprintf(stderr,
    "usage: warehouse_cli status | matrix\n"
    "       warehouse_cli find free|occupied [io] | find item <id>\n"
    "       warehouse_cli transfer <from> <to> [item]   (io, or column,level)\n"
    "       warehouse_cli store <item> | retrieve <item> | demo [cycles]\n"
    "       warehouse_cli io dock | undock | load <item> | unload\n"
    "       warehouse_cli reset\n");
  return 2;
}

bool parse_location(const std::string & s, Location & out)
{
  if (s == "io") {
    out.kind = Location::IO;
    return true;
  }
  int c = 0, l = 0;
  char tail = 0;
  if (std::sscanf(s.c_str(), "%d,%d%c", &c, &l, &tail) != 2 || c < 0 || l < 0 || c > 255 ||
    l > 255)
  {
    return false;
  }
  out.kind = Location::CELL;
  out.column = static_cast<uint8_t>(c);
  out.level = static_cast<uint8_t>(l);
  return true;
}

Location cell(int c, int l)
{
  Location loc;
  loc.kind = Location::CELL;
  loc.column = static_cast<uint8_t>(c);
  loc.level = static_cast<uint8_t>(l);
  return loc;
}

Location io_location()
{
  Location loc;
  loc.kind = Location::IO;
  return loc;
}

class Cli
{
public:
  Cli()
  : node_(rclcpp::Node::make_shared("warehouse_cli"))
  {
    transfer_ = rclcpp_action::create_client<TransferBox>(node_, "/warehouse/stacker/transfer");
    set_io_ = node_->create_client<SetIo>("/warehouse/io/set");
    find_ = node_->create_client<FindCell>("/warehouse/rack/find");
    reset_ = node_->create_client<std_srvs::srv::Trigger>("/warehouse/stacker/reset");
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    rack_sub_ = node_->create_subscription<RackState>("/warehouse/rack/state", latched,
        [this](RackState::SharedPtr m) {rack_ = m;});
    io_sub_ = node_->create_subscription<IoState>("/warehouse/io/state", latched,
        [this](IoState::SharedPtr m) {io_ = m;});
  }

  bool connect()
  {
    if (!transfer_->wait_for_action_server(5s) || !set_io_->wait_for_service(5s) ||
      !find_->wait_for_service(5s))
    {
      std::fprintf(stderr, "no warehouse simulator (is it running in this ROS domain?)\n");
      return false;
    }
    const auto end = std::chrono::steady_clock::now() + 5s;
    while ((!rack_ || !io_) && std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(20ms);
    }
    return rack_ && io_;
  }

  // Run one order to its end; prints a line when verbose.
  bool run_transfer(const Location & from, const Location & to, const std::string & item,
    bool verbose, TransferBox::Result & out)
  {
    TransferBox::Goal goal;
    goal.source = from;
    goal.target = to;
    goal.item_id = item;
    std::string last_phase;
    rclcpp_action::Client<TransferBox>::SendGoalOptions opts;
    if (verbose) {
      opts.feedback_callback = [&last_phase](auto,
        const std::shared_ptr<const TransferBox::Feedback> fb) {
          if (fb->phase != last_phase) {
            last_phase = fb->phase;
            std::printf("  %-10s x %5.2f  z %4.2f  fork %+5.2f\n", fb->phase.c_str(),
            fb->state.x, fb->state.z, fb->state.fork);
          }
        };
    }
    auto handle_future = transfer_->async_send_goal(goal, opts);
    if (rclcpp::spin_until_future_complete(node_, handle_future, 5s) !=
      rclcpp::FutureReturnCode::SUCCESS || !handle_future.get())
    {
      out.success = false;
      out.message = "order rejected (stacker busy)";
      return false;
    }
    auto result_future = transfer_->async_get_result(handle_future.get());
    rclcpp::spin_until_future_complete(node_, result_future);
    out = *result_future.get().result;
    refresh();
    return out.success;
  }

  bool find(uint8_t mode, const std::string & item, bool from_io, FindCell::Response & out)
  {
    auto req = std::make_shared<FindCell::Request>();
    req->mode = mode;
    req->item_id = item;
    req->from_io = from_io;
    auto f = find_->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node_, f, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
      return false;
    }
    out = *f.get();
    return out.found;
  }

  bool set_io(bool docked, bool box, const std::string & item, std::string & message)
  {
    auto req = std::make_shared<SetIo::Request>();
    req->rover_docked = docked;
    req->box_present = box;
    req->item_id = item;
    auto f = set_io_->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node_, f, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
      message = "no answer";
      return false;
    }
    const auto res = f.get();   // a std::future: get() once
    message = res->message;
    refresh();
    return res->ok;
  }

  // Let the latched rack and I/O states catch up.
  void refresh()
  {
    for (int i = 0; i < 10; ++i) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(10ms);
    }
  }

  int cmd_status()
  {
    int stored = 0;
    for (int l = rack_->levels - 1; l >= 0; --l) {
      std::printf("level %2d  ", l);
      for (int c = 0; c < rack_->columns; ++c) {
        const auto & cl = rack_->cells[static_cast<size_t>(l * rack_->columns + c)];
        stored += cl.occupied ? 1 : 0;
        std::printf("%c ", cl.occupied ? '#' : '.');
      }
      std::printf("\n");
    }
    std::printf("column    ");
    for (int c = 0; c < rack_->columns; ++c) {
      std::printf("%d ", c % 10);
    }
    std::printf("\n%d / %d cells stored\n", stored, rack_->columns * rack_->levels);
    std::printf("I/O bay: %s%s%s%s\n", io_->rover_docked ? "rover docked" : "empty",
      io_->box_present ? ", box " : "", io_->item_id.c_str(),
      io_->fork_in_bay ? " (forks in the bay)" : "");
    return 0;
  }

  int cmd_matrix()
  {
    const int cols = rack_->columns;
    auto at = [&](int c, int l) -> const auto & {
        return rack_->cells[static_cast<size_t>(l * cols + c)];
      };
    std::printf("Occupancy matrix (1 = box, 0 = free), top level first:\n\n          ");
    for (int c = 0; c < cols; ++c) {
      std::printf("c%-2d ", c);
    }
    std::printf("\n");
    for (int l = rack_->levels - 1; l >= 0; --l) {
      std::printf("level %2d  ", l);
      for (int c = 0; c < cols; ++c) {
        std::printf(" %d  ", at(c, l).occupied ? 1 : 0);
      }
      std::printf("\n");
    }
    // A regular rack: x depends on the column only, z on the level only.
    std::printf("\nCoordinates (m, warehouse frame; box centre on its shelf, y = %.3f):\n",
      at(0, 0).y);
    std::printf("  x by column: ");
    for (int c = 0; c < cols; ++c) {
      std::printf("%.2f ", at(c, 0).x);
    }
    std::printf("\n  z by level:  ");
    for (int l = 0; l < rack_->levels; ++l) {
      std::printf("%.2f ", at(0, l).z);
    }
    std::printf("\n  cell (c,l) -> (x, y, z), e.g. (%d,%d) -> (%.2f, %.3f, %.2f)\n",
      cols - 1, rack_->levels - 1, at(cols - 1, rack_->levels - 1).x,
      at(cols - 1, rack_->levels - 1).y, at(cols - 1, rack_->levels - 1).z);
    return 0;
  }

  int cmd_find(const std::vector<std::string> & a)
  {
    FindCell::Response r;
    bool ok = false;
    if (a.size() >= 3 && (a[2] == "free" || a[2] == "occupied")) {
      const bool from_io = a.size() == 4 && a[3] == "io";
      ok = find(a[2] == "free" ? FindCell::Request::NEAREST_FREE :
          FindCell::Request::NEAREST_OCCUPIED, "", from_io, r);
    } else if (a.size() == 4 && a[2] == "item") {
      ok = find(FindCell::Request::ITEM, a[3], false, r);
    } else {
      return usage();
    }
    if (!ok) {
      std::printf("nothing found\n");
      return 1;
    }
    std::printf("cell (%d,%d) at (%.2f, %.3f, %.2f) m: %.2f s of travel; "
      "%u tree nodes, %.1f us\n", r.column, r.level, r.x, r.y, r.z, r.travel_s, r.visited,
      r.search_us);
    return 0;
  }

  // The rover brings a box: into the cell reached soonest from the I/O station.
  bool store(const std::string & item, bool verbose, double & seconds)
  {
    std::string msg;
    if (!set_io(true, true, item, msg)) {
      std::printf("rover: %s\n", msg.c_str());
      return false;
    }
    FindCell::Response free_cell;
    if (!find(FindCell::Request::NEAREST_FREE, "", true, free_cell)) {
      std::printf("the rack is full\n");
      return false;
    }
    if (verbose) {
      std::printf("store %s -> cell (%d,%d) at (%.2f, %.2f): %.2f s of travel, found in %.1f us\n",
        item.c_str(), free_cell.column, free_cell.level, free_cell.x, free_cell.z,
        free_cell.travel_s, free_cell.search_us);
    }
    TransferBox::Result r;
    const bool ok = run_transfer(io_location(), cell(free_cell.column, free_cell.level), item,
        false, r);
    seconds = r.duration_s;
    std::printf("  %s (%.1f s)\n", ok ? "stored" : r.message.c_str(), r.duration_s);
    return ok;
  }

  // Out of the rack onto the rover, which then leaves with it.
  bool retrieve(const std::string & item, bool verbose, double & seconds)
  {
    FindCell::Response where;
    if (!find(FindCell::Request::ITEM, item, true, where)) {
      std::printf("%s is not in the rack\n", item.c_str());
      return false;
    }
    std::string msg;
    if (!set_io(true, false, "", msg)) {
      std::printf("rover: %s\n", msg.c_str());
      return false;
    }
    if (verbose) {
      std::printf("retrieve %s from cell (%d,%d) at (%.2f, %.2f): found in %.1f us\n",
        item.c_str(), where.column, where.level, where.x, where.z, where.search_us);
    }
    TransferBox::Result r;
    const bool ok = run_transfer(cell(where.column, where.level), io_location(), item, false, r);
    seconds = r.duration_s;
    std::printf("  %s (%.1f s)\n", ok ? "on the rover" : r.message.c_str(), r.duration_s);
    if (ok) {
      set_io(false, false, "", msg);   // the rover drives off with it
    }
    return ok;
  }

  int cmd_demo(int cycles)
  {
    std::mt19937 rng(static_cast<unsigned>(std::chrono::steady_clock::now().time_since_epoch()
      .count()));
    int next = 1001;
    double busy = 0.0;
    const auto t0 = std::chrono::steady_clock::now();
    int orders = 0;
    for (int k = 0; (cycles <= 0 || k < cycles) && rclcpp::ok(); ++k) {
      double s = 0.0;
      char name[16];
      std::snprintf(name, sizeof(name), "KLT-%04d", next++);
      std::printf("[%d] ", k + 1);
      if (store(name, true, s)) {
        busy += s;
        ++orders;
      }
      // Then a box out: a random one from what is stored.
      std::vector<std::string> stored;
      for (const auto & cl : rack_->cells) {
        if (cl.occupied && !cl.item_id.empty()) {
          stored.push_back(cl.item_id);
        }
      }
      if (!stored.empty()) {
        std::uniform_int_distribution<size_t> pick(0, stored.size() - 1);
        std::printf("[%d] ", k + 1);
        if (retrieve(stored[pick(rng)], true, s)) {
          busy += s;
          ++orders;
        }
      }
      const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
        .count();
      std::printf("      %d orders, %.0f boxes/hour\n", orders, orders * 3600.0 / wall);
    }
    return 0;
  }

  int cmd_transfer(const std::vector<std::string> & a)
  {
    if (a.size() < 4 || a.size() > 5) {
      return usage();
    }
    Location from, to;
    if (!parse_location(a[2], from) || !parse_location(a[3], to)) {
      return usage();
    }
    TransferBox::Result r;
    const bool ok = run_transfer(from, to, a.size() == 5 ? a[4] : "", true, r);
    std::printf("%s: %s%s%s (%.1f s)\n", ok ? "done" : "failed", r.message.c_str(),
      r.item_id.empty() ? "" : ", box ", r.item_id.c_str(), r.duration_s);
    return ok ? 0 : 1;
  }

  int cmd_io(const std::vector<std::string> & a)
  {
    if (a.size() < 3) {
      return usage();
    }
    bool docked = io_->rover_docked, box = io_->box_present;
    std::string item = io_->item_id;
    if (a[2] == "dock") {
      docked = true;
    } else if (a[2] == "undock") {
      docked = box = false;
      item.clear();
    } else if (a[2] == "load" && a.size() == 4) {
      docked = box = true;
      item = a[3];
    } else if (a[2] == "unload") {
      box = false;
      item.clear();
    } else {
      return usage();
    }
    std::string msg;
    const bool ok = set_io(docked, box, item, msg);
    std::printf("%s\n", msg.c_str());
    return ok ? 0 : 1;
  }

  int cmd_reset()
  {
    if (!reset_->wait_for_service(5s)) {
      return 1;
    }
    auto f = reset_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if (rclcpp::spin_until_future_complete(node_, f, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
      return 1;
    }
    const auto res = f.get();
    std::printf("%s\n", res->message.c_str());
    return res->success ? 0 : 1;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<TransferBox>::SharedPtr transfer_;
  rclcpp::Client<SetIo>::SharedPtr set_io_;
  rclcpp::Client<FindCell>::SharedPtr find_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_;
  rclcpp::Subscription<RackState>::SharedPtr rack_sub_;
  rclcpp::Subscription<IoState>::SharedPtr io_sub_;
  RackState::SharedPtr rack_;
  IoState::SharedPtr io_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::vector<std::string> a = rclcpp::remove_ros_arguments(argc, argv);
  int rc = 2;
  if (a.size() >= 2) {
    Cli cli;
    if (!cli.connect()) {
      rc = 1;
    } else {
      const std::string & cmd = a[1];
      double s = 0.0;
      if (cmd == "status") {
        rc = cli.cmd_status();
      } else if (cmd == "matrix") {
        rc = cli.cmd_matrix();
      } else if (cmd == "find") {
        rc = cli.cmd_find(a);
      } else if (cmd == "transfer") {
        rc = cli.cmd_transfer(a);
      } else if (cmd == "store" && a.size() == 3) {
        rc = cli.store(a[2], true, s) ? 0 : 1;
      } else if (cmd == "retrieve" && a.size() == 3) {
        rc = cli.retrieve(a[2], true, s) ? 0 : 1;
      } else if (cmd == "demo") {
        rc = cli.cmd_demo(a.size() == 3 ? std::atoi(a[2].c_str()) : 0);
      } else if (cmd == "io") {
        rc = cli.cmd_io(a);
      } else if (cmd == "reset") {
        rc = cli.cmd_reset();
      } else {
        rc = usage();
      }
    }
  } else {
    usage();
  }
  rclcpp::shutdown();
  return rc;
}
