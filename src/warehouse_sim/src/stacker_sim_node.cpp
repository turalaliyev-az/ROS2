// Simulated rack and stacker, with the I/O bay the rover docks in.
//
//   action   /warehouse/stacker/transfer   warehouse_interfaces/action/TransferBox
//   topic    /warehouse/stacker/state      StackerState, 20 Hz
//            /warehouse/rack/state         RackState (latched, on change)
//            /warehouse/io/state           IoState (latched, on change)
//            /warehouse/markers            visualization_msgs/MarkerArray for RViz, 10 Hz
//   service  /warehouse/io/set             SetIo: the rover side (docked, deck)
//            /warehouse/stacker/reset      std_srvs/Trigger: acknowledge a fault
//            /warehouse/rack/find          FindCell: nearest free / occupied cell
//                                          (k-d tree, travel time), or a box by id
//
// The same action and topics are what a real stacker's driver will offer.

#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "warehouse_interfaces/action/transfer_box.hpp"
#include "warehouse_interfaces/msg/io_state.hpp"
#include "warehouse_interfaces/msg/rack_state.hpp"
#include "warehouse_interfaces/msg/stacker_state.hpp"
#include "warehouse_interfaces/srv/find_cell.hpp"
#include "warehouse_interfaces/srv/set_io.hpp"
#include "warehouse_sim/rack_index.hpp"
#include "warehouse_sim/stacker.hpp"

namespace warehouse_sim
{

using TransferBox = warehouse_interfaces::action::TransferBox;
using GoalHandle = rclcpp_action::ServerGoalHandle<TransferBox>;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{
std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a = 1.0f)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

Stacker::Location to_core(const warehouse_interfaces::msg::Location & l)
{
  return Stacker::Location{l.kind == warehouse_interfaces::msg::Location::IO, l.column, l.level};
}
}  // namespace

class StackerSimNode : public rclcpp::Node
{
public:
  StackerSimNode()
  : Node("stacker_sim")
  {
    RackGeometry g;
    g.columns = static_cast<int>(declare_parameter("rack.columns", 10));
    g.levels = static_cast<int>(declare_parameter("rack.levels", 10));
    g.cell_width = declare_parameter("rack.cell_width", g.cell_width);
    g.cell_height = declare_parameter("rack.cell_height", g.cell_height);
    g.depth = declare_parameter("rack.depth", g.depth);
    g.x0 = declare_parameter("rack.x0", g.x0);
    g.y0 = declare_parameter("rack.y0", g.y0);
    g.level0_z = declare_parameter("rack.level0_z", g.level0_z);
    box_.length = declare_parameter("box.length", box_.length);
    box_.width = declare_parameter("box.width", box_.width);
    box_.height = declare_parameter("box.height", box_.height);
    StackerConfig c;
    c.rail_y = declare_parameter("stacker.rail_y", c.rail_y);
    c.io_x = declare_parameter("stacker.io_x", c.io_x);
    c.io_z = declare_parameter("stacker.io_z", c.io_z);
    c.rack_reach = declare_parameter("stacker.rack_reach", c.rack_reach);
    c.io_reach = declare_parameter("stacker.io_reach", c.io_reach);
    c.clearance = declare_parameter("stacker.clearance", c.clearance);
    c.lift = declare_parameter("stacker.lift", c.lift);
    c.x_speed = declare_parameter("stacker.x_speed", c.x_speed);
    c.x_accel = declare_parameter("stacker.x_accel", c.x_accel);
    c.z_speed = declare_parameter("stacker.z_speed", c.z_speed);
    c.z_accel = declare_parameter("stacker.z_accel", c.z_accel);
    c.fork_speed = declare_parameter("stacker.fork_speed", c.fork_speed);
    c.fork_accel = declare_parameter("stacker.fork_accel", c.fork_accel);
    c.park_x = declare_parameter("stacker.park_x", c.io_x);
    c.park_z = declare_parameter("stacker.park_z", c.io_z);
    cfg_ = c;
    // Off when the floor robot's own simulation (amr_sim) draws the rover.
    draw_rover_ = declare_parameter("draw_rover", true);
    const double fill = declare_parameter("fill_ratio", 0.8);
    const int seed = static_cast<int>(declare_parameter("seed", 1));
    const double rate = declare_parameter("sim_rate", 100.0);

    rack_ = std::make_unique<Rack>(g);
    const int boxes = rack_->fill(fill, static_cast<unsigned>(seed));
    stacker_ = std::make_unique<Stacker>(*rack_, io_, cfg_);
    TravelModel model;
    model.x_speed = cfg_.x_speed;
    model.x_accel = cfg_.x_accel;
    model.z_speed = cfg_.z_speed;
    model.z_accel = cfg_.z_accel;
    index_ = std::make_unique<RackIndex>(*rack_, model);
    model_ = model;
    dt_ = 1.0 / rate;

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    state_pub_ = create_publisher<warehouse_interfaces::msg::StackerState>(
      "/warehouse/stacker/state", 10);
    rack_pub_ = create_publisher<warehouse_interfaces::msg::RackState>(
      "/warehouse/rack/state", latched);
    io_pub_ = create_publisher<warehouse_interfaces::msg::IoState>("/warehouse/io/state", latched);
    marker_pub_ = create_publisher<MarkerArray>("/warehouse/markers", 10);

    server_ = rclcpp_action::create_server<TransferBox>(
      this, "/warehouse/stacker/transfer",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const TransferBox::Goal>) {
        // Busy: refused at once; anything else is accepted and checked by the
        // stacker, so a refusal comes back with its reason in the result.
        return active_ ? rclcpp_action::GoalResponse::REJECT :
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<GoalHandle>) {
        stacker_->cancel();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {on_accepted(handle);});

    set_io_srv_ = create_service<warehouse_interfaces::srv::SetIo>(
      "/warehouse/io/set",
      [this](const std::shared_ptr<warehouse_interfaces::srv::SetIo::Request> req,
      std::shared_ptr<warehouse_interfaces::srv::SetIo::Response> res) {on_set_io(*req, *res);});
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/warehouse/stacker/reset",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        res->success = stacker_->reset();
        res->message = res->success ? "fault reset" : "nothing to reset (or an order runs)";
        rack_dirty_ = io_dirty_ = true;
      });

    find_srv_ = create_service<warehouse_interfaces::srv::FindCell>(
      "/warehouse/rack/find",
      [this](const std::shared_ptr<warehouse_interfaces::srv::FindCell::Request> req,
      std::shared_ptr<warehouse_interfaces::srv::FindCell::Response> res) {on_find(*req, *res);});

    using std::chrono::duration;
    sim_timer_ = create_wall_timer(duration<double>(dt_), [this] {tick();});
    state_timer_ = create_wall_timer(duration<double>(0.05), [this] {publish_state();});
    marker_timer_ = create_wall_timer(duration<double>(0.1), [this] {publish_markers();});
    RCLCPP_INFO(
      get_logger(), "rack %d x %d, %d boxes; stacker parked at x %.2f", g.columns, g.levels,
      boxes, cfg_.park_x);
  }

private:
  void on_accepted(const std::shared_ptr<GoalHandle> handle)
  {
    const auto goal = handle->get_goal();
    const Stacker::Error e = stacker_->start(
      to_core(goal->source), to_core(goal->target), goal->item_id);
    if (e != Stacker::Error::None) {
      auto result = std::make_shared<TransferBox::Result>();
      result->success = false;
      result->error = static_cast<uint8_t>(e);
      result->message = std::string(error_text(e)) + ": " + stacker_->message();
      handle->abort(result);
      RCLCPP_WARN(get_logger(), "order refused: %s", result->message.c_str());
      return;
    }
    active_ = handle;
    last_feedback_ = 0.0;
    RCLCPP_INFO(get_logger(), "order accepted%s%s", goal->item_id.empty() ? "" : ": ",
      goal->item_id.c_str());
  }

  void on_set_io(
    const warehouse_interfaces::srv::SetIo::Request & req,
    warehouse_interfaces::srv::SetIo::Response & res)
  {
    // The forks in the bay: the rover must not move, nor its deck change.
    if (stacker_->fork_in_bay() &&
      (req.rover_docked != io_.rover_docked || req.box_present != io_.box_present))
    {
      res.ok = false;
      res.message = "the stacker's forks are in the I/O bay";
      return;
    }
    io_.rover_docked = req.rover_docked;
    io_.box_present = req.rover_docked && req.box_present;
    io_.item = io_.box_present ? req.item_id : std::string();
    io_dirty_ = true;
    res.ok = true;
    res.message = "ok";
  }

  void on_find(
    const warehouse_interfaces::srv::FindCell::Request & req,
    warehouse_interfaces::srv::FindCell::Response & res)
  {
    using Req = warehouse_interfaces::srv::FindCell::Request;
    const double x = req.from_io ? cfg_.io_x : stacker_->x();
    const double z = req.from_io ? cfg_.io_z : stacker_->z();
    const auto t0 = std::chrono::steady_clock::now();
    RackIndex::Hit hit;
    if (req.mode == Req::ITEM) {
      int c = -1, l = -1;
      if (index_->find_item(req.item_id, c, l)) {
        const CellPoint & p = index_->coord(c, l);
        hit.found = true;
        hit.column = c;
        hit.level = l;
        hit.time = model_.time(std::abs(p.x - x), std::abs(p.z - z));
        hit.visited = 1;
      }
    } else {
      hit = index_->nearest(x, z, req.mode == Req::NEAREST_OCCUPIED);
    }
    res.search_us = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - t0).count();
    res.found = hit.found;
    res.visited = hit.visited;
    if (hit.found) {
      const CellPoint & p = index_->coord(hit.column, hit.level);
      res.column = static_cast<uint8_t>(hit.column);
      res.level = static_cast<uint8_t>(hit.level);
      res.x = p.x;
      res.y = p.y;
      res.z = p.z;
      res.travel_s = hit.time;
      found_column_ = hit.column;
      found_level_ = hit.level;
    }
  }

  void tick()
  {
    const bool carrying = stacker_->carrying();
    const bool io_box = io_.box_present;
    stacker_->step(dt_);
    if (carrying != stacker_->carrying()) {
      rack_dirty_ = true;
    }
    if (io_box != io_.box_present) {
      io_dirty_ = true;
    }
    if (stacker_->fork_in_bay() != fork_in_bay_) {
      fork_in_bay_ = stacker_->fork_in_bay();
      io_dirty_ = true;
    }
    if (!active_) {
      if (stacker_->finished()) {
        stacker_->clear_finished();
      }
    } else {
      last_feedback_ += dt_;
      if (last_feedback_ >= 0.1) {
        last_feedback_ = 0.0;
        auto fb = std::make_shared<TransferBox::Feedback>();
        fb->phase = stacker_->phase_name();
        fb->state = state_msg();
        active_->publish_feedback(fb);
      }
      if (stacker_->finished()) {
        finish();
      }
    }
    if (rack_dirty_) {
      publish_rack();
    }
    if (io_dirty_) {
      publish_io();
    }
  }

  void finish()
  {
    auto result = std::make_shared<TransferBox::Result>();
    const Stacker::Error e = stacker_->error();
    result->success = e == Stacker::Error::None;
    result->error = static_cast<uint8_t>(e);
    result->message = result->success ? "ok" :
      std::string(error_text(e)) + ": " + stacker_->message();
    result->item_id = result->success ? stacker_->last_item() : stacker_->item();
    result->duration_s = static_cast<float>(stacker_->elapsed());
    if (result->success) {
      active_->succeed(result);
      RCLCPP_INFO(get_logger(), "order done: %s in %.1f s", result->item_id.c_str(),
        stacker_->elapsed());
    } else if (e == Stacker::Error::Canceled && active_->is_canceling()) {
      active_->canceled(result);
    } else {
      active_->abort(result);
      RCLCPP_WARN(get_logger(), "order failed: %s", result->message.c_str());
    }
    stacker_->clear_finished();
    active_.reset();
    rack_dirty_ = io_dirty_ = true;
  }

  warehouse_interfaces::msg::StackerState state_msg() const
  {
    warehouse_interfaces::msg::StackerState s;
    s.header.stamp = now();
    s.header.frame_id = "warehouse";
    s.x = stacker_->x();
    s.z = stacker_->z();
    s.fork = stacker_->fork();
    s.vx = stacker_->vx();
    s.vz = stacker_->vz();
    s.carrying = stacker_->carrying();
    s.item_id = stacker_->item();
    s.mode = static_cast<uint8_t>(stacker_->mode());
    if (stacker_->mode() == Stacker::Mode::Fault) {
      s.fault = stacker_->message();
    }
    return s;
  }

  void publish_state() {state_pub_->publish(state_msg());}

  void publish_rack()
  {
    rack_dirty_ = false;
    index_->sync(*rack_);
    const RackGeometry & g = rack_->geometry();
    warehouse_interfaces::msg::RackState m;
    m.header.stamp = now();
    m.header.frame_id = "warehouse";
    m.columns = static_cast<uint8_t>(g.columns);
    m.levels = static_cast<uint8_t>(g.levels);
    for (int l = 0; l < g.levels; ++l) {
      for (int c = 0; c < g.columns; ++c) {
        warehouse_interfaces::msg::CellState cell;
        cell.column = static_cast<uint8_t>(c);
        cell.level = static_cast<uint8_t>(l);
        cell.occupied = rack_->at(c, l).occupied;
        cell.item_id = rack_->at(c, l).item;
        const CellPoint & p = index_->coord(c, l);
        cell.x = p.x;
        cell.y = p.y;
        cell.z = p.z;
        m.cells.push_back(cell);
      }
    }
    rack_pub_->publish(m);
  }

  void publish_io()
  {
    io_dirty_ = false;
    warehouse_interfaces::msg::IoState m;
    m.header.stamp = now();
    m.header.frame_id = "warehouse";
    m.rover_docked = io_.rover_docked;
    m.box_present = io_.box_present;
    m.item_id = io_.item;
    m.fork_in_bay = stacker_->fork_in_bay();
    io_pub_->publish(m);
  }

  Marker cube(
    const std::string & ns, int id, double x, double y, double z, double sx, double sy,
    double sz, const std_msgs::msg::ColorRGBA & color) const
  {
    Marker m;
    m.header.frame_id = "warehouse";
    m.header.stamp = now();
    m.ns = ns;
    m.id = id;
    m.type = Marker::CUBE;
    m.action = Marker::ADD;
    m.pose.position.x = x;
    m.pose.position.y = y;
    m.pose.position.z = z;
    m.pose.orientation.w = 1.0;
    m.scale.x = sx;
    m.scale.y = sy;
    m.scale.z = sz;
    m.color = color;
    return m;
  }

  void publish_markers()
  {
    const RackGeometry & g = rack_->geometry();
    const double width = g.columns * g.cell_width;
    const double height = g.level0_z + g.levels * g.cell_height;
    const double cy = rack_->centre_y();
    const auto steel = rgba(0.30f, 0.45f, 0.75f, 0.85f);
    const auto shelf = rgba(0.55f, 0.55f, 0.60f, 0.9f);
    MarkerArray arr;
    int id = 0;
    // The rack: uprights between the columns and a shelf under every level.
    for (int i = 0; i <= g.columns; ++i) {
      arr.markers.push_back(cube("rack", id++, g.x0 + i * g.cell_width, cy, height / 2.0,
        0.04, g.depth, height, steel));
    }
    for (int l = 0; l < g.levels; ++l) {
      arr.markers.push_back(cube("rack", id++, g.x0 + width / 2.0, cy, rack_->shelf_z(l) - 0.01,
        width, g.depth, 0.02, shelf));
    }
    // Every stored box, in one marker.
    Marker boxes = cube("boxes", 0, 0, 0, 0, box_.length, box_.width, box_.height,
        rgba(0.95f, 0.55f, 0.10f));
    boxes.type = Marker::CUBE_LIST;
    for (int l = 0; l < g.levels; ++l) {
      for (int c = 0; c < g.columns; ++c) {
        if (rack_->at(c, l).occupied) {
          geometry_msgs::msg::Point p;
          p.x = rack_->cell_x(c);
          p.y = cy;
          p.z = rack_->shelf_z(l) + box_.height / 2.0;
          boxes.points.push_back(p);
        }
      }
    }
    if (boxes.points.empty()) {
      boxes.action = Marker::DELETE;
    }
    arr.markers.push_back(boxes);

    // The stacker: rail, mast, carriage, forks and what they carry.
    const double x = stacker_->x();
    const double z = stacker_->z();
    const double f = stacker_->fork();
    const double rail_from = cfg_.io_x - 0.4;
    const double rail_to = g.x0 + width + 0.3;
    const auto yellow = rgba(0.95f, 0.80f, 0.10f);
    const auto red = rgba(0.85f, 0.15f, 0.15f);
    const bool fault = stacker_->mode() == Stacker::Mode::Fault;
    arr.markers.push_back(cube("stacker", 0, (rail_from + rail_to) / 2.0, cfg_.rail_y, 0.02,
      rail_to - rail_from, 0.10, 0.04, rgba(0.2f, 0.2f, 0.2f)));
    arr.markers.push_back(cube("stacker", 1, x, cfg_.rail_y, (height + 0.3) / 2.0, 0.14, 0.14,
      height + 0.3, fault ? red : yellow));
    arr.markers.push_back(cube("stacker", 2, x, cfg_.rail_y, z - 0.03, 0.30, 0.50, 0.06,
      fault ? red : yellow));
    // Two tines, from the carriage out to the fork's reach.
    const double tine_len = std::abs(f) + 0.30;
    const double tine_y = cfg_.rail_y + f / 2.0;
    for (int k = 0; k < 2; ++k) {
      const double off = (k == 0 ? -1.0 : 1.0) * 0.12;
      arr.markers.push_back(cube("stacker", 3 + k, x + off, tine_y, z - 0.01, 0.05, tine_len,
        0.02, rgba(0.6f, 0.6f, 0.6f)));
    }
    Marker carried = cube("stacker", 5, x, cfg_.rail_y + f, z + box_.height / 2.0,
        box_.length, box_.width, box_.height, rgba(0.10f, 0.75f, 0.30f));
    if (!stacker_->carrying()) {
      carried.action = Marker::DELETE;
    }
    arr.markers.push_back(carried);

    // The I/O bay across the aisle, the rover in it and the box on its deck.
    const double bay_y = cfg_.rail_y - cfg_.io_reach;
    Marker bay = cube("io", 0, cfg_.io_x, bay_y, 0.005, 0.70, 0.65, 0.01,
        rgba(0.2f, 0.7f, 0.2f, 0.35f));
    arr.markers.push_back(bay);
    Marker rover = cube("io", 1, cfg_.io_x, bay_y, cfg_.io_z / 2.0, 0.45, 0.50, cfg_.io_z,
        rgba(0.25f, 0.25f, 0.30f));
    if (!io_.rover_docked || !draw_rover_) {
      rover.action = Marker::DELETE;
    }
    arr.markers.push_back(rover);
    Marker deck_box = cube("io", 2, cfg_.io_x, bay_y, cfg_.io_z + box_.height / 2.0,
        box_.length, box_.width, box_.height, rgba(0.10f, 0.55f, 0.95f));
    if (!io_.box_present || !draw_rover_) {
      deck_box.action = Marker::DELETE;
    }
    arr.markers.push_back(deck_box);
    // The running order's target cell (green) and the last search's hit (cyan).
    const auto frame = [&](int ns_id, int c, int l, const std_msgs::msg::ColorRGBA & color,
        bool show) {
        Marker m = cube("highlight", ns_id, rack_->cell_x(c), cy,
            rack_->shelf_z(l) + g.cell_height / 2.0 - 0.02, g.cell_width - 0.04, g.depth + 0.04,
            g.cell_height - 0.06, color);
        if (!show) {
          m.action = Marker::DELETE;
        }
        return m;
      };
    const auto & tgt = stacker_->target();
    arr.markers.push_back(frame(0, tgt.io ? 0 : tgt.column, tgt.io ? 0 : tgt.level,
      rgba(0.1f, 0.9f, 0.2f, 0.35f), stacker_->busy() && !tgt.io));
    arr.markers.push_back(frame(1, std::max(found_column_, 0), std::max(found_level_, 0),
      rgba(0.1f, 0.8f, 0.9f, 0.30f), found_column_ >= 0));
    // The aisle's fence on the bay side (an opening in front of the bay).
    arr.markers.push_back(cube("fence", 0, (cfg_.io_x + 0.4 + rail_to) / 2.0,
      cfg_.rail_y - 0.42, 0.6, rail_to - cfg_.io_x - 0.4, 0.03, 1.2, rgba(0.9f, 0.9f, 0.2f, 0.4f)));
    marker_pub_->publish(arr);
  }

  std::unique_ptr<Rack> rack_;
  IoStation io_;
  StackerConfig cfg_;
  BoxSize box_;
  std::unique_ptr<Stacker> stacker_;
  std::unique_ptr<RackIndex> index_;
  TravelModel model_;
  int found_column_ = -1;
  int found_level_ = -1;
  double dt_ = 0.01;
  double last_feedback_ = 0.0;
  bool rack_dirty_ = true;
  bool io_dirty_ = true;
  bool fork_in_bay_ = false;
  bool draw_rover_ = true;
  std::shared_ptr<GoalHandle> active_;
  rclcpp_action::Server<TransferBox>::SharedPtr server_;
  rclcpp::Publisher<warehouse_interfaces::msg::StackerState>::SharedPtr state_pub_;
  rclcpp::Publisher<warehouse_interfaces::msg::RackState>::SharedPtr rack_pub_;
  rclcpp::Publisher<warehouse_interfaces::msg::IoState>::SharedPtr io_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Service<warehouse_interfaces::srv::SetIo>::SharedPtr set_io_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<warehouse_interfaces::srv::FindCell>::SharedPtr find_srv_;
  rclcpp::TimerBase::SharedPtr sim_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
};

}  // namespace warehouse_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<warehouse_sim::StackerSimNode>());
  rclcpp::shutdown();
  return 0;
}
