// Simulated floor robot (stands in for the rover until it drives here itself).
//
//   action   /warehouse/amr/go        AmrGo: to receiving, dispatch, park or io
//   service  /warehouse/amr/deck      SetDeck: a person loads / unloads the deck
//   topic    /warehouse/amr/state     AmrState, 20 Hz
//            /warehouse/amr/markers   MarkerArray: floor lanes, stations, robot, route
//
// The I/O bay with the stacker: it enters only while no forks are in the bay,
// docks by telling the stacker side (/warehouse/io/set, with what is on its
// deck), and leaves only once undocking is accepted there (refused while the
// forks are in). Docked, its deck is what the stacker side says it is.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "warehouse_interfaces/action/amr_go.hpp"
#include "warehouse_interfaces/msg/amr_state.hpp"
#include "warehouse_interfaces/msg/io_state.hpp"
#include "warehouse_interfaces/srv/set_deck.hpp"
#include "warehouse_interfaces/srv/set_io.hpp"
#include "warehouse_sim/amr.hpp"
#include "warehouse_sim/route_graph.hpp"

namespace warehouse_sim
{

using AmrGo = warehouse_interfaces::action::AmrGo;
using GoalHandle = rclcpp_action::ServerGoalHandle<AmrGo>;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

class AmrSimNode : public rclcpp::Node
{
public:
  AmrSimNode()
  : Node("amr_sim")
  {
    FloorLayout f;
    f.io_x = declare_parameter("floor.io_x", f.io_x);
    f.dock_y = declare_parameter("floor.dock_y", f.dock_y);
    f.predock_y = declare_parameter("floor.predock_y", f.predock_y);
    f.lane_y = declare_parameter("floor.lane_y", f.lane_y);
    f.receiving_x = declare_parameter("floor.receiving_x", f.receiving_x);
    f.dispatch_x = declare_parameter("floor.dispatch_x", f.dispatch_x);
    f.park_x = declare_parameter("floor.park_x", f.park_x);
    f.park_y = declare_parameter("floor.park_y", f.park_y);
    f.lane_speed = declare_parameter("floor.lane_speed", f.lane_speed);
    f.approach_speed = declare_parameter("floor.approach_speed", f.approach_speed);
    f.dock_speed = declare_parameter("floor.dock_speed", f.dock_speed);
    AmrConfig c;
    c.accel = declare_parameter("amr.accel", c.accel);
    c.turn_speed = declare_parameter("amr.turn_speed", c.turn_speed);
    c.turn_accel = declare_parameter("amr.turn_accel", c.turn_accel);
    length_ = declare_parameter("amr.length", 0.50);
    width_ = declare_parameter("amr.width", 0.45);
    deck_z_ = declare_parameter("amr.deck_z", 0.40);
    const std::string start = declare_parameter("amr.start", std::string("park"));
    const double rate = declare_parameter("sim_rate", 50.0);
    box_l_ = declare_parameter("box.length", 0.40);
    box_w_ = declare_parameter("box.width", 0.30);
    box_h_ = declare_parameter("box.height", 0.22);

    graph_ = make_floor(f);
    amr_ = std::make_unique<Amr>(graph_, c, start);
    dt_ = 1.0 / rate;

    state_pub_ = create_publisher<warehouse_interfaces::msg::AmrState>(
      "/warehouse/amr/state", 10);
    marker_pub_ = create_publisher<MarkerArray>("/warehouse/amr/markers", 10);
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    io_sub_ = create_subscription<warehouse_interfaces::msg::IoState>(
      "/warehouse/io/state", latched,
      [this](warehouse_interfaces::msg::IoState::SharedPtr m) {on_io(m);});
    set_io_ = create_client<warehouse_interfaces::srv::SetIo>("/warehouse/io/set");

    server_ = rclcpp_action::create_server<AmrGo>(
      this, "/warehouse/amr/go",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const AmrGo::Goal>) {
        return active_ ? rclcpp_action::GoalResponse::REJECT :
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<GoalHandle>) {
        amr_->cancel();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> h) {on_goal(h);});

    deck_srv_ = create_service<warehouse_interfaces::srv::SetDeck>(
      "/warehouse/amr/deck",
      [this](const std::shared_ptr<warehouse_interfaces::srv::SetDeck::Request> req,
      std::shared_ptr<warehouse_interfaces::srv::SetDeck::Response> res) {
        if (docked_) {
          res->ok = false;
          res->message = "docked in the I/O bay: the stacker handles the deck there";
          return;
        }
        box_ = req->box_present;
        item_ = box_ ? req->item_id : std::string();
        res->ok = true;
        res->message = "ok";
      });

    using std::chrono::duration;
    sim_timer_ = create_wall_timer(duration<double>(dt_), [this] {tick();});
    state_timer_ = create_wall_timer(duration<double>(0.05), [this] {publish_state();});
    marker_timer_ = create_wall_timer(duration<double>(0.1), [this] {publish_markers();});
    RCLCPP_INFO(get_logger(), "floor robot at %s", amr_->node().c_str());
  }

private:
  void on_io(warehouse_interfaces::msg::IoState::SharedPtr m)
  {
    io_ = m;
    if (docked_ && m->rover_docked) {
      // In the bay the deck is the stacker side's: it put a box on or took it.
      box_ = m->box_present;
      item_ = m->item_id;
    }
  }

  void on_goal(const std::shared_ptr<GoalHandle> h)
  {
    std::string why;
    if (!amr_->go(h->get_goal()->station, why)) {
      auto r = std::make_shared<AmrGo::Result>();
      r->success = false;
      r->message = why;
      h->abort(r);
      return;
    }
    active_ = h;
    elapsed_ = 0.0;
    leave_asked_ = false;
    last_feedback_ = 0.0;
  }

  void tick()
  {
    const bool was_busy = amr_->busy();
    gates();
    amr_->step(dt_);
    if (active_) {
      elapsed_ += dt_;
      last_feedback_ += dt_;
      if (last_feedback_ >= 0.2) {
        last_feedback_ = 0.0;
        auto fb = std::make_shared<AmrGo::Feedback>();
        fb->state = state_msg();
        fb->remaining_m = static_cast<float>(amr_->remaining());
        active_->publish_feedback(fb);
      }
    }
    if (was_busy && !amr_->busy() && amr_->node() == "io" && !amr_->canceled()) {
      need_dock_ = true;   // the order ends once the stacker side knows
    }
    if (need_dock_ && !dock_pending_) {
      dock();
    }
    if (active_ && amr_->finished() && !need_dock_ && !dock_pending_) {
      auto r = std::make_shared<AmrGo::Result>();
      r->success = !amr_->canceled();
      r->message = amr_->canceled() ? "stopped at " + amr_->node() : "at " + amr_->node();
      r->duration_s = static_cast<float>(elapsed_);
      if (amr_->canceled() && active_->is_canceling()) {
        active_->canceled(r);
      } else if (r->success) {
        active_->succeed(r);
      } else {
        active_->abort(r);
      }
      active_.reset();
      amr_->clear_finished();
    }
  }

  // Leave to enter or leave the bay.
  void gates()
  {
    const RouteStep * gate = amr_->gate();
    if (gate == nullptr) {
      return;
    }
    const std::string & to = graph_.node(graph_.edges()[static_cast<size_t>(gate->edge)].to).name;
    if (to == "io") {
      waiting_ = !io_ || io_->fork_in_bay || io_->rover_docked;
      if (!waiting_) {
        amr_->grant();
      }
      return;
    }
    // Leaving the bay: undock first; refused while the forks are in.
    waiting_ = true;
    if (leave_asked_ || !set_io_->service_is_ready()) {
      return;
    }
    leave_asked_ = true;
    auto req = std::make_shared<warehouse_interfaces::srv::SetIo::Request>();
    req->rover_docked = false;
    set_io_->async_send_request(req,
      [this](rclcpp::Client<warehouse_interfaces::srv::SetIo>::SharedFuture f) {
        if (f.get()->ok) {   // a SharedFuture: get() may be called again
          docked_ = false;
          amr_->grant();
        } else {
          // Try again shortly.
          retry_ = create_wall_timer(std::chrono::milliseconds(500), [this] {
              leave_asked_ = false;
              retry_->cancel();
            });
        }
      });
  }

  void dock()
  {
    if (!set_io_->service_is_ready()) {
      return;
    }
    dock_pending_ = true;
    auto req = std::make_shared<warehouse_interfaces::srv::SetIo::Request>();
    req->rover_docked = true;
    req->box_present = box_;
    req->item_id = item_;
    set_io_->async_send_request(req,
      [this](rclcpp::Client<warehouse_interfaces::srv::SetIo>::SharedFuture f) {
        const auto res = f.get();
        docked_ = res->ok;
        dock_pending_ = false;
        need_dock_ = false;
        if (!docked_) {
          RCLCPP_WARN(get_logger(), "the bay refused docking: %s", res->message.c_str());
        }
      });
  }

  warehouse_interfaces::msg::AmrState state_msg() const
  {
    using S = warehouse_interfaces::msg::AmrState;
    S s;
    s.header.stamp = now();
    s.header.frame_id = "warehouse";
    s.x = amr_->x();
    s.y = amr_->y();
    s.yaw = amr_->yaw();
    s.v = amr_->v();
    s.w = amr_->w();
    switch (amr_->mode()) {
      case Amr::Mode::Idle: s.mode = S::IDLE; break;
      case Amr::Mode::Moving: s.mode = S::MOVING; break;
      case Amr::Mode::Waiting: s.mode = S::WAITING; break;
      case Amr::Mode::Docked: s.mode = docked_ ? S::DOCKED : S::IDLE; break;
      case Amr::Mode::Fault: s.mode = S::FAULT; break;
    }
    s.station = amr_->busy() ? amr_->destination() : amr_->node();
    s.box_present = box_;
    s.item_id = item_;
    if (amr_->mode() == Amr::Mode::Waiting) {
      s.message = "waiting at the bay";
    }
    return s;
  }

  void publish_state() {state_pub_->publish(state_msg());}

  Marker make(const std::string & ns, int id, int type) const
  {
    Marker m;
    m.header.frame_id = "warehouse";
    m.header.stamp = now();
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.color.a = 1.0f;
    return m;
  }

  void publish_markers()
  {
    MarkerArray arr;
    // Lanes of the route network and the stations.
    Marker lanes = make("floor", 0, Marker::LINE_LIST);
    lanes.scale.x = 0.04;
    lanes.color.r = lanes.color.g = lanes.color.b = 0.55f;
    for (const GraphEdge & e : graph_.edges()) {
      geometry_msgs::msg::Point a, b;
      a.x = graph_.node(e.from).x;
      a.y = graph_.node(e.from).y;
      b.x = graph_.node(e.to).x;
      b.y = graph_.node(e.to).y;
      a.z = b.z = 0.01;
      lanes.points.push_back(a);
      lanes.points.push_back(b);
    }
    arr.markers.push_back(lanes);
    int id = 1;
    for (const GraphNode & n : graph_.nodes()) {
      if (n.name.rfind("j_", 0) == 0) {
        continue;
      }
      Marker disc = make("floor", id++, Marker::CYLINDER);
      disc.pose.position.x = n.x;
      disc.pose.position.y = n.y;
      disc.pose.position.z = 0.005;
      disc.scale.x = disc.scale.y = 0.30;
      disc.scale.z = 0.01;
      disc.color.r = 0.2f;
      disc.color.g = 0.6f;
      disc.color.b = 0.9f;
      disc.color.a = 0.6f;
      arr.markers.push_back(disc);
      Marker label = make("floor", id++, Marker::TEXT_VIEW_FACING);
      label.pose.position.x = n.x;
      label.pose.position.y = n.y - 0.35;
      label.pose.position.z = 0.15;
      label.scale.z = 0.18;
      label.color.r = label.color.g = label.color.b = 0.95f;
      label.text = n.name;
      arr.markers.push_back(label);
    }
    // The planned route still ahead.
    Marker path = make("route", 0, Marker::LINE_STRIP);
    path.scale.x = 0.05;
    path.color.r = 0.1f;
    path.color.g = 0.9f;
    path.color.b = 0.9f;
    const auto & route = amr_->route();
    if (amr_->route_index() < route.size()) {
      geometry_msgs::msg::Point p;
      p.x = amr_->x();
      p.y = amr_->y();
      p.z = 0.02;
      path.points.push_back(p);
      for (size_t i = amr_->route_index(); i < route.size(); ++i) {
        p.x = route[i].x1;
        p.y = route[i].y1;
        path.points.push_back(p);
      }
    } else {
      path.action = Marker::DELETE;
    }
    arr.markers.push_back(path);
    // The robot, its nose, and the box on its deck.
    const double c = std::cos(amr_->yaw() / 2.0), s = std::sin(amr_->yaw() / 2.0);
    Marker body = make("amr", 0, Marker::CUBE);
    body.pose.position.x = amr_->x();
    body.pose.position.y = amr_->y();
    body.pose.position.z = deck_z_ / 2.0;
    body.pose.orientation.z = s;
    body.pose.orientation.w = c;
    body.scale.x = length_;
    body.scale.y = width_;
    body.scale.z = deck_z_;
    const bool waiting = amr_->mode() == Amr::Mode::Waiting;
    body.color.r = waiting ? 0.9f : 0.25f;
    body.color.g = waiting ? 0.6f : 0.3f;
    body.color.b = waiting ? 0.1f : 0.35f;
    arr.markers.push_back(body);
    Marker nose = make("amr", 1, Marker::ARROW);
    nose.pose = body.pose;
    nose.pose.position.z = deck_z_ + 0.02;
    nose.scale.x = length_ / 2.0 + 0.1;
    nose.scale.y = 0.06;
    nose.scale.z = 0.06;
    nose.color.r = 1.0f;
    nose.color.g = 1.0f;
    nose.color.b = 1.0f;
    arr.markers.push_back(nose);
    Marker deck = make("amr", 2, Marker::CUBE);
    deck.pose = body.pose;
    deck.pose.position.z = deck_z_ + box_h_ / 2.0;
    // The box sits across the deck (its long side along the robot's y): the
    // forks come in over the robot's nose.
    deck.scale.x = box_w_;
    deck.scale.y = box_l_;
    deck.scale.z = box_h_;
    deck.color.r = 0.1f;
    deck.color.g = 0.55f;
    deck.color.b = 0.95f;
    if (!box_) {
      deck.action = Marker::DELETE;
    }
    arr.markers.push_back(deck);
    Marker tag = make("amr", 3, Marker::TEXT_VIEW_FACING);
    tag.pose.position.x = amr_->x();
    tag.pose.position.y = amr_->y();
    tag.pose.position.z = deck_z_ + 0.45;
    tag.scale.z = 0.16;
    tag.color.r = tag.color.g = tag.color.b = 1.0f;
    tag.text = box_ ? item_ : std::string("rover");
    arr.markers.push_back(tag);
    marker_pub_->publish(arr);
  }

  RouteGraph graph_;
  std::unique_ptr<Amr> amr_;
  double dt_ = 0.02;
  double length_ = 0.5, width_ = 0.45, deck_z_ = 0.4;
  double box_l_ = 0.4, box_w_ = 0.3, box_h_ = 0.22;
  bool box_ = false;
  std::string item_;
  bool docked_ = false;
  bool dock_pending_ = false;
  bool need_dock_ = false;
  bool leave_asked_ = false;
  bool waiting_ = false;
  double elapsed_ = 0.0;
  double last_feedback_ = 0.0;
  warehouse_interfaces::msg::IoState::SharedPtr io_;
  std::shared_ptr<GoalHandle> active_;
  rclcpp_action::Server<AmrGo>::SharedPtr server_;
  rclcpp::Publisher<warehouse_interfaces::msg::AmrState>::SharedPtr state_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<warehouse_interfaces::msg::IoState>::SharedPtr io_sub_;
  rclcpp::Client<warehouse_interfaces::srv::SetIo>::SharedPtr set_io_;
  rclcpp::Service<warehouse_interfaces::srv::SetDeck>::SharedPtr deck_srv_;
  rclcpp::TimerBase::SharedPtr sim_timer_, state_timer_, marker_timer_, retry_;
};

}  // namespace warehouse_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<warehouse_sim::AmrSimNode>());
  rclcpp::shutdown();
  return 0;
}
