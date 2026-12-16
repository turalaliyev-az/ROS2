// Rover adapter: the real rover, through its own Nav2, as the warehouse's
// floor robot. Serves the warehouse manager exactly what amr_sim serves:
//
//   action   /warehouse/amr/go        AmrGo: receiving, dispatch, park or io
//   service  /warehouse/amr/deck      SetDeck: a person loads / unloads the deck
//   topic    /warehouse/amr/state     AmrState, 20 Hz
//
// Stations: Nav2's navigate_to_pose. The I/O bay: Nav2 to the bay's staging
// pose, then - once no forks are in the bay - the bay docking server's
// dock_robot (opennav_docking, the bay measured in the lidar scan by
// bay_detector); out of it backwards with undock_robot, only after the
// stacker side has accepted the undocking (/warehouse/io/set; refused while
// its forks are in the bay). Docked, the deck is what the stacker side says.
//
// The rover's collision monitor stops it for anything within 30 cm of its nose
// (FrontStop); in the bay the fence is 13 cm ahead, so that zone is held off
// (/front_stop/hold, for rover_depth's front_stop_gate) from driving in until
// it has backed out again.
//
// Refuses to move with a drive fault (motor_bridge's /drive/fault) or while
// AMCL does not know well enough where the robot is - first asking AMCL to
// settle on the scan where it stands (request_nomotion_update: standing still
// it does not update by itself); a drive fault during a trip stops it.

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/dock_robot.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/undock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "warehouse_interfaces/action/amr_go.hpp"
#include "warehouse_interfaces/msg/amr_state.hpp"
#include "warehouse_interfaces/msg/io_state.hpp"
#include "warehouse_interfaces/srv/set_deck.hpp"
#include "warehouse_interfaces/srv/set_io.hpp"

namespace rover_warehouse
{

using AmrGo = warehouse_interfaces::action::AmrGo;
using AmrState = warehouse_interfaces::msg::AmrState;
using IoState = warehouse_interfaces::msg::IoState;
using SetIo = warehouse_interfaces::srv::SetIo;
using SetDeck = warehouse_interfaces::srv::SetDeck;
using Navigate = nav2_msgs::action::NavigateToPose;
using Dock = nav2_msgs::action::DockRobot;
using Undock = nav2_msgs::action::UndockRobot;
using ServerGoal = rclcpp_action::ServerGoalHandle<AmrGo>;

namespace
{
struct Pose
{
  double x = 0.0, y = 0.0, yaw = 0.0;
};

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::msg::PoseStamped stamped(const Pose & p, const rclcpp::Time & t)
{
  geometry_msgs::msg::PoseStamped m;
  m.header.frame_id = "map";
  m.header.stamp = t;
  m.pose.position.x = p.x;
  m.pose.position.y = p.y;
  m.pose.orientation.z = std::sin(p.yaw / 2.0);
  m.pose.orientation.w = std::cos(p.yaw / 2.0);
  return m;
}
}  // namespace

class RoverAdapter : public rclcpp::Node
{
public:
  RoverAdapter()
  : Node("rover_adapter")
  {
    const double up = M_PI / 2.0;
    const double io_x = declare_parameter("floor.io_x", -0.60);
    const double dock_y = declare_parameter("floor.dock_y", -1.05);
    const double lane_y = declare_parameter("floor.lane_y", -2.60);
    const double receiving_x = declare_parameter("floor.receiving_x", -3.20);
    const double dispatch_x = declare_parameter("floor.dispatch_x", 4.50);
    const double park_x = declare_parameter("floor.park_x", -2.20);
    const double park_y = declare_parameter("floor.park_y", -1.50);
    bay_half_ = declare_parameter("bay.half_width", 0.45);
    bay_from_y_ = declare_parameter("bay.from_y", -1.45);
    const double staging = declare_parameter("staging_distance", 1.25);   // = io_bay's -staging_x_offset
    max_std_ = declare_parameter("max_localization_std", 0.5);            // m, as the web server
    settle_std_ = declare_parameter("settle_localization_std", 0.10);      // m, aimed at first
    dock_type_ = declare_parameter("dock_type", std::string("io_bay"));
    const std::string dock_ns = declare_parameter("docking_server", std::string("/warehouse"));

    stations_["receiving"] = Pose{receiving_x, lane_y, M_PI};
    stations_["dispatch"] = Pose{dispatch_x, lane_y, 0.0};
    stations_["park"] = Pose{park_x, park_y, up};
    stations_["io"] = Pose{io_x, dock_y, up};
    dock_ = stations_["io"];
    staging_ = Pose{io_x, dock_y - staging, up};

    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);

    nav_ = rclcpp_action::create_client<Navigate>(this, "/navigate_to_pose");
    dock_client_ = rclcpp_action::create_client<Dock>(this, dock_ns + "/dock_robot");
    undock_client_ = rclcpp_action::create_client<Undock>(this, dock_ns + "/undock_robot");
    set_io_ = create_client<SetIo>("/warehouse/io/set");
    hold_pub_ = create_publisher<std_msgs::msg::Bool>("/front_stop/hold",
        rclcpp::QoS(1).transient_local().reliable());
    nomotion_ = create_client<std_srvs::srv::Empty>("/request_nomotion_update");

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    io_sub_ = create_subscription<IoState>("/warehouse/io/state", latched,
        [this](IoState::SharedPtr m) {on_io(m);});
    fault_sub_ = create_subscription<std_msgs::msg::String>("/drive/fault", latched,
        [this](std_msgs::msg::String::SharedPtr m) {fault_ = m->data;});
    amcl_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", latched,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
        amcl_std_ = std::sqrt(std::max({m->pose.covariance[0], m->pose.covariance[7], 0.0}));
      });

    state_pub_ = create_publisher<AmrState>("/warehouse/amr/state", 10);
    server_ = rclcpp_action::create_server<AmrGo>(this, "/warehouse/amr/go",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const AmrGo::Goal>) {
          return active_ ? rclcpp_action::GoalResponse::REJECT :
          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<ServerGoal>) {
          cancel();
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<ServerGoal> h) {start(h);});

    deck_srv_ = create_service<SetDeck>("/warehouse/amr/deck",
        [this](const std::shared_ptr<SetDeck::Request> req, std::shared_ptr<SetDeck::Response> res) {
          if (docked_ || phase_ == Phase::Docking || phase_ == Phase::Reporting) {
            res->ok = false;
            res->message = "docked in the I/O bay: the stacker handles the deck there";
            return;
          }
          box_ = req->box_present;
          item_ = box_ ? req->item_id : std::string();
          res->ok = true;
          res->message = "ok";
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {tick();});
    RCLCPP_INFO(get_logger(), "rover adapter: bay at (%.2f, %.2f), staging %.2f m before it",
      dock_.x, dock_.y, staging);
  }

private:
  enum class Phase { Idle, Settling, Leaving, Undocking, Driving, Gate, Docking, Reporting };

  // ---------------------------------------------------------------- the trip

  void start(const std::shared_ptr<ServerGoal> h)
  {
    active_ = h;
    target_ = h->get_goal()->station;
    canceled_ = false;
    abort_reason_.clear();
    last_error_.clear();
    remaining_ = 0.0;
    started_ = now();
    if (stations_.count(target_) == 0) {
      finish(false, "unknown station: " + target_);
      return;
    }
    const std::string why = blockers();
    if (!why.empty()) {
      finish(false, why);
      return;
    }
    if (amcl_std_ > settle_std_) {
      phase_ = Phase::Settling;   // tick() goes on once AMCL is sure enough
      settle_tries_ = 0;
      ++seq_;
      return;
    }
    go_on();
  }

  void go_on()
  {
    if (docked_) {
      if (target_ == "io") {
        finish(true, "at io");
        return;
      }
      leave();
    } else if (in_bay()) {
      undock();   // stopped part way in (a docking given up): straight back out first
    } else {
      drive();
    }
  }

  // Out of the bay: the stacker side first (refused while its forks are in).
  void leave()
  {
    phase_ = Phase::Leaving;
    const uint64_t seq = ++seq_;
    if (!set_io_->service_is_ready()) {
      retry(seq, [this] {leave();});
      return;
    }
    auto req = std::make_shared<SetIo::Request>();
    req->rover_docked = false;
    set_io_->async_send_request(req, [this, seq](rclcpp::Client<SetIo>::SharedFuture f) {
        if (seq != seq_) {
          return;
        }
        const auto res = f.get();
        if (res->ok) {
          docked_ = false;
          undock();
        } else {
          wait_text_ = res->message;
          retry(seq, [this] {leave();});
        }
      });
  }

  // The collision monitor's front stop zone held off (in the bay) or not:
  // rover_depth's front_stop_gate owns the zone and follows this.
  void front_stop(bool on)
  {
    if (front_stop_on_ == on) {
      return;
    }
    front_stop_on_ = on;
    std_msgs::msg::Bool m;
    m.data = !on;
    hold_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "front stop zone %s", on ? "on" : "held off (in the bay)");
  }

  void undock()
  {
    phase_ = Phase::Undocking;
    front_stop(false);   // the fence is 13 cm ahead
    const uint64_t seq = ++seq_;
    if (!undock_client_->action_server_is_ready()) {
      finish(false, "the bay docking server is not running");
      return;
    }
    Undock::Goal goal;
    goal.dock_type = dock_type_;
    goal.max_undocking_time = 30.0f;
    rclcpp_action::Client<Undock>::SendGoalOptions o;
    o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<Undock>::SharedPtr g) {
        if (seq != seq_) {
          return;
        }
        if (!g) {
          finish(false, "undocking refused by the docking server");
          return;
        }
        undock_goal_ = g;
        if (canceled_ || !abort_reason_.empty()) {
          undock_client_->async_cancel_goal(g);
        }
      };
    o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<Undock>::WrappedResult & r) {
        if (seq != seq_) {
          return;
        }
        undock_goal_.reset();
        if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result->success) {
          front_stop(true);   // out of the bay
          drive();
        } else {
          finish(false, "could not back out of the bay" +
            (r.result && !r.result->error_msg.empty() ? ": " + r.result->error_msg : std::string()));
        }
      };
    undock_client_->async_send_goal(goal, o);
  }

  // To the station, or to the bay's staging pose.
  void drive()
  {
    if (canceled_ || !abort_reason_.empty()) {
      finish(false, abort_reason_.empty() ? "stopped" : abort_reason_);
      return;
    }
    phase_ = Phase::Driving;
    const uint64_t seq = ++seq_;
    if (!nav_->action_server_is_ready()) {
      finish(false, "Nav2 is not running (navigation mode not ready)");
      return;
    }
    Navigate::Goal goal;
    goal.pose = stamped(target_ == "io" ? staging_ : stations_[target_], now());
    rclcpp_action::Client<Navigate>::SendGoalOptions o;
    o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<Navigate>::SharedPtr g) {
        if (seq != seq_) {
          return;
        }
        if (!g) {
          finish(false, "Nav2 refused the goal");
          return;
        }
        nav_goal_ = g;
        if (canceled_ || !abort_reason_.empty()) {
          nav_->async_cancel_goal(g);
        }
      };
    o.feedback_callback = [this, seq](rclcpp_action::ClientGoalHandle<Navigate>::SharedPtr,
      const std::shared_ptr<const Navigate::Feedback> fb) {
        if (seq == seq_) {
          remaining_ = fb->distance_remaining +
            (target_ == "io" ? std::hypot(dock_.x - staging_.x, dock_.y - staging_.y) : 0.0);
        }
      };
    o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<Navigate>::WrappedResult & r) {
        if (seq != seq_) {
          return;
        }
        nav_goal_.reset();
        if (r.code != rclcpp_action::ResultCode::SUCCEEDED) {
          finish(false, !abort_reason_.empty() ? abort_reason_ :
            canceled_ ? "stopped" : "Nav2 could not reach " + target_);
          return;
        }
        if (target_ == "io") {
          phase_ = Phase::Gate;   // tick() docks once the bay is free
          ++seq_;
        } else {
          finish(true, "at " + target_);
        }
      };
    nav_->async_send_goal(goal, o);
  }

  // Into the bay: the docking server measures it in the scan and drives in.
  void dock()
  {
    phase_ = Phase::Docking;
    front_stop(false);   // it drives up to 13 cm of the fence
    const uint64_t seq = ++seq_;
    if (!dock_client_->action_server_is_ready()) {
      finish(false, "the bay docking server is not running");
      return;
    }
    Dock::Goal goal;
    goal.use_dock_id = false;
    goal.dock_pose = stamped(dock_, now());
    goal.dock_type = dock_type_;
    goal.navigate_to_staging_pose = false;   // already there, by Nav2
    rclcpp_action::Client<Dock>::SendGoalOptions o;
    o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<Dock>::SharedPtr g) {
        if (seq != seq_) {
          return;
        }
        if (!g) {
          finish(false, "docking refused by the docking server");
          return;
        }
        dock_goal_ = g;
        if (canceled_ || !abort_reason_.empty()) {
          dock_client_->async_cancel_goal(g);
        }
      };
    o.feedback_callback = [this, seq](rclcpp_action::ClientGoalHandle<Dock>::SharedPtr,
      const std::shared_ptr<const Dock::Feedback> fb) {
        if (seq == seq_) {
          dock_state_ = fb->state;
          retries_ = fb->num_retries;
        }
      };
    o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<Dock>::WrappedResult & r) {
        if (seq != seq_) {
          return;
        }
        dock_goal_.reset();
        if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result->success) {
          report_docked();
          return;
        }
        std::string why = !abort_reason_.empty() ? abort_reason_ : canceled_ ? "stopped" :
          "could not dock in the bay";
        if (r.result && r.result->error_code != 0) {
          why += " (" + dock_error(r.result->error_code) + ")";
        }
        finish(false, why);
      };
    dock_state_ = 0;
    retries_ = 0;
    dock_client_->async_send_goal(goal, o);
  }

  // Docked: tell the stacker side, with what is on the deck.
  void report_docked()
  {
    phase_ = Phase::Reporting;
    const uint64_t seq = ++seq_;
    if (!set_io_->service_is_ready()) {
      retry(seq, [this] {report_docked();});
      return;
    }
    auto req = std::make_shared<SetIo::Request>();
    req->rover_docked = true;
    req->box_present = box_;
    req->item_id = item_;
    set_io_->async_send_request(req, [this, seq](rclcpp::Client<SetIo>::SharedFuture f) {
        if (seq != seq_) {
          return;
        }
        const auto res = f.get();
        docked_ = res->ok;
        if (res->ok) {
          finish(true, "at io");
        } else {
          finish(false, "the bay refused the docking: " + res->message);
        }
      });
  }

  void retry(uint64_t seq, std::function<void()> again)
  {
    retry_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this, seq, again] {
        retry_timer_->cancel();
        if (seq != seq_ || !active_) {
          return;
        }
        if (canceled_ || !abort_reason_.empty()) {
          finish(false, abort_reason_.empty() ? "stopped" : abort_reason_);
          return;
        }
        again();
      });
  }

  void cancel()
  {
    canceled_ = true;
    stop_motion();
  }

  // Ask whatever moves the robot now to stop; its result ends the trip.
  void stop_motion()
  {
    if (nav_goal_) {
      nav_->async_cancel_goal(nav_goal_);
    }
    if (dock_goal_) {
      dock_client_->async_cancel_goal(dock_goal_);
    }
    if (undock_goal_) {
      undock_client_->async_cancel_goal(undock_goal_);
    }
  }

  void finish(bool ok, const std::string & message)
  {
    ++seq_;
    phase_ = Phase::Idle;
    wait_text_.clear();
    if (!docked_ && !in_bay()) {
      front_stop(true);
    }
    if (!ok) {
      last_error_ = message;
      RCLCPP_WARN(get_logger(), "%s: %s", target_.c_str(), message.c_str());
    }
    if (!active_) {
      return;
    }
    auto r = std::make_shared<AmrGo::Result>();
    r->success = ok;
    r->message = message;
    r->duration_s = static_cast<float>((now() - started_).seconds());
    if (canceled_ && active_->is_canceling()) {
      active_->canceled(r);
    } else if (ok) {
      active_->succeed(r);
    } else {
      active_->abort(r);
    }
    active_.reset();
  }

  static std::string dock_error(uint16_t code)
  {
    switch (code) {
      case Dock::Result::FAILED_TO_STAGE: return "not at the staging pose";
      case Dock::Result::FAILED_TO_DETECT_DOCK: return "the bay was not found in the scan";
      case Dock::Result::FAILED_TO_CONTROL: return "could not drive in";
      case Dock::Result::DOCK_NOT_VALID: return "no such dock type";
      default: return "error " + std::to_string(code);
    }
  }

  // ---------------------------------------------------------------- state

  std::string blockers()
  {
    if (!fault_.empty()) {
      return "drive fault: check the wheels, then clear it on the rover's panel";
    }
    if (!pose_ok_) {
      return "the rover's position in the map is unknown (navigation mode not ready)";
    }
    return "";
  }

  // AMCL standing still: a scan update without motion every 0.2 s, until its
  // spread is down to settle_std, for up to 3 s; then max_std is the limit.
  void settle()
  {
    if (canceled_) {
      finish(false, "stopped");
    } else if (amcl_std_ <= settle_std_ || (settle_tries_ >= 15 && amcl_std_ <= max_std_)) {
      RCLCPP_INFO(get_logger(), "AMCL settled (spread %.2f m) after %d updates", amcl_std_,
        settle_tries_);
      go_on();
    } else if (++settle_ticks_ % 4 == 0) {
      if (settle_tries_ >= 15) {
        finish(false, "the rover's position is not precise enough (spread " +
          std::to_string(static_cast<int>(amcl_std_ * 100)) +
          " cm; localise it on its panel)");
      } else if (nomotion_->service_is_ready()) {
        ++settle_tries_;
        nomotion_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
      }
    }
  }

  bool in_bay() const
  {
    // Its centre less than its half length (with a margin) before the guides: its nose is in.
    return pose_ok_ && std::abs(pose_.x - dock_.x) < bay_half_ && pose_.y > bay_from_y_ - 0.35 &&
           pose_.y < dock_.y + 0.3;
  }

  void on_io(IoState::SharedPtr m)
  {
    io_ = m;
    if (docked_ && m->rover_docked) {
      box_ = m->box_present;
      item_ = m->item_id;
    }
  }

  bool lookup(const std::string & target, Pose & out)
  {
    try {
      const auto t = tf_->lookupTransform(target, "base_footprint", tf2::TimePointZero);
      out = Pose{t.transform.translation.x, t.transform.translation.y,
        yaw_of(t.transform.rotation)};
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void tick()
  {
    pose_ok_ = lookup("map", pose_);
    // Speed from odometry (smooth, unlike the map pose's AMCL corrections).
    Pose odom;
    const rclcpp::Time t = now();
    if (lookup("odom", odom)) {
      if (have_odom_) {
        const double dt = (t - odom_time_).seconds();
        if (dt > 1e-3) {
          const double dx = odom.x - odom_.x, dy = odom.y - odom_.y;
          const double v = (dx * std::cos(odom_.yaw) + dy * std::sin(odom_.yaw)) / dt;
          const double w = std::remainder(odom.yaw - odom_.yaw, 2.0 * M_PI) / dt;
          v_ += 0.5 * (v - v_);
          w_ += 0.5 * (w - w_);
        }
      }
      odom_ = odom;
      odom_time_ = t;
      have_odom_ = true;
    }

    // After a restart: does the stacker side think the rover is docked?
    if (!startup_checked_ && io_ && pose_ok_) {
      if (io_->rover_docked && in_bay()) {
        startup_checked_ = true;
        docked_ = true;
        box_ = io_->box_present;
        item_ = io_->item_id;
        RCLCPP_INFO(get_logger(), "starting docked in the I/O bay");
        front_stop(false);
      } else if (!io_->rover_docked) {
        startup_checked_ = true;
      } else if (set_io_->service_is_ready()) {
        // Not here: the forks must not reach into an empty bay.
        startup_checked_ = true;
        auto req = std::make_shared<SetIo::Request>();
        req->rover_docked = false;
        set_io_->async_send_request(req);
        RCLCPP_WARN(get_logger(), "the bay said docked, but the rover is not there: undocked it");
      }
    }

    if (active_ && !fault_.empty() && abort_reason_.empty() &&
      (phase_ == Phase::Driving || phase_ == Phase::Docking || phase_ == Phase::Undocking))
    {
      abort_reason_ = "drive fault: stopped";
      stop_motion();
    }
    if (active_ && phase_ == Phase::Settling) {
      settle();
    }
    if (active_ && phase_ == Phase::Gate) {
      if (canceled_ || !abort_reason_.empty()) {
        finish(false, abort_reason_.empty() ? "stopped" : abort_reason_);
      } else if (io_ && !io_->fork_in_bay && !io_->rover_docked) {
        dock();
      }
    }

    const AmrState s = state_msg();
    state_pub_->publish(s);
    if (active_ && ++feedback_count_ % 4 == 0) {
      auto fb = std::make_shared<AmrGo::Feedback>();
      fb->state = s;
      fb->remaining_m = static_cast<float>(remaining_);
      active_->publish_feedback(fb);
    }
  }

  std::string here() const
  {
    if (docked_) {
      return "io";
    }
    for (const auto & [name, p] : stations_) {
      if (name != "io" && pose_ok_ && std::hypot(pose_.x - p.x, pose_.y - p.y) < 0.4) {
        return name;
      }
    }
    return "";
  }

  AmrState state_msg() const
  {
    AmrState s;
    s.header.stamp = now();
    s.header.frame_id = "warehouse";   // = map
    s.x = pose_.x;
    s.y = pose_.y;
    s.yaw = pose_.yaw;
    s.v = v_;
    s.w = w_;
    const bool busy = phase_ != Phase::Idle;
    if (!fault_.empty()) {
      s.mode = AmrState::FAULT;
      s.message = "drive fault";
    } else if (phase_ == Phase::Gate || phase_ == Phase::Leaving || phase_ == Phase::Settling) {
      s.mode = AmrState::WAITING;
      s.message = phase_ == Phase::Gate ? "waiting at the bay" :
        phase_ == Phase::Settling ? "localising (AMCL) before moving" :
        "waiting to leave the bay: " + wait_text_;
    } else if (busy) {
      s.mode = AmrState::MOVING;
      if (phase_ == Phase::Docking) {
        static const char * const text[] = {"docking", "docking: to the staging pose",
          "docking: looking for the bay", "docking: driving in", "docking", "docking: retrying"};
        s.message = dock_state_ < 6 ? text[dock_state_] : "docking";
        if (retries_ > 0) {
          s.message += " (retry " + std::to_string(retries_) + ")";
        }
      } else if (phase_ == Phase::Undocking) {
        s.message = "backing out of the bay";
      }
    } else if (docked_) {
      s.mode = AmrState::DOCKED;
    } else {
      s.mode = AmrState::IDLE;
      s.message = last_error_;
    }
    if (!pose_ok_) {
      s.message = "position unknown";
    }
    s.station = busy ? target_ : here();
    s.box_present = box_;
    s.item_id = item_;
    return s;
  }

  std::map<std::string, Pose> stations_;
  Pose dock_, staging_;
  double bay_half_ = 0.45, bay_from_y_ = -1.45, max_std_ = 0.5, settle_std_ = 0.10;
  std::string dock_type_;

  Phase phase_ = Phase::Idle;
  uint64_t seq_ = 0;          // the current step; older callbacks are ignored
  std::string target_;
  bool canceled_ = false;
  std::string abort_reason_, last_error_, wait_text_;
  double remaining_ = 0.0;
  rclcpp::Time started_;
  uint16_t dock_state_ = 0;
  uint16_t retries_ = 0;
  unsigned feedback_count_ = 0;
  int settle_tries_ = 0;
  unsigned settle_ticks_ = 0;

  bool docked_ = false;
  bool box_ = false;
  std::string item_;
  bool startup_checked_ = false;
  IoState::SharedPtr io_;
  std::string fault_;
  double amcl_std_ = 0.0;
  bool pose_ok_ = false;
  Pose pose_;
  bool have_odom_ = false;
  Pose odom_;
  rclcpp::Time odom_time_;
  double v_ = 0.0, w_ = 0.0;

  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp_action::Client<Navigate>::SharedPtr nav_;
  rclcpp_action::Client<Dock>::SharedPtr dock_client_;
  rclcpp_action::Client<Undock>::SharedPtr undock_client_;
  rclcpp_action::ClientGoalHandle<Navigate>::SharedPtr nav_goal_;
  rclcpp_action::ClientGoalHandle<Dock>::SharedPtr dock_goal_;
  rclcpp_action::ClientGoalHandle<Undock>::SharedPtr undock_goal_;
  rclcpp::Client<SetIo>::SharedPtr set_io_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hold_pub_;
  std::optional<bool> front_stop_on_;   // as last asked (unknown at start)
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr nomotion_;
  rclcpp::Subscription<IoState>::SharedPtr io_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Publisher<AmrState>::SharedPtr state_pub_;
  rclcpp_action::Server<AmrGo>::SharedPtr server_;
  rclcpp::Service<SetDeck>::SharedPtr deck_srv_;
  rclcpp::TimerBase::SharedPtr timer_, retry_timer_;
  std::shared_ptr<ServerGoal> active_;
};

}  // namespace rover_warehouse

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_warehouse::RoverAdapter>());
  rclcpp::shutdown();
  return 0;
}
