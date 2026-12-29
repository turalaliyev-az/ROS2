// orders_node: the delivery orders (order_book.hpp) on ROS topics, for the web
// panel, which starts this program, drives the trips and shows the rest.
//
//   orders/command (std_msgs/String, JSON)  {"cmd": "submit", "map", "from", "to",
//       "recipient", "note"} | {"cmd": "cancel"|"loaded"|"taken", "id"} |
//       {"cmd": "code", "id", "code"} | {"cmd": "pause"} | {"cmd": "resume"} |
//       {"cmd": "trip", "seq", "result", "why"}
//   orders/state (JSON, latched)  every order, and the trip wanted now
//   orders/event (JSON)           {"level", "text"} for the operator
#include <chrono>
#include <memory>
#include <string>

#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "rover_files/safe_json.hpp"
#include "rover_orders/order_book.hpp"

namespace rover_orders
{

namespace
{

using json = nlohmann::json;

double steady()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double wall()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string text_of(const json & j)
{
  return j.dump(-1, ' ', false, json::error_handler_t::replace);
}

}  // namespace

class OrdersNode : public rclcpp::Node
{
public:
  OrdersNode()
  : Node("rover_orders"), path_(declare_parameter<std::string>("store", "")),
    // Trips numbered from the start time: never a number of an earlier run.
    book_(limits(), random_code, wall, static_cast<int64_t>(wall()) * 1000)
  {
    state_pub_ = create_publisher<std_msgs::msg::String>(
      "orders/state", rclcpp::QoS(1).transient_local().reliable());
    event_pub_ = create_publisher<std_msgs::msg::String>("orders/event", 20);
    load();
    command_sub_ = create_subscription<std_msgs::msg::String>(
      "orders/command", 20, [this](std_msgs::msg::String::SharedPtr m) {on_command(m->data);});
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {tick();});
  }

private:
  Limits limits()
  {
    Limits l;
    l.loading_s = declare_parameter<double>("loading_s", l.loading_s);
    l.handover_s = declare_parameter<double>("handover_s", l.handover_s);
    l.taking_s = declare_parameter<double>("taking_s", l.taking_s);
    l.depart_s = declare_parameter<double>("depart_s", l.depart_s);
    l.go_home = declare_parameter<bool>("go_home", l.go_home);
    return l;
  }

  void load()
  {
    if (path_.empty()) {
      RCLCPP_WARN(get_logger(), "no 'store' file given: orders are lost when this program ends");
      return;
    }
    json saved;
    rover_files::Loaded how = rover_files::load_file(path_, saved);
    if (how == rover_files::Loaded::Ok || how == rover_files::Loaded::FromCopy) {
      try {
        book_.restore(saved);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "%s: %s", path_.c_str(), e.what());
        how = rover_files::Loaded::Lost;
      }
    }
    if (how == rover_files::Loaded::FromCopy) {
      event("warn", "Sifarişlər faylı zədələnmişdi, ehtiyat nüsxədən bərpa edildi");
    } else if (how == rover_files::Loaded::Lost) {
      event("error", "Sifarişlər faylı oxunmadı: əvvəlki sifarişlər itdi, robotda yük qalıbsa "
        "götürün");
    }
  }

  void on_command(const std::string & data)
  {
    std::string why;
    try {
      const json c = json::parse(data);
      const std::string cmd = c.at("cmd").get<std::string>();
      const double now = steady();
      if (cmd == "submit") {
        why = book_.submit(
          c.at("map").get<std::string>(), c.at("from").get<std::string>(),
          c.at("to").get<std::string>(), c.value("recipient", ""), c.value("note", ""), now);
      } else if (cmd == "cancel") {
        why = book_.cancel(c.at("id").get<uint32_t>(), now);
      } else if (cmd == "loaded") {
        why = book_.loaded(c.at("id").get<uint32_t>(), now);
      } else if (cmd == "taken") {
        why = book_.taken(c.at("id").get<uint32_t>(), now);
      } else if (cmd == "code") {
        why = book_.enter_code(c.at("id").get<uint32_t>(), c.at("code").get<std::string>(), now);
      } else if (cmd == "pause") {
        book_.pause("operator dayandırdı");
      } else if (cmd == "resume") {
        book_.resume(now);
      } else if (cmd == "trip") {
        book_.trip_result(
          c.at("seq").get<int64_t>(), c.at("result").get<std::string>(), c.value("why", ""), now);
      } else {
        RCLCPP_WARN(get_logger(), "unknown command '%s'", cmd.c_str());
      }
    } catch (const json::exception & e) {
      RCLCPP_WARN(get_logger(), "bad command: %s", e.what());
      return;
    }
    if (!why.empty()) {
      event("error", "Sifariş: " + why);
    }
    tick();
  }

  void tick()
  {
    book_.tick(steady());
    if (book_.take_changed()) {
      unsaved_ = !path_.empty();
    }
    // A full disk: the robot goes on with the orders, and tries again.
    if (unsaved_ && steady() >= save_again_) {
      try {
        rover_files::save_file(path_, book_.dump());
        unsaved_ = false;
      } catch (const std::exception & e) {
        save_again_ = steady() + 30.0;
        RCLCPP_ERROR(get_logger(), "%s", e.what());
        event("error", "Sifarişlər yaddaşa yazılmır (disk doludur?)");
      }
    }
    for (const Event & e : book_.take_events()) {
      event(e.level, e.text);
    }
    const std::string state = text_of(book_.state(steady()));
    if (state != published_ || steady() - published_at_ > 1.0) {
      published_ = state;
      published_at_ = steady();
      std_msgs::msg::String m;
      m.data = state;
      state_pub_->publish(m);
    }
  }

  void event(const std::string & level, const std::string & text)
  {
    std_msgs::msg::String m;
    m.data = text_of({{"level", level}, {"text", text}});
    event_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s: %s", level.c_str(), text.c_str());
  }

  std::string path_;
  OrderBook book_;
  bool unsaved_ = false;
  double save_again_ = 0.0;
  std::string published_;
  double published_at_ = 0.0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_, event_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_orders

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_orders::OrdersNode>());
  rclcpp::shutdown();
  return 0;
}
