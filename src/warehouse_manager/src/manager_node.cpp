// The warehouse manager: orders, inventory, the floor robot and the stacker
// working together, and the web panel.
//
//   service  /warehouse/order          SubmitOrder: a box in or out
//   topic    /warehouse/orders         OrderList, 1 Hz
//   web      http://<host>:8100        the panel (rack, floor, orders, figures)
//
// Talks to the machines only through their actions and services
// (warehouse_sim now; the real stacker's driver and the rover later).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "warehouse_interfaces/action/amr_go.hpp"
#include "warehouse_interfaces/action/transfer_box.hpp"
#include "warehouse_interfaces/msg/amr_state.hpp"
#include "warehouse_interfaces/msg/io_state.hpp"
#include "warehouse_interfaces/msg/order_list.hpp"
#include "warehouse_interfaces/msg/rack_state.hpp"
#include "warehouse_interfaces/msg/stacker_state.hpp"
#include "warehouse_interfaces/srv/set_deck.hpp"
#include "warehouse_interfaces/srv/submit_order.hpp"
#include "warehouse_manager/inventory.hpp"
#include "warehouse_manager/order_engine.hpp"
#include "warehouse_manager/web_server.hpp"
#include "warehouse_sim/route_graph.hpp"

namespace warehouse_manager
{

using json = nlohmann::json;
using AmrGo = warehouse_interfaces::action::AmrGo;
using TransferBox = warehouse_interfaces::action::TransferBox;
namespace msg = warehouse_interfaces::msg;
namespace srv = warehouse_interfaces::srv;

namespace
{
double wall_now()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch())
         .count();
}

json order_json(const Order & o)
{
  return json{{"id", o.id}, {"type", type_name(o.type)}, {"item", o.item},
    {"state", state_name(o.state)}, {"step", o.step}, {"column", o.column}, {"level", o.level},
    {"message", o.message}, {"created", o.created}, {"started", o.started},
    {"finished", o.finished}};
}

std::string expand_home(const std::string & path)
{
  if (path.rfind("~/", 0) == 0) {
    const char * home = std::getenv("HOME");
    return std::string(home ? home : ".") + path.substr(1);
  }
  return path;
}
}  // namespace

class ManagerNode : public rclcpp::Node
{
public:
  ManagerNode()
  : Node("warehouse_manager")
  {
    warehouse_sim::RackGeometry g;
    g.columns = static_cast<int>(declare_parameter("rack.columns", 10));
    g.levels = static_cast<int>(declare_parameter("rack.levels", 10));
    g.cell_width = declare_parameter("rack.cell_width", g.cell_width);
    g.cell_height = declare_parameter("rack.cell_height", g.cell_height);
    g.depth = declare_parameter("rack.depth", g.depth);
    g.x0 = declare_parameter("rack.x0", g.x0);
    g.y0 = declare_parameter("rack.y0", g.y0);
    g.level0_z = declare_parameter("rack.level0_z", g.level0_z);
    warehouse_sim::TravelModel model;
    model.x_speed = declare_parameter("stacker.x_speed", model.x_speed);
    model.x_accel = declare_parameter("stacker.x_accel", model.x_accel);
    model.z_speed = declare_parameter("stacker.z_speed", model.z_speed);
    model.z_accel = declare_parameter("stacker.z_accel", model.z_accel);
    const double io_x = declare_parameter("stacker.io_x", -0.60);
    const double io_z = declare_parameter("stacker.io_z", 0.40);
    rail_y_ = declare_parameter("stacker.rail_y", -0.45);
    warehouse_sim::FloorLayout f;
    f.io_x = declare_parameter("floor.io_x", f.io_x);
    f.dock_y = declare_parameter("floor.dock_y", f.dock_y);
    f.predock_y = declare_parameter("floor.predock_y", f.predock_y);
    f.lane_y = declare_parameter("floor.lane_y", f.lane_y);
    f.receiving_x = declare_parameter("floor.receiving_x", f.receiving_x);
    f.dispatch_x = declare_parameter("floor.dispatch_x", f.dispatch_x);
    f.park_x = declare_parameter("floor.park_x", f.park_x);
    f.park_y = declare_parameter("floor.park_y", f.park_y);
    const std::string db = expand_home(
      declare_parameter("database", std::string("~/.warehouse/warehouse.db")));
    const std::string address = declare_parameter("web_address", std::string("0.0.0.0"));
    const int port = static_cast<int>(declare_parameter("web_port", 8100));
    auto_ = declare_parameter("auto", false);
    // A person puts the box on the rover at receiving and takes it off at
    // dispatch, and confirms it on the panel (false: the simulation does it).
    const bool operator_confirm = declare_parameter("operator_confirm", false);
    geometry_ = g;

    std::filesystem::create_directories(std::filesystem::path(db).parent_path());
    inv_ = std::make_unique<Inventory>(db);
    const int interrupted = inv_->close_interrupted(wall_now());
    engine_ = std::make_unique<Engine>(g, model, io_x, io_z, *inv_, ports());
    engine_->set_operator_confirm(operator_confirm);
    floor_ = floor_json(warehouse_sim::make_floor(f), g, io_x);

    amr_go_ = rclcpp_action::create_client<AmrGo>(this, "/warehouse/amr/go");
    transfer_ = rclcpp_action::create_client<TransferBox>(this, "/warehouse/stacker/transfer");
    deck_ = create_client<srv::SetDeck>("/warehouse/amr/deck");
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    rack_sub_ = create_subscription<msg::RackState>("/warehouse/rack/state", latched,
        [this](msg::RackState::SharedPtr m) {on_rack(m);});
    io_sub_ = create_subscription<msg::IoState>("/warehouse/io/state", latched,
        [this](msg::IoState::SharedPtr m) {io_ = m;});
    stacker_sub_ = create_subscription<msg::StackerState>("/warehouse/stacker/state", 10,
        [this](msg::StackerState::SharedPtr m) {stacker_ = m;});
    amr_sub_ = create_subscription<msg::AmrState>("/warehouse/amr/state", 10,
        [this](msg::AmrState::SharedPtr m) {amr_ = m;});
    orders_pub_ = create_publisher<msg::OrderList>("/warehouse/orders", 10);
    order_srv_ = create_service<srv::SubmitOrder>("/warehouse/order",
        [this](const std::shared_ptr<srv::SubmitOrder::Request> req,
        std::shared_ptr<srv::SubmitOrder::Response> res) {
          uint32_t id = 0;
          std::string why;
          res->accepted = engine_->submit(
            req->type == srv::SubmitOrder::Request::OUTBOUND ? OrderType::Outbound :
            OrderType::Inbound, req->item_id, id, why);
          res->order_id = id;
          res->message = res->accepted ? "ok" : why;
        });

    const std::string root =
      ament_index_cpp::get_package_share_directory("warehouse_manager") + "/web";
    web_ = std::make_unique<WebServer>(address, static_cast<unsigned short>(port), root);
    web_->start();

    using namespace std::chrono_literals;
    tick_timer_ = create_wall_timer(100ms, [this] {tick();});
    state_timer_ = create_wall_timer(200ms, [this] {publish_state();});
    orders_timer_ = create_wall_timer(1s, [this] {publish_orders();});
    const std::string closed = interrupted ?
      ", " + std::to_string(interrupted) + " interrupted orders closed" : std::string();
    RCLCPP_INFO(get_logger(), "warehouse manager: panel on http://%s:%d, records in %s%s",
      address.c_str(), web_->port(), db.c_str(), closed.c_str());
  }

  ~ManagerNode() override
  {
    if (web_) {
      web_->stop();
    }
  }

private:
  // ---------------- the machines ----------------

  Ports ports()
  {
    Ports p;
    p.now = wall_now;
    p.amr_go = [this](const std::string & station) {
        if (!amr_go_->action_server_is_ready()) {
          later([this] {engine_->on_amr(false, "rover cavab vermir");});
          return;
        }
        AmrGo::Goal goal;
        goal.station = station;
        rclcpp_action::Client<AmrGo>::SendGoalOptions o;
        o.goal_response_callback = [this](auto handle) {
            if (!handle) {
              engine_->on_amr(false, "rover tapşırığı qəbul etmədi");
            }
          };
        o.result_callback = [this](const rclcpp_action::ClientGoalHandle<AmrGo>::WrappedResult & r) {
            const bool ok = r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result->success;
            engine_->on_amr(ok, r.result ? r.result->message : "");
          };
        amr_go_->async_send_goal(goal, o);
      };
    p.set_deck = [this](bool box, const std::string & item) {
        if (!deck_->service_is_ready()) {
          later([this] {engine_->on_deck(false, "rover cavab vermir");});
          return;
        }
        auto req = std::make_shared<srv::SetDeck::Request>();
        req->box_present = box;
        req->item_id = item;
        deck_->async_send_request(req, [this](rclcpp::Client<srv::SetDeck>::SharedFuture f) {
            const auto res = f.get();
            engine_->on_deck(res->ok, res->message);
          });
      };
    p.transfer = [this](const Loc & from, const Loc & to, const std::string & item) {
        if (!transfer_->action_server_is_ready()) {
          later([this] {engine_->on_transfer(false, "rəf robotu cavab vermir");});
          return;
        }
        TransferBox::Goal goal;
        goal.source = location(from);
        goal.target = location(to);
        goal.item_id = item;
        rclcpp_action::Client<TransferBox>::SendGoalOptions o;
        o.goal_response_callback = [this](auto handle) {
            if (!handle) {
              engine_->on_transfer(false, "rəf robotu məşğuldur");
            }
          };
        o.result_callback =
          [this](const rclcpp_action::ClientGoalHandle<TransferBox>::WrappedResult & r) {
            const bool ok = r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result->success;
            engine_->on_transfer(ok, r.result ? r.result->message : "");
          };
        transfer_->async_send_goal(goal, o);
      };
    return p;
  }

  static msg::Location location(const Loc & l)
  {
    msg::Location m;
    m.kind = l.io ? msg::Location::IO : msg::Location::CELL;
    m.column = static_cast<uint8_t>(l.column);
    m.level = static_cast<uint8_t>(l.level);
    return m;
  }

  // Answer the engine on the next tick, not from inside its own call.
  void later(std::function<void()> f) {deferred_.push_back(std::move(f));}

  void on_rack(msg::RackState::SharedPtr m)
  {
    rack_ = m;
    std::vector<CellRecord> cells;
    cells.reserve(m->cells.size());
    for (const auto & c : m->cells) {
      cells.push_back(CellRecord{c.column, c.level, c.occupied, c.item_id});
    }
    engine_->on_rack(cells);
  }

  // ---------------- orders from the panel ----------------

  void notice(bool ok, const std::string & text)
  {
    notice_ = json{{"t", wall_now()}, {"ok", ok}, {"text", text}};
  }

  void submit(OrderType type, const std::string & item)
  {
    uint32_t id = 0;
    std::string why;
    if (engine_->submit(type, item, id, why)) {
      notice(true, "Sifariş #" + std::to_string(id) + " qəbul edildi");
    } else {
      notice(false, why);
    }
  }

  void command(const std::string & text)
  {
    json c;
    try {
      c = json::parse(text);
    } catch (const json::exception &) {
      return;
    }
    const std::string cmd = c.value("cmd", "");
    if (cmd == "inbound") {
      submit(OrderType::Inbound, c.value("item", ""));
    } else if (cmd == "outbound") {
      submit(OrderType::Outbound, c.value("item", ""));
    } else if (cmd == "cancel") {
      std::string why;
      const uint32_t id = c.value("id", 0u);
      if (engine_->cancel(id, why)) {
        notice(true, "Sifariş #" + std::to_string(id) + " ləğv edildi");
      } else {
        notice(false, why);
      }
    } else if (cmd == "confirm") {
      std::string why;
      const bool loading = engine_->step() == Engine::Step::Loading;
      if (engine_->confirm(why)) {
        notice(true, loading ? "Təsdiqləndi: qutu rover-ə qoyuldu" :
          "Təsdiqləndi: qutu rover-dən götürüldü");
      } else {
        notice(false, why);
      }
    } else if (cmd == "auto") {
      auto_ = c.value("on", false);
      notice(true, auto_ ? "Avtomatik rejim açıldı" : "Avtomatik rejim bağlandı");
    }
  }

  // Keep the rack between half and 85 % full with a steady stream of orders.
  void auto_orders()
  {
    if (!auto_ || !rack_ || engine_->queue().size() >= 2) {
      return;
    }
    std::vector<std::string> stored;
    for (const auto & c : rack_->cells) {
      if (c.occupied) {
        stored.push_back(c.item_id);
      }
    }
    const double fill = static_cast<double>(stored.size()) / static_cast<double>(
      std::max<size_t>(1, rack_->cells.size()));
    bool in = auto_in_next_;
    if (fill > 0.85) {
      in = false;
    } else if (fill < 0.5) {
      in = true;
    }
    auto_in_next_ = !in;
    if (in) {
      submit(OrderType::Inbound, "");
      return;
    }
    std::shuffle(stored.begin(), stored.end(), rng_);
    for (const auto & item : stored) {
      uint32_t id = 0;
      std::string why;
      if (engine_->submit(OrderType::Outbound, item, id, why)) {
        notice(true, "Sifariş #" + std::to_string(id) + " qəbul edildi");
        return;
      }
    }
  }

  void tick()
  {
    auto pending = std::move(deferred_);
    deferred_.clear();
    for (auto & f : pending) {
      f();
    }
    for (const auto & c : web_->take_commands()) {
      command(c);
    }
    auto_orders();
    engine_->tick();
  }

  // ---------------- the panel ----------------

  static json floor_json(
    const warehouse_sim::RouteGraph & g, const warehouse_sim::RackGeometry & rack, double io_x)
  {
    json nodes = json::array();
    for (const auto & n : g.nodes()) {
      if (n.name.rfind("j_", 0) != 0) {
        nodes.push_back(json{{"name", n.name}, {"x", n.x}, {"y", n.y}});
      }
    }
    json edges = json::array();
    for (const auto & e : g.edges()) {
      edges.push_back(json::array({g.node(e.from).x, g.node(e.from).y, g.node(e.to).x,
        g.node(e.to).y}));
    }
    return json{{"nodes", nodes}, {"edges", edges},
      {"rack", {{"x0", rack.x0}, {"y0", rack.y0}, {"width", rack.columns * rack.cell_width},
        {"depth", rack.depth}}}, {"io_x", io_x}};
  }

  json kpis() const
  {
    const double now = wall_now();
    int done_hour = 0;
    double first = now;
    double cycle_sum = 0.0;
    int cycles = 0;
    for (const Order & o : engine_->history()) {
      if (o.state != OrderState::Done) {
        continue;
      }
      if (now - o.finished <= 3600.0) {
        ++done_hour;
        first = std::min(first, o.started);
      }
      if (cycles < 20) {
        cycle_sum += o.finished - o.started;
        ++cycles;
      }
    }
    const double window = std::max(60.0, now - first);
    int stored = 0;
    if (rack_) {
      for (const auto & c : rack_->cells) {
        stored += c.occupied ? 1 : 0;
      }
    }
    const int cells = geometry_.columns * geometry_.levels;
    return json{{"stored", stored}, {"free", cells - stored}, {"cells", cells},
      {"done_hour", done_hour},
      {"per_hour", done_hour > 0 ? std::round(done_hour * 3600.0 / window) : 0.0},
      {"cycle_s", cycles > 0 ? std::round(cycle_sum / cycles * 10.0) / 10.0 : 0.0}};
  }

  void publish_state()
  {
    json s;
    s["t"] = wall_now();
    s["auto"] = auto_;
    s["step"] = engine_->step_text();
    // What the operator is asked to confirm: "load" at receiving, "unload" at dispatch.
    s["confirm"] = !engine_->awaiting_operator() ? "" :
      engine_->step() == Engine::Step::Loading ? "load" : "unload";
    s["floor"] = floor_;
    s["rail_y"] = rail_y_;
    if (rack_) {
      json cells = json::array();
      for (const auto & c : rack_->cells) {
        cells.push_back(json::array({c.occupied ? 1 : 0, c.item_id,
          engine_->reserved(c.column, c.level) ? 1 : 0}));
      }
      json xs = json::array(), zs = json::array();
      for (int col = 0; col < rack_->columns; ++col) {
        xs.push_back(rack_->cells[static_cast<size_t>(col)].x);
      }
      for (int l = 0; l < rack_->levels; ++l) {
        zs.push_back(rack_->cells[static_cast<size_t>(l * rack_->columns)].z);
      }
      s["rack"] = {{"columns", rack_->columns}, {"levels", rack_->levels}, {"cells", cells},
        {"x", xs}, {"z", zs}};
    }
    if (stacker_) {
      s["stacker"] = {{"x", stacker_->x}, {"z", stacker_->z}, {"fork", stacker_->fork},
        {"mode", stacker_->mode}, {"carrying", stacker_->carrying}, {"item", stacker_->item_id},
        {"fault", stacker_->fault}};
    }
    if (amr_) {
      s["amr"] = {{"x", amr_->x}, {"y", amr_->y}, {"yaw", amr_->yaw}, {"mode", amr_->mode},
        {"station", amr_->station}, {"box", amr_->box_present}, {"item", amr_->item_id},
        {"message", amr_->message}};
    }
    if (io_) {
      s["io"] = {{"docked", io_->rover_docked}, {"box", io_->box_present},
        {"item", io_->item_id}, {"fork_in_bay", io_->fork_in_bay}};
    }
    s["running"] = engine_->running() ? order_json(*engine_->running()) : json(nullptr);
    json queue = json::array();
    for (const Order & o : engine_->queue()) {
      queue.push_back(order_json(o));
    }
    s["queue"] = queue;
    json history = json::array();
    int n = 0;
    for (const Order & o : engine_->history()) {
      if (n++ >= 20) {
        break;
      }
      history.push_back(order_json(o));
    }
    s["history"] = history;
    json events = json::array();
    for (const auto & e : inv_->events(12)) {
      events.push_back(json::array({e.first, e.second}));
    }
    s["events"] = events;
    s["kpi"] = kpis();
    s["notice"] = notice_;
    web_->set_state(s.dump());
  }

  void publish_orders()
  {
    msg::OrderList list;
    list.header.stamp = now();
    auto add = [&list](const Order & o) {
        msg::Order m;
        m.id = o.id;
        m.type = static_cast<uint8_t>(o.type);
        m.item_id = o.item;
        m.state = state_name(o.state);
        m.step = o.step;
        m.column = static_cast<int16_t>(o.column);
        m.level = static_cast<int16_t>(o.level);
        m.message = o.message;
        m.created = o.created;
        m.finished = o.finished;
        list.orders.push_back(m);
      };
    if (engine_->running()) {
      add(*engine_->running());
    }
    for (const Order & o : engine_->queue()) {
      add(o);
    }
    orders_pub_->publish(list);
  }

  warehouse_sim::RackGeometry geometry_;
  double rail_y_ = -0.45;
  bool auto_ = false;
  bool auto_in_next_ = true;
  std::mt19937 rng_{12345};
  json floor_;
  json notice_;
  std::unique_ptr<Inventory> inv_;
  std::unique_ptr<Engine> engine_;
  std::unique_ptr<WebServer> web_;
  std::vector<std::function<void()>> deferred_;
  msg::RackState::SharedPtr rack_;
  msg::IoState::SharedPtr io_;
  msg::StackerState::SharedPtr stacker_;
  msg::AmrState::SharedPtr amr_;
  rclcpp_action::Client<AmrGo>::SharedPtr amr_go_;
  rclcpp_action::Client<TransferBox>::SharedPtr transfer_;
  rclcpp::Client<srv::SetDeck>::SharedPtr deck_;
  rclcpp::Subscription<msg::RackState>::SharedPtr rack_sub_;
  rclcpp::Subscription<msg::IoState>::SharedPtr io_sub_;
  rclcpp::Subscription<msg::StackerState>::SharedPtr stacker_sub_;
  rclcpp::Subscription<msg::AmrState>::SharedPtr amr_sub_;
  rclcpp::Publisher<msg::OrderList>::SharedPtr orders_pub_;
  rclcpp::Service<srv::SubmitOrder>::SharedPtr order_srv_;
  rclcpp::TimerBase::SharedPtr tick_timer_, state_timer_, orders_timer_;
};

}  // namespace warehouse_manager

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<warehouse_manager::ManagerNode>());
  rclcpp::shutdown();
  return 0;
}
