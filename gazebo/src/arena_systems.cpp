// Gazebo systems of the arena (worlds/arena.sdf):
//   hover::TrolleySystem  drives a trolley to and fro along y
//   hover::TouchSystem    what really happens to the rover, for the test's verdict: what it touches and how
//                         near it passes everything. The rover's own software does not see any of this.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>

namespace hover
{
using gz::sim::Entity;
using gz::sim::EntityComponentManager;
namespace components = gz::sim::components;

std::string name_of(const EntityComponentManager & ecm, Entity e)
{
  const auto * n = ecm.Component<components::Name>(e);
  return n ? n->Data() : std::string();
}

class TrolleySystem : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    link_ = gz::sim::Link(gz::sim::Model(entity).LinkByName(ecm, "link"));
    from_ = sdf->Get<double>("from", 0.0).first;
    to_ = sdf->Get<double>("to", 1.0).first;
    speed_ = sdf->Get<double>("speed", 0.3).first;
    rover_name_ = sdf->Get<std::string>("rover", "rover").first;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, EntityComponentManager & ecm) override
  {
    if (info.paused || !link_.Valid(ecm)) {return;}
    const auto at = gz::sim::worldPose(link_.Entity(), ecm);
    if (!started_) {home_ = at; started_ = true;}
    if (at.Y() > to_) {dir_ = -1;} else if (at.Y() < from_) {dir_ = 1;}
    if (rover_ == gz::sim::kNullEntity) {
      rover_ = ecm.EntityByComponents(components::Name(rover_name_), components::Model());
    }
    double v = dir_ * speed_;
    if (rover_ != gz::sim::kNullEntity) {                // whoever pushes it does not run into the rover
      const auto r = gz::sim::worldPose(rover_, ecm);
      const double ahead = dir_ * (r.Y() - at.Y());
      if (std::fabs(r.X() - at.X()) < 0.75 && ahead > 0 && ahead < 1.2) {v = 0;}
    }
    v_ += std::clamp(v - v_, -0.0008, 0.0008);           // 0.8 m/s2
    link_.SetLinearVelocity(ecm, {2 * (home_.X() - at.X()), v_, 2 * (home_.Z() - at.Z())});
    link_.SetAngularVelocity(ecm, {-2 * at.Roll(), -2 * at.Pitch(), -2 * at.Yaw()});
  }

private:
  gz::sim::Link link_;
  Entity rover_{gz::sim::kNullEntity};
  std::string rover_name_;
  gz::math::Pose3d home_;
  double from_ = 0, to_ = 1, speed_ = 0.3, dir_ = 1, v_ = 0;
  bool started_ = false;
};

class TouchSystem
  : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  void Configure(
    const Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    EntityComponentManager &, gz::sim::EventManager &) override
  {
    rover_ = entity;
    floor_ = sdf->Get<std::string>("floor", "floor").first;
    near_pub_ = node_.Advertise<gz::msgs::Float_V>("/hover/near");
    touch_pub_ = node_.Advertise<gz::msgs::StringMsg>("/hover/touch");
  }

  // the whole world is loaded only now
  void PreUpdate(const gz::sim::UpdateInfo &, EntityComponentManager & ecm) override
  {
    if (ready_) {return;}
    ready_ = true;
    ecm.Each<components::Collision, components::Geometry>(
      [&](const Entity & e, const components::Collision *, const components::Geometry * g) {
        const Entity model = gz::sim::topLevelModel(e, ecm);
        const std::string name = name_of(ecm, model);
        if (model == rover_) {own_.push_back(e); return true;}
        if (name.rfind(floor_, 0) == 0) {return true;}
        Thing t;
        t.entity = e;
        t.name = name;
        if (const auto * b = g->Data().BoxShape()) {
          t.hx = b->Size().X() / 2; t.hy = b->Size().Y() / 2; t.hz = b->Size().Z() / 2;
        } else if (const auto * c = g->Data().CylinderShape()) {
          t.r = c->Radius(); t.hz = c->Length() / 2;
        } else {
          return true;
        }
        things_.push_back(t);
        return true;
      });
    for (const Entity e : own_) {ecm.CreateComponent(e, components::ContactSensorData());}
    gzmsg << "TouchSystem: watching " << things_.size() << " shapes round the rover\n";
  }

  void PostUpdate(const gz::sim::UpdateInfo & info, const EntityComponentManager & ecm) override
  {
    if (info.paused || !ready_) {return;}
    const double t = std::chrono::duration<double>(info.simTime).count();
    for (const Entity e : own_) {
      const auto * data = ecm.Component<components::ContactSensorData>(e);
      if (!data) {continue;}
      for (const auto & c : data->Data().contact()) {
        const Entity other = c.collision1().id() == e ? c.collision2().id() : c.collision1().id();
        const std::string name = name_of(ecm, gz::sim::topLevelModel(other, ecm));
        if (name.empty() || name.rfind(floor_, 0) == 0) {continue;}
        const auto last = touched_.find(name);
        const bool fresh = last == touched_.end() || t - last->second > 1.0;
        touched_[name] = t;
        if (fresh) {
          gz::msgs::StringMsg m;
          m.set_data(name);
          touch_pub_.Publish(m);
          gzmsg << "TouchSystem: the rover touches " << name << " at " << t << " s\n";
        }
      }
    }
    if (++count_ % 50) {return;}
    const auto rover = gz::sim::worldPose(rover_, ecm);
    double best = 9;
    for (const Thing & o : things_) {
      const auto p = gz::sim::worldPose(o.entity, ecm);
      if (p.Z() - o.hz > kTop || p.Z() + o.hz < 0.02) {continue;}      // it passes under, or over
      if (std::hypot(p.X() - rover.X(), p.Y() - rover.Y()) > best + 8) {continue;}
      const double c = std::cos(p.Yaw()), s = std::sin(p.Yaw()), cr = std::cos(rover.Yaw()), sr = std::sin(rover.Yaw());
      for (int i = 0; i < 56; i++) {                     // points round the rover's outline
        const double u = (i % 14) / 14.0 * 2 - 1;
        const double bx = i < 28 ? (i < 14 ? kFront : -kFront) : u * kFront, by = i < 28 ? u * kSide : (i < 42 ? kSide : -kSide);
        const double dx = rover.X() + cr * bx - sr * by - p.X(), dy = rover.Y() + sr * bx + cr * by - p.Y();
        const double x = c * dx + s * dy, y = -s * dx + c * dy;
        best = std::min(best, o.r > 0 ? std::max(0.0, std::hypot(x, y) - o.r) :
          std::hypot(std::max(std::fabs(x) - o.hx, 0.0), std::max(std::fabs(y) - o.hy, 0.0)));
      }
    }
    gz::msgs::Float_V m;
    m.add_data(float(t));
    m.add_data(float(best));
    near_pub_.Publish(m);
  }

private:
  static constexpr double kFront = 0.25, kSide = 0.297, kTop = 0.335;  // half length, half width with wheels, height
  struct Thing {Entity entity; std::string name; double hx = 0, hy = 0, hz = 0, r = 0;};
  Entity rover_{gz::sim::kNullEntity};
  std::string floor_;
  std::vector<Entity> own_;
  std::vector<Thing> things_;
  std::map<std::string, double> touched_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher near_pub_, touch_pub_;
  uint64_t count_ = 0;
  bool ready_ = false;
};
}  // namespace hover

GZ_ADD_PLUGIN(
  hover::TrolleySystem, gz::sim::System, hover::TrolleySystem::ISystemConfigure,
  hover::TrolleySystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(hover::TrolleySystem, "hover::TrolleySystem")
GZ_ADD_PLUGIN(
  hover::TouchSystem, gz::sim::System, hover::TouchSystem::ISystemConfigure,
  hover::TouchSystem::ISystemPreUpdate, hover::TouchSystem::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(hover::TouchSystem, "hover::TouchSystem")
