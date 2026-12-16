// Gazebo system: the rover's two wheels are turned by the real firmwares of the hoverboard board
// and the ESP32 (fw_process), one exchange per millisecond of simulated time. Faults are made on
// command: /hover/inject (gz.msgs.StringMsg), for example "uart_cut 1", "hall_left 1", "push 60 1".
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/visual.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/transport/Node.hh>

#include "fw_link.hpp"

namespace hover
{
class HoverDriveSystem
  : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
  ~HoverDriveSystem() override
  {
    if (fd_ >= 0) {close(fd_);}                          // the process sees it and ends
    if (pid_ > 0) {waitpid(pid_, nullptr, 0);}
  }

  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    const gz::sim::Model model(entity);
    body_ = gz::sim::Link(model.LinkByName(ecm, "base_link"));
    wheel_[kLeft] = gz::sim::Joint(model.JointByName(ecm, "left_wheel_joint"));
    wheel_[kRight] = gz::sim::Joint(model.JointByName(ecm, "right_wheel_joint"));
    if (!body_.Valid(ecm) || !wheel_[0].Valid(ecm) || !wheel_[1].Valid(ecm)) {
      gzerr << "HoverDriveSystem: the model needs base_link, left_wheel_joint, right_wheel_joint\n";
      return;
    }
    body_.EnableVelocityChecks(ecm);
    for (auto & w : wheel_) {w.EnablePositionCheck(ecm); w.EnableVelocityCheck(ecm);}
    beacon_ = body_.VisualByName(ecm, "beacon");

    const char * exe = std::getenv("HOVER_FW_PROCESS");
    const std::string pty = sdf->Get<std::string>("pty", "/tmp/hover_esp32").first;
    const char * pty_env = std::getenv("HOVER_PTY");
    if (!exe) {gzerr << "HoverDriveSystem: HOVER_FW_PROCESS is not set\n"; return;}
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, pair) != 0) {gzerr << "socketpair failed\n"; return;}
    const std::string arg_fd = std::to_string(pair[1]), arg_pty = pty_env ? pty_env : pty;
    pid_ = fork();
    if (pid_ == 0) {
      close(pair[0]);
      execl(exe, exe, arg_fd.c_str(), arg_pty.c_str(), static_cast<char *>(nullptr));
      _exit(127);
    }
    close(pair[1]);
    fd_ = pair[0];
    in_ = {};
    in_.battery_v = 24.6;
    in_.temperature_c10 = 300;
    node_.Subscribe("/hover/inject", &HoverDriveSystem::OnInject, this);
    state_pub_ = node_.Advertise<gz::msgs::Float_V>("/hover/state");
    clock_pub_ = node_.Advertise<gz::msgs::Clock>("/hover/clock");
    gzmsg << "HoverDriveSystem: firmwares run in process " << pid_ << ", the ESP32's port is " << arg_pty << "\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused || fd_ < 0) {return;}
    if (info.dt != std::chrono::milliseconds(1)) {
      if (!warned_) {gzerr << "HoverDriveSystem: the physics step must be 1 ms\n"; warned_ = true;}
      return;
    }
    const double t = std::chrono::duration<double>(info.simTime).count();
    bool locked[2];
    double push = 0;
    StepIn in;
    {
      const std::lock_guard<std::mutex> guard(mutex_);
      if (push_s_ > 0 && push_until_ < 0) {push_until_ = t + push_s_;}
      if (push_until_ > 0 && t < push_until_) {push = push_n_;} else if (push_until_ > 0) {push_s_ = 0; push_until_ = -1;}
      if (board_off_s_ > 0 && board_on_at_ < 0) {board_on_at_ = t + board_off_s_; in_.board_off = 1;}
      if (board_on_at_ > 0 && t >= board_on_at_) {board_off_s_ = 0; board_on_at_ = -1; in_.board_off = 0;}
      in = in_;
      in_.esp_restart = 0;
      locked[0] = locked_[0]; locked[1] = locked_[1];
    }
    for (int k = 0; k < 2; k++) {
      const auto p = wheel_[k].Position(ecm), v = wheel_[k].Velocity(ecm);
      in.angle[k] = p && !p->empty() ? (*p)[0] : 0.0;
      in.speed[k] = v && !v->empty() ? (*v)[0] : 0.0;
    }
    const auto turn = body_.WorldAngularVelocity(ecm);
    in.gyro_z = turn ? turn->Z() : 0.0;

    StepOut out;
    if (send(fd_, &in, sizeof(in), MSG_NOSIGNAL) != ssize_t(sizeof(in)) ||
      recv(fd_, &out, sizeof(out), 0) != ssize_t(sizeof(out)))
    {
      gzerr << "HoverDriveSystem: the firmware process is gone\n";
      close(fd_);
      fd_ = -1;
      return;
    }
    for (int k = 0; k < 2; k++) {
      double torque = out.torque[k];
      if (locked[k]) {torque = std::clamp(-5.0 * in.speed[k], -60.0, 60.0);}   // something caught in it
      wheel_[k].SetForce(ecm, {torque});
    }
    if (push != 0) {body_.AddWorldForce(ecm, gz::math::Vector3d(push, 0, 0));}

    if (++count_ % 5 == 0) {                             // ROS's /clock: Gazebo's own comes 1000 times a second
      gz::msgs::Clock c;
      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
      c.mutable_sim()->set_sec(ns / 1000000000);
      c.mutable_sim()->set_nsec(int32_t(ns % 1000000000));
      clock_pub_.Publish(c);
    }
    if (count_ % 20 == 0) {
      gz::msgs::Float_V m;
      for (double x : {t, out.set[0], out.set[1], in.speed[0] * kWheelRadius, in.speed[1] * kWheelRadius,
        out.reported[0], out.reported[1], double(out.fault), double(out.fault_wheel), double(out.ready),
        out.battery_v, out.current[0], out.current[1], double(out.board_flags), double(out.outputs_on),
        double(out.uart_cut || in.board_off), double(out.lost_frames), push, out.torque[0], out.torque[1]})
      {
        m.add_data(float(x));
      }
      state_pub_.Publish(m);
      // the lamp on the robot: green = drives, red = stopped by a fault, yellow = the board is not ready
      Lamp(ecm, out.fault ? 2 : (out.ready ? 1 : 3));
      Dolly(ecm);
    }
  }

private:
  static constexpr double kWheelRadius = 0.0825;

  // Gazebo's camera hangs on it: goes with the rover, half a second behind, never turns
  void Dolly(gz::sim::EntityComponentManager & ecm)
  {
    if (dolly_ == gz::sim::kNullEntity) {
      dolly_ = ecm.EntityByComponents(gz::sim::components::Name("camera_dolly"), gz::sim::components::Model());
      if (dolly_ == gz::sim::kNullEntity) {return;}
    }
    const auto at = body_.WorldPose(ecm);
    if (!at) {return;}
    dolly_x_ += 0.04 * (at->X() - dolly_x_);             // every 20 ms
    dolly_y_ += 0.04 * (at->Y() - dolly_y_);
    ecm.SetComponentData<gz::sim::components::Pose>(dolly_, gz::math::Pose3d(dolly_x_, dolly_y_, 0, 0, 0, 0));
    ecm.SetChanged(dolly_, gz::sim::components::Pose::typeId, gz::sim::ComponentState::PeriodicChange);
  }

  void Lamp(gz::sim::EntityComponentManager & ecm, int state)
  {
    if (state == lamp_ || beacon_ == gz::sim::kNullEntity) {return;}
    lamp_ = state;
    gz::msgs::Visual v;
    v.set_id(beacon_);
    v.set_name("beacon");
    const float r = state == 1 ? 0.04f : 0.95f, g = state == 1 ? 0.8f : (state == 3 ? 0.7f : 0.08f), b = 0.08f;
    for (auto * c : {v.mutable_material()->mutable_ambient(), v.mutable_material()->mutable_diffuse(),
      v.mutable_material()->mutable_emissive()})
    {
      c->set_r(r); c->set_g(g); c->set_b(b); c->set_a(1);
    }
    auto * cmd = ecm.Component<gz::sim::components::VisualCmd>(beacon_);
    if (!cmd) {
      ecm.CreateComponent(beacon_, gz::sim::components::VisualCmd(v));
    } else {
      cmd->Data() = v;
      ecm.SetChanged(beacon_, gz::sim::components::VisualCmd::typeId, gz::sim::ComponentState::OneTimeChange);
    }
  }

  void OnInject(const gz::msgs::StringMsg & msg)
  {
    std::istringstream s(msg.data());
    std::string what;
    double a = 0, b = 0;
    s >> what >> a >> b;
    const std::lock_guard<std::mutex> guard(mutex_);
    if (what == "uart_cut") {in_.cut_to_board = in_.cut_to_esp = a != 0;
    } else if (what == "hall_left") {in_.hall_off[kLeft] = a != 0;
    } else if (what == "hall_right") {in_.hall_off[kRight] = a != 0;
    } else if (what == "lock_left") {locked_[kLeft] = a != 0;
    } else if (what == "lock_right") {locked_[kRight] = a != 0;
    } else if (what == "board_off") {board_off_s_ = a;          // seconds
    } else if (what == "esp_restart") {in_.esp_restart = 1;
    } else if (what == "battery") {in_.battery_v = a;
    } else if (what == "noise") {in_.noise = a;
    } else if (what == "temperature") {in_.temperature_c10 = int32_t(a * 10);
    } else if (what == "push") {push_n_ = a; push_s_ = b;       // N along x, seconds
    } else if (what == "normal") {
      in_ = {};
      in_.battery_v = 24.6;
      in_.temperature_c10 = 300;
      locked_[0] = locked_[1] = false;
    } else {gzwarn << "HoverDriveSystem: unknown command '" << msg.data() << "'\n";}
  }

  gz::sim::Link body_;
  gz::sim::Joint wheel_[2];
  gz::sim::Entity beacon_{gz::sim::kNullEntity}, dolly_{gz::sim::kNullEntity};
  double dolly_x_ = 0, dolly_y_ = 0;
  gz::transport::Node node_;
  gz::transport::Node::Publisher state_pub_, clock_pub_;
  std::mutex mutex_;
  StepIn in_{};
  bool locked_[2] = {false, false};
  double push_n_ = 0, push_s_ = 0, push_until_ = -1, board_off_s_ = 0, board_on_at_ = -1;
  int fd_ = -1, lamp_ = 0;
  pid_t pid_ = -1;
  uint64_t count_ = 0;
  bool warned_ = false;
};
}  // namespace hover

GZ_ADD_PLUGIN(
  hover::HoverDriveSystem, gz::sim::System, hover::HoverDriveSystem::ISystemConfigure,
  hover::HoverDriveSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(hover::HoverDriveSystem, "hover::HoverDriveSystem")
