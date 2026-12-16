// The robot's own Wi-Fi: what NetworkManager reports, and when to open or
// close the robot's access point. No I/O here (unit tested); keeper_main.cpp
// runs nmcli and iw.
//
// The laptop has one Wi-Fi card. It can be a client of a site's Wi-Fi or the
// robot's access point, not both on different channels (AX201: one channel for
// client + AP, and 5 GHz AP is refused outright), so the keeper switches:
//   auto  - a known Wi-Fi when one connects; if none has for `grace` seconds,
//           the robot's own Wi-Fi (and it stays until asked to look again)
//   robot - always the robot's own Wi-Fi (NetworkManager autoconnects it, so it
//           also comes back after a drop or at boot); a network picked by hand
//           on the laptop is left alone until the mode is set again
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace rover_wifi
{

// ---------------- nmcli / iw output ----------------

// One line of `nmcli -t` output: fields split on ':' ('\:' and '\\' are
// escaped characters inside a field).
std::vector<std::string> split_terse(const std::string & line);

struct Device
{
  std::string name, type, state, connection;
};

// `nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device`
std::vector<Device> parse_devices(const std::string & text);
// The first Wi-Fi card (not the wifi-p2p pseudo device).
std::optional<Device> wifi_device(const std::vector<Device> & devices);

struct Seen
{
  std::string ssid;
  int channel = 0;
  int signal = 0;   // 0..100
};

// `nmcli -t -f SSID,CHAN,SIGNAL device wifi list`
std::vector<Seen> parse_scan(const std::string & text);
// The least crowded of the 2.4 GHz channels that don't overlap (1, 6, 11):
// every network seen within 4 channels counts with its signal strength.
int choose_channel(const std::vector<Seen> & seen);
// `iw dev X station dump`: the phones on the robot's access point.
int count_stations(const std::string & dump);

// "Rover-" and the last two bytes of the card's MAC address: tells robots
// apart without broadcasting anything about their owner.
std::string ssid_for(const std::string & mac);
// 12 characters, no look-alikes (0/O, 1/l/I); 59 bits from the random bytes.
std::string password_from(const std::vector<unsigned char> & random_bytes);

// ---------------- the switching ----------------

enum class Mode { Auto, Robot };
std::optional<Mode> parse_mode(const std::string & text);
const char * mode_name(Mode mode);

enum class Link
{
  Off,    // no Wi-Fi card, radio switched off, or card unavailable: hands off
  Idle,   // disconnected
  Busy,   // connecting / disconnecting / waiting for a password
  Site,   // a client of some other network (or someone else's hotspot)
  Ours,   // the robot's own access point is up
};
Link classify(const std::optional<Device> & device, bool radio_on, const std::string & ours);
const char * link_name(Link link);

enum class Action { None, StartAp, StopAp };

struct Timing
{
  double grace = 45.0;       // auto: seconds with no network before the robot's Wi-Fi
  double robot_idle = 20.0;  // robot: seconds down before it is started again
  double retry = 30.0;       // between two attempts to start the access point
};

class Keeper
{
public:
  Keeper(Mode mode, double now, Timing timing = {});

  // A mode chosen on the panel: robot starts the access point right away;
  // auto closes it so that a known network can connect.
  void set_mode(Mode mode);
  // "Look for a known Wi-Fi again" (auto): close the access point once.
  void probe();
  Action step(Link link, double now);
  // How the StartAp just asked for went.
  void started(bool ok);

  Mode mode() const {return mode_;}
  // Auto, no network: seconds until the robot's Wi-Fi is opened.
  std::optional<double> starts_in(double now) const;
  // Robot mode, but the laptop was put on another network by hand.
  bool kept_off_by_hand() const {return by_hand_;}

private:
  Mode mode_;
  Timing timing_;
  bool enforce_ = false;     // robot: start the access point regardless
  bool stop_ = false;        // auto: close the access point once
  bool by_hand_ = false;
  std::optional<double> quiet_since_;   // since when no network at all
  double last_try_ = -1e9;
  Link last_link_ = Link::Off;
};

}  // namespace rover_wifi
