#include "rover_wifi/wifi.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

namespace rover_wifi
{

namespace
{

bool starts_with(const std::string & s, const std::string & prefix)
{
  return s.compare(0, prefix.size(), prefix) == 0;
}

std::vector<std::string> lines_of(const std::string & text)
{
  std::vector<std::string> out;
  std::istringstream in(text);
  for (std::string line; std::getline(in, line); ) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (!line.empty()) {
      out.push_back(line);
    }
  }
  return out;
}

std::optional<int> to_int(const std::string & s)
{
  if (s.empty()) {
    return std::nullopt;
  }
  char * end = nullptr;
  const long v = std::strtol(s.c_str(), &end, 10);
  if (*end != '\0') {
    return std::nullopt;
  }
  return static_cast<int>(v);
}

}  // namespace

std::vector<std::string> split_terse(const std::string & line)
{
  std::vector<std::string> fields(1);
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '\\' && i + 1 < line.size()) {
      fields.back() += line[++i];
    } else if (c == ':') {
      fields.emplace_back();
    } else {
      fields.back() += c;
    }
  }
  return fields;
}

std::vector<Device> parse_devices(const std::string & text)
{
  std::vector<Device> out;
  for (const auto & line : lines_of(text)) {
    const auto f = split_terse(line);
    if (f.size() >= 4) {
      out.push_back({f[0], f[1], f[2], f[3]});
    }
  }
  return out;
}

std::optional<Device> wifi_device(const std::vector<Device> & devices)
{
  for (const auto & d : devices) {
    if (d.type == "wifi") {
      return d;
    }
  }
  return std::nullopt;
}

std::vector<Seen> parse_scan(const std::string & text)
{
  std::vector<Seen> out;
  for (const auto & line : lines_of(text)) {
    const auto f = split_terse(line);
    if (f.size() < 3) {
      continue;
    }
    const auto channel = to_int(f[1]);
    const auto signal = to_int(f[2]);
    if (channel && signal) {
      out.push_back({f[0], *channel, *signal});
    }
  }
  return out;
}

int choose_channel(const std::vector<Seen> & seen)
{
  int best = 6, best_load = -1;
  for (const int c : {6, 1, 11}) {   // ties go to the first
    int load = 0;
    for (const auto & s : seen) {
      if (s.channel >= 1 && s.channel <= 14 && std::abs(s.channel - c) <= 4) {
        load += std::max(s.signal, 0);
      }
    }
    if (best_load < 0 || load < best_load) {
      best = c;
      best_load = load;
    }
  }
  return best;
}

int count_stations(const std::string & dump)
{
  int n = 0;
  for (const auto & line : lines_of(dump)) {
    n += starts_with(line, "Station ") ? 1 : 0;
  }
  return n;
}

std::string ssid_for(const std::string & mac)
{
  std::string hex;
  for (const char c : mac) {
    if (std::isxdigit(static_cast<unsigned char>(c))) {
      hex += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
  }
  return hex.size() < 4 ? "Rover" : "Rover-" + hex.substr(hex.size() - 4);
}

std::string password_from(const std::vector<unsigned char> & random_bytes)
{
  static const std::string alphabet = "abcdefghjkmnpqrstuvwxyz23456789";   // 31
  const int n = static_cast<int>(alphabet.size());
  const int limit = 256 - 256 % n;   // no modulo bias
  std::string out;
  for (const unsigned char b : random_bytes) {
    if (b < limit) {
      out += alphabet[static_cast<std::size_t>(b % n)];
      if (out.size() == 12) {
        return out;
      }
    }
  }
  throw std::runtime_error("not enough random bytes for a Wi-Fi password");
}

std::optional<Mode> parse_mode(const std::string & text)
{
  if (text == "auto") {
    return Mode::Auto;
  }
  if (text == "robot") {
    return Mode::Robot;
  }
  return std::nullopt;
}

const char * mode_name(Mode mode)
{
  return mode == Mode::Robot ? "robot" : "auto";
}

Link classify(const std::optional<Device> & device, bool radio_on, const std::string & ours)
{
  if (!device || !radio_on) {
    return Link::Off;
  }
  const std::string & s = device->state;
  if (starts_with(s, "unavailable") || starts_with(s, "unmanaged")) {
    return Link::Off;
  }
  if (s == "disconnected") {
    return Link::Idle;
  }
  if (starts_with(s, "connected")) {   // also "connected (externally)"
    return device->connection == ours ? Link::Ours : Link::Site;
  }
  return Link::Busy;
}

const char * link_name(Link link)
{
  switch (link) {
    case Link::Off: return "off";
    case Link::Idle: return "none";
    case Link::Busy: return "connecting";
    case Link::Site: return "site";
    case Link::Ours: return "robot";
  }
  return "?";
}

Keeper::Keeper(Mode mode, double now, Timing timing)
: mode_(mode), timing_(timing), quiet_since_(now)
{
}

void Keeper::set_mode(Mode mode)
{
  stop_ = mode == Mode::Auto && mode_ == Mode::Robot;
  enforce_ = mode == Mode::Robot;
  by_hand_ = false;
  mode_ = mode;
}

void Keeper::probe()
{
  stop_ = mode_ == Mode::Auto;
}

Action Keeper::step(Link link, double now)
{
  last_link_ = link;
  if (link == Link::Off) {
    quiet_since_.reset();   // count again from when the card is back
    return Action::None;
  }
  if (link == Link::Site || link == Link::Ours) {
    quiet_since_.reset();
  } else if (!quiet_since_) {
    quiet_since_ = now;
  }
  const auto try_start = [&]() {
      if (now - last_try_ < timing_.retry) {
        return Action::None;
      }
      last_try_ = now;
      return Action::StartAp;
    };

  if (mode_ == Mode::Robot) {
    stop_ = false;
    if (link == Link::Ours) {
      enforce_ = by_hand_ = false;
      return Action::None;
    }
    if (enforce_) {
      return try_start();
    }
    by_hand_ = link == Link::Site;
    if (by_hand_) {
      return Action::None;
    }
    return now - *quiet_since_ >= timing_.robot_idle ? try_start() : Action::None;
  }

  enforce_ = by_hand_ = false;
  if (stop_) {
    stop_ = false;
    if (link == Link::Ours) {
      quiet_since_ = now;
      return Action::StopAp;
    }
  }
  if ((link == Link::Idle || link == Link::Busy) && now - *quiet_since_ >= timing_.grace) {
    return try_start();
  }
  return Action::None;
}

void Keeper::started(bool ok)
{
  if (ok) {
    enforce_ = false;
  }
}

std::optional<double> Keeper::starts_in(double now) const
{
  if (mode_ != Mode::Auto || !quiet_since_ ||
    (last_link_ != Link::Idle && last_link_ != Link::Busy))
  {
    return std::nullopt;
  }
  return std::max(0.0, timing_.grace - (now - *quiet_since_));
}

}  // namespace rover_wifi
