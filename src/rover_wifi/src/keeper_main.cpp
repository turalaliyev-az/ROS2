// rover_wifi_keeper: keeps the robot reachable from a phone on any site.
//
// Runs as the systemd user service "rover-wifi", apart from the robot's ROS
// stack (restarting that must not take the Wi-Fi with it). Everything goes
// through nmcli as the logged-in user (NetworkManager lets the local user share
// Wi-Fi and change system connections), so no root is needed.
//
// Files in ~/.rover/wifi/ (all 0600: they hold the Wi-Fi password):
//   config.yaml  mode, ssid, password (written here only; made on first run)
//   state.json   what is going on, for the control panel (every 3 s if changed,
//                at least every 10 s)
//   request      one line from the panel: "mode robot", "mode auto" or "probe";
//                read and deleted here
//
// Usage: rover_wifi_keeper                 run
//        rover_wifi_keeper --request WHAT  leave a request for the running keeper
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "rover_wifi/wifi.hpp"

extern char ** environ;

namespace
{

using rover_wifi::Action;
using rover_wifi::Link;
using rover_wifi::Mode;

const char * const CONNECTION = "rover-wifi";   // the NetworkManager profile
const char * const AP_ADDRESS = "10.42.0.1";    // the robot on its own Wi-Fi
constexpr double TICK = 3.0;   // two nmcli calls a tick were 4 % of a core at 2 s

volatile sig_atomic_t g_stop = 0;

void on_signal(int)
{
  g_stop = 1;
}

double mono()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double wall()
{
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

void log(const std::string & text)
{
  std::cout << text << std::endl;
}

std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {
    return "";
  }
  return s.substr(b, s.find_last_not_of(" \t\r\n") - b + 1);
}

// ---------------- running programs ----------------

struct Result
{
  int code = -1;
  std::string out;   // stdout and stderr
};

// nmcli's state words are translated; the parser needs the C ones.
std::vector<std::string> child_env()
{
  std::vector<std::string> env;
  for (char ** e = environ; *e != nullptr; ++e) {
    const std::string kv = *e;
    if (kv.rfind("LC_", 0) != 0 && kv.rfind("LANG=", 0) != 0 && kv.rfind("LANGUAGE=", 0) != 0) {
      env.push_back(kv);
    }
  }
  env.push_back("LC_ALL=C");
  return env;
}

Result run(const std::vector<std::string> & argv, int timeout_s = 15)
{
  static const std::vector<std::string> env = child_env();
  Result r;
  int fds[2];
  if (pipe2(fds, O_CLOEXEC) != 0) {
    r.out = std::strerror(errno);
    return r;
  }
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&actions, fds[1], 1);
  posix_spawn_file_actions_adddup2(&actions, fds[1], 2);
  std::vector<char *> args, envp;
  for (const auto & a : argv) {
    args.push_back(const_cast<char *>(a.c_str()));
  }
  args.push_back(nullptr);
  for (const auto & e : env) {
    envp.push_back(const_cast<char *>(e.c_str()));
  }
  envp.push_back(nullptr);
  pid_t pid = 0;
  const int rc = posix_spawnp(&pid, args[0], &actions, nullptr, args.data(), envp.data());
  posix_spawn_file_actions_destroy(&actions);
  close(fds[1]);
  if (rc != 0) {
    close(fds[0]);
    r.out = "cannot run " + argv[0] + ": " + std::strerror(rc);
    return r;
  }
  const double deadline = mono() + timeout_s;
  char buf[4096];
  for (;;) {
    const double left = deadline - mono();
    if (left <= 0) {
      kill(pid, SIGKILL);
      r.out += " [timed out]";
      break;
    }
    pollfd p{fds[0], POLLIN, 0};
    const int n = poll(&p, 1, static_cast<int>(left * 1000) + 1);
    if (n < 0 && errno != EINTR) {
      break;
    }
    if (n <= 0) {
      continue;
    }
    const ssize_t k = read(fds[0], buf, sizeof buf);
    if (k > 0) {
      r.out.append(buf, static_cast<std::size_t>(k));
    } else if (k == 0 || errno != EINTR) {
      break;
    }
  }
  close(fds[0]);
  int status = 0;
  while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  r.code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  return r;
}

std::string first_line(const std::string & s)
{
  return trim(s.substr(0, s.find('\n')));
}

// ---------------- files ----------------

std::string wifi_dir()
{
  const char * home = std::getenv("HOME");
  return std::string(home ? home : ".") + "/.rover/wifi";
}

bool ensure_dir(const std::string & path)
{
  std::string partial;
  std::istringstream parts(path);
  for (std::string part; std::getline(parts, part, '/'); ) {
    partial += part + "/";
    if (!part.empty() && mkdir(partial.c_str(), 0700) != 0 && errno != EEXIST) {
      return false;
    }
  }
  return true;
}

bool write_private(const std::string & path, const std::string & content)
{
  const std::string tmp = path + ".tmp";
  const int fd = open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
  if (fd < 0) {
    return false;
  }
  fchmod(fd, 0600);
  std::size_t done = 0;
  while (done < content.size()) {
    const ssize_t k = write(fd, content.data() + done, content.size() - done);
    if (k < 0 && errno == EINTR) {
      continue;
    }
    if (k <= 0) {
      close(fd);
      return false;
    }
    done += static_cast<std::size_t>(k);
  }
  fsync(fd);
  close(fd);
  return rename(tmp.c_str(), path.c_str()) == 0;
}

std::optional<std::string> read_file(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    return std::nullopt;
  }
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string quoted(const std::string & s)   // YAML and JSON both read this
{
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      char buf[8];
      std::snprintf(buf, sizeof buf, "\\u%04x", c);
      out += buf;
    } else {
      out += c;
    }
  }
  return out + "\"";
}

std::string unquoted(const std::string & s)
{
  if (s.size() < 2 || s.front() != '"' || s.back() != '"') {
    return s;
  }
  std::string out;
  for (std::size_t i = 1; i + 1 < s.size(); ++i) {
    if (s[i] == '\\' && i + 2 < s.size()) {
      ++i;
    }
    out += s[i];
  }
  return out;
}

struct Config
{
  Mode mode = Mode::Auto;
  std::string ssid, password;
};

std::string config_path()
{
  return wifi_dir() + "/config.yaml";
}

// "key: value" lines, as written by save_config.
Config load_config()
{
  Config c;
  const auto text = read_file(config_path());
  if (!text) {
    return c;
  }
  std::istringstream in(*text);
  for (std::string line; std::getline(in, line); ) {
    line = trim(line);
    const auto colon = line.find(':');
    if (line.empty() || line[0] == '#' || colon == std::string::npos) {
      continue;
    }
    const std::string key = trim(line.substr(0, colon));
    const std::string value = unquoted(trim(line.substr(colon + 1)));
    if (key == "mode") {
      c.mode = rover_wifi::parse_mode(value).value_or(Mode::Auto);
    } else if (key == "ssid") {
      c.ssid = value;
    } else if (key == "password") {
      c.password = value;
    }
  }
  return c;
}

bool save_config(const Config & c)
{
  return write_private(config_path(),
           "# The robot's own Wi-Fi (rover_wifi_keeper). Written by the keeper;\n"
           "# change the mode on the control panel (Settings -> Connection).\n"
           "# After editing ssid/password: systemctl --user restart rover-wifi\n"
           "# mode: auto  - a known Wi-Fi if one connects, else the robot's own\n"
           "#       robot - always the robot's own Wi-Fi\n"
           "mode: " + std::string(rover_wifi::mode_name(c.mode)) + "\n"
           "ssid: " + quoted(c.ssid) + "\n"
           "password: " + quoted(c.password) + "\n");
}

std::vector<unsigned char> random_bytes(std::size_t n)
{
  std::vector<unsigned char> out(n);
  std::ifstream in("/dev/urandom", std::ios::binary);
  in.read(reinterpret_cast<char *>(out.data()), static_cast<std::streamsize>(n));
  if (!in) {
    throw std::runtime_error("cannot read /dev/urandom");
  }
  return out;
}

// ---------------- NetworkManager ----------------

std::vector<std::string> autoconnect_args(Mode mode)
{
  // Robot mode: NetworkManager itself starts the access point at boot and
  // after a drop (it outranks every known network), but never replaces a
  // network someone picks by hand.
  return {"connection.autoconnect", mode == Mode::Robot ? "yes" : "no",
    "connection.autoconnect-priority", mode == Mode::Robot ? "100" : "0"};
}

bool connection_exists()
{
  const Result r = run({"nmcli", "-t", "-f", "NAME", "connection", "show"});
  std::istringstream in(r.out);
  for (std::string line; std::getline(in, line); ) {
    if (rover_wifi::split_terse(trim(line)).front() == CONNECTION) {
      return true;
    }
  }
  return false;
}

std::string nm_value(const std::string & field, bool secret)
{
  std::vector<std::string> args{"nmcli"};
  if (secret) {
    args.push_back("-s");
  }
  for (const char * a : {"-g", field.c_str(), "connection", "show", CONNECTION}) {
    args.push_back(a);
  }
  const Result r = run(args);
  return r.code == 0 ? first_line(r.out) : "";
}

struct Applied
{
  bool ok = false;        // NetworkManager took it
  bool changed = false;   // the access point's name or password changed
  std::string error;
};

// Makes the profile match the config (a running access point keeps the old
// name and password until restarted). NetworkManager allows it only while the
// user's desktop session is active: at boot the keeper can be a few seconds
// early (2026-12-11 11:30), so the caller tries again until it is taken.
Applied ensure_connection(const std::string & device, const Config & c)
{
  std::vector<std::string> settings{
    "connection.interface-name", device,
    "802-11-wireless.ssid", c.ssid,
    "802-11-wireless-security.psk", c.password};
  for (const auto & a : autoconnect_args(c.mode)) {
    settings.push_back(a);
  }
  if (!connection_exists()) {
    std::vector<std::string> args{"nmcli", "connection", "add", "type", "wifi",
      "con-name", CONNECTION,
      "802-11-wireless.mode", "ap", "802-11-wireless.band", "bg", "802-11-wireless.channel", "6",
      // WPA2 only: every phone joins it, and some cards fail WPA3 access points
      "802-11-wireless-security.key-mgmt", "wpa-psk", "802-11-wireless-security.proto", "rsn",
      "802-11-wireless-security.pairwise", "ccmp", "802-11-wireless-security.group", "ccmp",
      "802-11-wireless-security.pmf", "disable",
      // shared: NetworkManager's dnsmasq hands phones addresses
      "ipv4.method", "shared", "ipv4.addresses", std::string(AP_ADDRESS) + "/24",
      "ipv6.method", "disabled"};
    args.insert(args.end(), settings.begin(), settings.end());
    const Result r = run(args);
    if (r.code == 0) {
      log("created the NetworkManager profile " + std::string(CONNECTION));
    }
    return {r.code == 0, false, first_line(r.out)};
  }
  const bool changed = nm_value("802-11-wireless.ssid", false) != c.ssid ||
    nm_value("802-11-wireless-security.psk", true) != c.password;
  std::vector<std::string> args{"nmcli", "connection", "modify", CONNECTION};
  args.insert(args.end(), settings.begin(), settings.end());
  const Result r = run(args);
  return {r.code == 0, changed, first_line(r.out)};
}

std::string mac_of(const std::string & device)
{
  return trim(read_file("/sys/class/net/" + device + "/address").value_or(""));
}

// ---------------- the keeper ----------------

int request(const std::string & what)
{
  if (what != "robot" && what != "auto" && what != "probe") {
    std::cerr << "request: robot, auto or probe\n";
    return 2;
  }
  if (!ensure_dir(wifi_dir()) ||
    !write_private(wifi_dir() + "/request", what == "probe" ? "probe\n" : "mode " + what + "\n"))
  {
    std::cerr << "cannot write " << wifi_dir() << "/request\n";
    return 1;
  }
  return 0;
}

int keep()
{
  signal(SIGTERM, on_signal);
  signal(SIGINT, on_signal);
  if (!ensure_dir(wifi_dir())) {
    log("cannot create " + wifi_dir());
    return 1;
  }
  const std::string request_path = wifi_dir() + "/request";
  const std::string state_path = wifi_dir() + "/state.json";

  Config config = load_config();
  std::optional<rover_wifi::Keeper> keeper;
  std::string device;      // the Wi-Fi card, once seen
  int channel = 6;
  int phones = 0;
  std::string error, last_state;
  double last_write = -1e9;
  bool profile_ok = false;   // the profile matches the config (mode included)
  double profile_try = -1e9;
  std::string profile_error;
  Link last_link = Link::Off;
  std::string last_site;

  while (!g_stop) {
    const double now = mono();
    const auto wifi = rover_wifi::wifi_device(rover_wifi::parse_devices(
          run({"nmcli", "-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device"}).out));

    if (wifi && !keeper) {
      // First sight of the card: the name and password, then the profile.
      device = wifi->name;
      bool fill = false;
      if (config.ssid.empty()) {
        config.ssid = rover_wifi::ssid_for(mac_of(device));
        fill = true;
      }
      if (config.password.size() < 8) {
        config.password = rover_wifi::password_from(random_bytes(64));
        fill = true;
      }
      if (fill && !save_config(config)) {
        log("cannot write " + config_path());
      }
      keeper.emplace(config.mode, now);
      log(std::string("mode ") + rover_wifi::mode_name(config.mode) + ", Wi-Fi card " + device +
        ", robot's network " + config.ssid);
    }
    if (!keeper) {
      std::this_thread::sleep_for(std::chrono::duration<double>(TICK));
      continue;
    }

    if (const auto req = read_file(request_path)) {
      unlink(request_path.c_str());
      const std::string what = trim(*req);
      if (what == "probe") {
        log("asked to look for a known Wi-Fi again");
        keeper->probe();
      } else if (const auto m = rover_wifi::parse_mode(trim(what.substr(what.find(' ') + 1)));
        m && what.rfind("mode ", 0) == 0)
      {
        log(std::string("mode set to ") + rover_wifi::mode_name(*m));
        config.mode = *m;
        if (!save_config(config)) {
          log("cannot write " + config_path());
        }
        profile_ok = false;   // autoconnect follows the mode
        profile_try = -1e9;
        keeper->set_mode(*m);
      } else {
        log("unknown request: " + what);
      }
    }

    if (!profile_ok && now - profile_try >= 10.0) {
      profile_try = now;
      const Applied a = ensure_connection(device, config);
      if (a.ok) {
        profile_ok = true;
        if (!profile_error.empty()) {
          log("profile updated");
          profile_error.clear();
        }
        if (a.changed && wifi && wifi->connection == CONNECTION) {
          log("name or password changed: restarting the robot's Wi-Fi");
          run({"nmcli", "-w", "40", "connection", "up", CONNECTION}, 50);
        }
      } else if (a.error != profile_error) {   // once per kind of failure
        profile_error = a.error;
        log("could not update the profile (trying again every 10 s): " + a.error);
      }
    }

    // Wi-Fi switched off: NetworkManager reports the card "unavailable".
    const Link link = rover_wifi::classify(wifi, true, CONNECTION);
    const std::string site = link == Link::Site ? wifi->connection : "";
    if (link != last_link || site != last_site) {
      log(std::string("link: ") + rover_wifi::link_name(link) + (site.empty() ? "" : " " + site));
      last_link = link;
      last_site = site;
    }
    phones = link == Link::Ours ?
      rover_wifi::count_stations(run({"iw", "dev", wifi->name, "station", "dump"}).out) : 0;

    switch (keeper->step(link, now)) {
      case Action::StartAp: {
          const auto seen = rover_wifi::parse_scan(run({"nmcli", "-t", "-f", "SSID,CHAN,SIGNAL",
              "device", "wifi", "list", "ifname", wifi->name, "--rescan", "no"}).out);
          if (!seen.empty()) {
            channel = rover_wifi::choose_channel(seen);
          }
          run({"nmcli", "connection", "modify", CONNECTION,
              "802-11-wireless.channel", std::to_string(channel)});
          log("starting the robot's Wi-Fi " + config.ssid + " on channel " +
            std::to_string(channel));
          const Result r = run({"nmcli", "-w", "40", "connection", "up", CONNECTION,
              "ifname", wifi->name}, 50);
          error = r.code == 0 ? "" : first_line(r.out);
          log(r.code == 0 ? "robot's Wi-Fi is up" : "could not start it: " + error);
          keeper->started(r.code == 0);
          break;
        }
      case Action::StopAp: {
          log("closing the robot's Wi-Fi so that a known network can connect");
          const Result r = run({"nmcli", "-w", "20", "connection", "down", CONNECTION}, 30);
          if (r.code != 0) {
            log("could not close it: " + first_line(r.out));
          }
          break;
        }
      case Action::None:
        break;
    }

    // For the panel and the robot's screen.
    const auto starts_in = keeper->starts_in(now);
    std::ostringstream s;
    s << "\"mode\": " << quoted(rover_wifi::mode_name(keeper->mode()))
      << ", \"link\": " << quoted(rover_wifi::link_name(link))
      << ", \"device\": " << quoted(device)
      << ", \"site\": " << quoted(site)
      << ", \"ssid\": " << quoted(config.ssid)
      << ", \"password\": " << quoted(config.password)
      << ", \"address\": " << quoted(AP_ADDRESS)
      << ", \"channel\": " << channel
      << ", \"phones\": " << phones
      << ", \"starts_in\": " << (starts_in ? std::to_string(std::lround(*starts_in)) : "null")
      << ", \"by_hand\": " << (keeper->kept_off_by_hand() ? "true" : "false")
      << ", \"error\": " << quoted(error);
    if (s.str() != last_state || now - last_write >= 10.0) {
      char stamp[32];
      std::snprintf(stamp, sizeof stamp, "%.1f", wall());
      if (write_private(state_path, std::string("{\"updated\": ") + stamp + ", " + s.str() + "}\n")) {
        last_state = s.str();
        last_write = now;
      }
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(TICK));
  }
  log("stopped (the Wi-Fi is left as it is)");
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 3 && std::string(argv[1]) == "--request") {
    return request(argv[2]);
  }
  if (argc != 1) {
    std::cerr << "usage: rover_wifi_keeper [--request robot|auto|probe]\n";
    return 2;
  }
  try {
    return keep();
  } catch (const std::exception & e) {
    log(std::string("fatal: ") + e.what());
    return 1;
  }
}
