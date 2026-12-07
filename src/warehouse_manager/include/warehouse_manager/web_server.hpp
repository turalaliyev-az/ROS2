// The warehouse panel's web server (Boost.Beast): the page's files over HTTP
// and, on /ws, a WebSocket that pushes the latest state to every browser 5
// times a second and takes their commands. It runs on its own thread; the
// ROS side only hands it a state (set_state) and collects commands
// (take_commands), both thread-safe.
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace warehouse_manager
{

class WebServer
{
public:
  WebServer(const std::string & address, unsigned short port, const std::string & web_root);
  ~WebServer();
  WebServer(const WebServer &) = delete;
  WebServer & operator=(const WebServer &) = delete;

  void start();
  void stop();
  void set_state(std::string json);
  std::vector<std::string> take_commands();
  unsigned short port() const;

  // Used by the sessions (internal).
  struct Shared;

private:
  std::unique_ptr<Shared> shared_;   // sessions and handlers point to it; it outlives them
  std::thread thread_;
};

// What file a request path maps to under the web root (empty: refused).
std::string safe_path(const std::string & root, const std::string & target);
std::string mime_type(const std::string & path);

}  // namespace warehouse_manager
