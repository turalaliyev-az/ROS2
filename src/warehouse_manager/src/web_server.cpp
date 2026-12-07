#include "warehouse_manager/web_server.hpp"

#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <boost/beast/websocket.hpp>

#include <chrono>
#include <fstream>
#include <sstream>
#include <utility>

namespace warehouse_manager
{

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;

namespace
{
constexpr auto kPushEvery = std::chrono::milliseconds(200);
constexpr size_t kMaxCommands = 100;
constexpr size_t kMaxCommandBytes = 4096;
class WsSession;
}  // namespace

struct WebServer::Shared
{
  net::io_context ioc{1};
  tcp::acceptor acceptor{ioc};
  net::steady_timer push_timer{ioc};
  std::string root;
  std::mutex mu;
  std::string state = "{}";
  std::vector<std::string> commands;
  std::vector<std::weak_ptr<WsSession>> sessions;   // touched on the I/O thread only
};

namespace
{

class WsSession : public std::enable_shared_from_this<WsSession>
{
public:
  WsSession(tcp::socket socket, WebServer::Shared * shared)
  : ws_(std::move(socket)), shared_(shared) {}

  void accept(http::request<http::string_body> req)
  {
    ws_.set_option(websocket::stream_base::timeout::suggested(beast::role_type::server));
    ws_.read_message_max(kMaxCommandBytes);
    ws_.async_accept(req, [self = shared_from_this()](beast::error_code ec) {
        if (ec) {
          return;
        }
        self->shared_->sessions.push_back(self);
        self->read();
      });
  }

  // The latest state, unless the last one is still on its way (slow browser).
  void push(const std::shared_ptr<const std::string> & msg)
  {
    if (writing_ || dead_) {
      return;
    }
    writing_ = true;
    out_ = msg;
    ws_.text(true);
    ws_.async_write(net::buffer(*out_), [self = shared_from_this()](beast::error_code ec, size_t) {
        self->writing_ = false;
        if (ec) {
          self->dead_ = true;
        }
      });
  }

  bool dead() const {return dead_;}

private:
  void read()
  {
    ws_.async_read(buf_, [self = shared_from_this()](beast::error_code ec, size_t) {
        if (ec) {
          self->dead_ = true;
          return;
        }
        std::string text = beast::buffers_to_string(self->buf_.data());
        self->buf_.consume(self->buf_.size());
        {
          std::lock_guard<std::mutex> lock(self->shared_->mu);
          if (self->shared_->commands.size() < kMaxCommands) {
            self->shared_->commands.push_back(std::move(text));
          }
        }
        self->read();
      });
  }

  websocket::stream<beast::tcp_stream> ws_;
  WebServer::Shared * shared_;   // the server outlives its sessions
  beast::flat_buffer buf_;
  std::shared_ptr<const std::string> out_;
  bool writing_ = false;
  bool dead_ = false;
};

class HttpSession : public std::enable_shared_from_this<HttpSession>
{
public:
  HttpSession(tcp::socket socket, WebServer::Shared * shared)
  : stream_(std::move(socket)), shared_(shared) {}

  void run()
  {
    stream_.expires_after(std::chrono::seconds(30));
    http::async_read(stream_, buf_, req_,
      [self = shared_from_this()](beast::error_code ec, size_t) {
        if (!ec) {
          self->handle();
        }
      });
  }

private:
  void handle()
  {
    if (websocket::is_upgrade(req_) && req_.target() == "/ws") {
      stream_.expires_never();
      std::make_shared<WsSession>(stream_.release_socket(), shared_)->accept(std::move(req_));
      return;
    }
    auto res = std::make_shared<http::response<http::string_body>>(respond());
    http::async_write(stream_, *res, [self = shared_from_this(), res](beast::error_code, size_t) {
        beast::error_code ignored;
        self->stream_.socket().shutdown(tcp::socket::shutdown_send, ignored);
      });
  }

  http::response<http::string_body> respond()
  {
    http::response<http::string_body> res;
    res.version(req_.version());
    res.keep_alive(false);
    res.set(http::field::server, "warehouse_manager");
    res.set(http::field::cache_control, "no-cache");
    if (req_.method() != http::verb::get && req_.method() != http::verb::head) {
      res.result(http::status::method_not_allowed);
      return res;
    }
    const std::string path = safe_path(shared_->root, std::string(req_.target()));
    std::ifstream f(path, std::ios::binary);
    if (path.empty() || !f) {
      res.result(http::status::not_found);
      res.set(http::field::content_type, "text/plain");
      res.body() = "not found";
      res.prepare_payload();
      return res;
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    res.result(http::status::ok);
    res.set(http::field::content_type, mime_type(path));
    res.body() = ss.str();
    res.prepare_payload();
    if (req_.method() == http::verb::head) {
      res.body().clear();
    }
    return res;
  }

  beast::tcp_stream stream_;
  WebServer::Shared * shared_;   // the server outlives its sessions
  beast::flat_buffer buf_;
  http::request<http::string_body> req_;
};

void accept_next(WebServer::Shared * shared)
{
  shared->acceptor.async_accept(net::make_strand(shared->ioc),
    [shared](beast::error_code ec, tcp::socket socket) {
      if (ec == net::error::operation_aborted) {
        return;
      }
      if (!ec) {
        std::make_shared<HttpSession>(std::move(socket), shared)->run();
      }
      accept_next(shared);
    });
}

void push_next(WebServer::Shared * shared)
{
  shared->push_timer.expires_after(kPushEvery);
  shared->push_timer.async_wait([shared](beast::error_code ec) {
      if (ec) {
        return;
      }
      std::shared_ptr<const std::string> msg;
      {
        std::lock_guard<std::mutex> lock(shared->mu);
        msg = std::make_shared<const std::string>(shared->state);
      }
      auto & list = shared->sessions;
      for (auto it = list.begin(); it != list.end(); ) {
        auto s = it->lock();
        if (!s || s->dead()) {
          it = list.erase(it);
          continue;
        }
        s->push(msg);
        ++it;
      }
      push_next(shared);
    });
}

}  // namespace

WebServer::WebServer(const std::string & address, unsigned short port, const std::string & web_root)
: shared_(std::make_unique<Shared>())
{
  shared_->root = web_root;
  const tcp::endpoint ep(net::ip::make_address(address), port);
  shared_->acceptor.open(ep.protocol());
  shared_->acceptor.set_option(net::socket_base::reuse_address(true));
  shared_->acceptor.bind(ep);
  shared_->acceptor.listen(net::socket_base::max_listen_connections);
}

WebServer::~WebServer()
{
  stop();
}

void WebServer::start()
{
  accept_next(shared_.get());
  push_next(shared_.get());
  thread_ = std::thread([shared = shared_.get()] {shared->ioc.run();});
}

void WebServer::stop()
{
  shared_->ioc.stop();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void WebServer::set_state(std::string json)
{
  std::lock_guard<std::mutex> lock(shared_->mu);
  shared_->state = std::move(json);
}

std::vector<std::string> WebServer::take_commands()
{
  std::lock_guard<std::mutex> lock(shared_->mu);
  std::vector<std::string> out;
  out.swap(shared_->commands);
  return out;
}

unsigned short WebServer::port() const
{
  return shared_->acceptor.local_endpoint().port();
}

std::string safe_path(const std::string & root, const std::string & target)
{
  std::string t = target.substr(0, target.find('?'));
  if (t.empty() || t[0] != '/' || t.find("..") != std::string::npos ||
    t.find('\\') != std::string::npos || t.find('\0') != std::string::npos)
  {
    return "";
  }
  if (t == "/") {
    t = "/index.html";
  }
  return root + t;
}

std::string mime_type(const std::string & path)
{
  auto ends = [&path](const char * ext) {
      const std::string e(ext);
      return path.size() >= e.size() && path.compare(path.size() - e.size(), e.size(), e) == 0;
    };
  if (ends(".html")) {return "text/html; charset=utf-8";}
  if (ends(".js")) {return "application/javascript; charset=utf-8";}
  if (ends(".css")) {return "text/css; charset=utf-8";}
  if (ends(".json")) {return "application/json";}
  if (ends(".svg")) {return "image/svg+xml";}
  if (ends(".png")) {return "image/png";}
  return "application/octet-stream";
}

}  // namespace warehouse_manager
