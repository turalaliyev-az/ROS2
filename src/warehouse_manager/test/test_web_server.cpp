#include <gtest/gtest.h>

#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <boost/beast/websocket.hpp>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <unistd.h>

#include "warehouse_manager/web_server.hpp"

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;
using warehouse_manager::WebServer;

namespace
{

std::string make_root()
{
  char dir[] = "/tmp/warehouse_web_XXXXXX";
  const std::string root = mkdtemp(dir);
  std::ofstream(root + "/index.html") << "<h1>anbar</h1>";
  std::ofstream(root + "/app.js") << "console.log(1);";
  return root;
}

http::response<http::string_body> get(unsigned short port, const std::string & target)
{
  net::io_context ioc;
  tcp::resolver resolver(ioc);
  beast::tcp_stream stream(ioc);
  stream.connect(resolver.resolve("127.0.0.1", std::to_string(port)));
  http::request<http::string_body> req{http::verb::get, target, 11};
  req.set(http::field::host, "127.0.0.1");
  http::write(stream, req);
  beast::flat_buffer buf;
  http::response<http::string_body> res;
  http::read(stream, buf, res);
  return res;
}

}  // namespace

TEST(WebServer, ServesThePageAndRefusesEscapes)
{
  const std::string root = make_root();
  WebServer server("127.0.0.1", 0, root);
  server.start();
  auto res = get(server.port(), "/");
  EXPECT_EQ(res.result(), http::status::ok);
  EXPECT_EQ(res.body(), "<h1>anbar</h1>");
  EXPECT_EQ(res[http::field::content_type], "text/html; charset=utf-8");
  res = get(server.port(), "/app.js?v=2");
  EXPECT_EQ(res.result(), http::status::ok);
  EXPECT_EQ(res[http::field::content_type], "application/javascript; charset=utf-8");
  EXPECT_EQ(get(server.port(), "/../../etc/passwd").result(), http::status::not_found);
  EXPECT_EQ(get(server.port(), "/nothing.html").result(), http::status::not_found);
  server.stop();
}

TEST(WebServer, PushesTheStateAndTakesCommands)
{
  const std::string root = make_root();
  WebServer server("127.0.0.1", 0, root);
  server.set_state("{\"rack\":1}");
  server.start();
  net::io_context ioc;
  tcp::resolver resolver(ioc);
  websocket::stream<tcp::socket> ws(ioc);
  net::connect(ws.next_layer(), resolver.resolve("127.0.0.1", std::to_string(server.port())));
  ws.handshake("127.0.0.1", "/ws");
  beast::flat_buffer buf;
  ws.read(buf);   // within one push interval
  EXPECT_EQ(beast::buffers_to_string(buf.data()), "{\"rack\":1}");
  ws.write(net::buffer(std::string("{\"cmd\":\"inbound\"}")));
  std::vector<std::string> cmds;
  for (int i = 0; i < 100 && cmds.empty(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    cmds = server.take_commands();
  }
  ASSERT_EQ(cmds.size(), 1u);
  EXPECT_EQ(cmds[0], "{\"cmd\":\"inbound\"}");
  // A newer state reaches the browser too.
  server.set_state("{\"rack\":2}");
  std::string got;
  for (int i = 0; i < 10 && got != "{\"rack\":2}"; ++i) {
    buf.consume(buf.size());
    ws.read(buf);
    got = beast::buffers_to_string(buf.data());
  }
  EXPECT_EQ(got, "{\"rack\":2}");
  ws.close(websocket::close_code::normal);
  server.stop();
}

TEST(WebServer, SafePaths)
{
  using warehouse_manager::safe_path;
  EXPECT_EQ(safe_path("/r", "/"), "/r/index.html");
  EXPECT_EQ(safe_path("/r", "/a.css?x=1"), "/r/a.css");
  EXPECT_EQ(safe_path("/r", "/../x"), "");
  EXPECT_EQ(safe_path("/r", "x"), "");
  EXPECT_EQ(safe_path("/r", "/a\\b"), "");
}
