#include "rover_files/safe_json.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <optional>
#include <stdexcept>

namespace rover_files
{

namespace
{

[[noreturn]] void fail(const std::string & what)
{
  throw std::runtime_error(what + ": " + std::strerror(errno));
}

// Readable by the robot's user only: the orders' file carries their codes.
void write_synced(const std::string & path, const std::string & text)
{
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
  if (fd < 0) {
    fail("cannot write " + path);
  }
  std::size_t done = 0;
  while (done < text.size()) {
    const ssize_t n = ::write(fd, text.data() + done, text.size() - done);
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n <= 0) {
      ::close(fd);
      fail("cannot write " + path);
    }
    done += static_cast<std::size_t>(n);
  }
  if (::fsync(fd) != 0) {
    ::close(fd);
    fail("cannot sync " + path);
  }
  ::close(fd);
}

void sync_directory(const std::string & path)
{
  const auto slash = path.find_last_of('/');
  const std::string dir = slash == std::string::npos ? "." : path.substr(0, slash + 1);
  const int fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (fd >= 0) {
    ::fsync(fd);
    ::close(fd);
  }
}

bool exists(const std::string & path)
{
  struct stat s;
  return ::stat(path.c_str(), &s) == 0;
}

std::optional<nlohmann::json> read(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return std::nullopt;
  }
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  auto j = nlohmann::json::parse(text, nullptr, false);
  if (j.is_discarded() || !j.is_object()) {
    return std::nullopt;
  }
  return j;
}

}  // namespace

void save_file(const std::string & path, const nlohmann::json & data)
{
  // Text a phone sent may be broken UTF-8: replaced, never a reason not to save.
  const std::string text =
    data.dump(1, ' ', false, nlohmann::json::error_handler_t::replace) + "\n";
  write_synced(path + ".new", text);
  if (read(path)) {   // only a good file becomes the copy
    std::rename(path.c_str(), (path + ".bak").c_str());
  }
  if (std::rename((path + ".new").c_str(), path.c_str()) != 0) {
    fail("cannot replace " + path);
  }
  sync_directory(path);
}

Loaded load_file(const std::string & path, nlohmann::json & data)
{
  const bool there = exists(path), copy_there = exists(path + ".bak");
  if (auto j = read(path)) {
    data = *j;
    return Loaded::Ok;
  }
  if (there) {
    std::rename(path.c_str(), (path + ".damaged").c_str());
  }
  if (auto j = read(path + ".bak")) {
    data = *j;
    return Loaded::FromCopy;
  }
  return there || copy_there ? Loaded::Lost : Loaded::None;
}

}  // namespace rover_files
