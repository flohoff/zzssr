#include "app/links.hpp"

#include <cerrno>
#include <cstring>
#include <stdexcept>

#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <termios.h>
#include <unistd.h>

namespace app {

namespace {
/// Most data queued towards a receiver that does not keep up.
constexpr size_t kMaxPending = 8192;
/// Longest wait for a TCP connection [ms].
constexpr int kConnectMilliseconds = 1000;

void nonBlocking(int fd) {
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
}

std::runtime_error failure(const std::string &what) {
  return std::runtime_error(what + ": " + std::strerror(errno));
}

speed_t speed(int baud) {
  switch (baud) {
  case 9600:
    return B9600;
  case 19200:
    return B19200;
  case 38400:
    return B38400;
  case 57600:
    return B57600;
  case 115200:
    return B115200;
  case 230400:
    return B230400;
  case 460800:
    return B460800;
  case 921600:
    return B921600;
  }
  throw std::runtime_error("unsupported speed " + std::to_string(baud));
}
} // namespace

void Descriptor::reset(int fd) {
  if (fd_ >= 0)
    ::close(fd_);
  fd_ = fd;
}

UnixListener::UnixListener(const std::string &path) : path_(path) {
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  if (path.empty() || path.size() >= sizeof address.sun_path)
    throw std::runtime_error("unusable socket path: " + path);
  std::memcpy(address.sun_path, path.c_str(), path.size());
  auto *generic = reinterpret_cast<sockaddr *>(&address);

  // Only a socket nobody listens on may be replaced; never any other file.
  struct stat info{};
  if (lstat(path.c_str(), &info) == 0) {
    if (!S_ISSOCK(info.st_mode))
      throw std::runtime_error(path + " exists and is not a socket");
    Descriptor probe;
    probe.reset(socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0));
    if (connect(probe.get(), generic, sizeof address) == 0)
      throw std::runtime_error(path + " is in use");
    unlink(path.c_str());
  }
  server_.reset(socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0));
  if (!server_.open() || bind(server_.get(), generic, sizeof address) != 0)
    throw failure("cannot create " + path);
  if (listen(server_.get(), 1) != 0)
    throw failure("cannot listen on " + path);
  nonBlocking(server_.get());
}

UnixListener::~UnixListener() { unlink(path_.c_str()); }

bool UnixListener::accept() {
  int fd =
      accept4(server_.get(), nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
  if (fd < 0)
    return false;
  client_.reset(fd);
  return true;
}

size_t UnixListener::read(uint8_t *data, size_t size) {
  if (!client_.open())
    return 0;
  ssize_t n = ::read(client_.get(), data, size);
  if (n > 0)
    return static_cast<size_t>(n);
  if (n == 0 || (errno != EAGAIN && errno != EINTR))
    client_.reset();
  return 0;
}

ReceiverLink::ReceiverLink(const std::string &address, int baud)
    : address_(address), baud_(baud) {
  if (address.rfind("tcp:", 0) == 0) {
    size_t colon = address.rfind(':');
    if (colon <= 4 || colon + 1 == address.size())
      throw std::runtime_error("expected tcp:host:port, not " + address);
    host_ = address.substr(4, colon - 4);
    port_ = address.substr(colon + 1);
  } else {
    speed(baud); // reject an unsupported speed at once
  }
}

std::string ReceiverLink::open() {
  if (fd_.open())
    return "";
  pending_.clear();
  if (!host_.empty()) {
    addrinfo hints{}, *found = nullptr;
    hints.ai_socktype = SOCK_STREAM;
    if (int rc = getaddrinfo(host_.c_str(), port_.c_str(), &hints, &found))
      return address_ + ": " + gai_strerror(rc);
    std::string error = address_ + ": no address";
    for (addrinfo *a = found; a && !fd_.open(); a = a->ai_next) {
      int fd = socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC, 0);
      if (fd < 0)
        continue;
      // never wait long: the correction input must keep flowing meanwhile
      nonBlocking(fd);
      int result = 0;
      if (connect(fd, a->ai_addr, a->ai_addrlen) != 0) {
        result = errno;
        pollfd wait{fd, POLLOUT, 0};
        if (result == EINPROGRESS) {
          result = ETIMEDOUT;
          socklen_t length = sizeof result;
          if (::poll(&wait, 1, kConnectMilliseconds) > 0)
            getsockopt(fd, SOL_SOCKET, SO_ERROR, &result, &length);
        }
      }
      if (result == 0) {
        fd_.reset(fd);
      } else {
        error = address_ + ": " + std::strerror(result);
        ::close(fd);
      }
    }
    freeaddrinfo(found);
    return fd_.open() ? "" : error;
  }

  int fd = ::open(address_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0)
    return address_ + ": " + std::strerror(errno);
  // raw 8N1; only the host side of the line is configured here
  termios t{};
  if (tcgetattr(fd, &t) != 0) {
    std::string error = address_ + ": not a serial device";
    ::close(fd);
    return error;
  }
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~(CSTOPB | CRTSCTS);
  cfsetispeed(&t, speed(baud_));
  cfsetospeed(&t, speed(baud_));
  if (tcsetattr(fd, TCSANOW, &t) != 0) {
    std::string error = address_ + ": " + std::strerror(errno);
    ::close(fd);
    return error;
  }
  tcflush(fd, TCIOFLUSH);
  fd_.reset(fd);
  return "";
}

size_t ReceiverLink::read(uint8_t *data, size_t size) {
  if (!fd_.open())
    return 0;
  ssize_t n = ::read(fd_.get(), data, size);
  if (n > 0)
    return static_cast<size_t>(n);
  // end of file also means an unplugged USB adapter
  if (n == 0 || (errno != EAGAIN && errno != EINTR))
    fd_.reset();
  return 0;
}

bool ReceiverLink::send(const uint8_t *data, size_t size) {
  if (!fd_.open() || pending_.size() + size > kMaxPending)
    return false;
  pending_.insert(pending_.end(), data, data + size);
  flush();
  return true;
}

void ReceiverLink::flush() {
  while (fd_.open() && !pending_.empty()) {
    ssize_t n = ::write(fd_.get(), pending_.data(), pending_.size());
    if (n > 0) {
      pending_.erase(pending_.begin(), pending_.begin() + n);
    } else if (errno != EINTR) {
      if (errno != EAGAIN)
        fd_.reset();
      return;
    }
  }
}

} // namespace app
