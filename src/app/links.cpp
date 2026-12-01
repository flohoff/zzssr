#include "app/links.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>

#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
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

namespace {
/// "host:port" of a connected consumer.
std::string peerName(const sockaddr *address, socklen_t length) {
  char host[NI_MAXHOST], port[NI_MAXSERV];
  if (getnameinfo(address, length, host, sizeof host, port, sizeof port,
                  NI_NUMERICHOST | NI_NUMERICSERV))
    return "unknown";
  return std::string(host) + ":" + port;
}
} // namespace

TcpServer::TcpServer(const std::string &address) {
  size_t colon = address.rfind(':');
  std::string host = "127.0.0.1", port = address;
  if (colon != std::string::npos) {
    host = address.substr(0, colon);
    port = address.substr(colon + 1);
    if (host.size() > 2 && host.front() == '[' && host.back() == ']')
      host = host.substr(1, host.size() - 2);
  }
  if (host.empty() || port.empty() || port.size() > 5 ||
      port.find_first_not_of("0123456789") != std::string::npos ||
      std::stoi(port) > 65535)
    throw std::runtime_error("expected [host:]port, not " + address);
  addrinfo hints{}, *found = nullptr;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_PASSIVE;
  if (int rc = getaddrinfo(host.c_str(), port.c_str(), &hints, &found))
    throw std::runtime_error(address + ": " + gai_strerror(rc));
  int error = 0;
  for (addrinfo *a = found; a && !server_.open(); a = a->ai_next) {
    Descriptor fd;
    fd.reset(socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC, 0));
    const int on = 1;
    if (fd.open() &&
        setsockopt(fd.get(), SOL_SOCKET, SO_REUSEADDR, &on, sizeof on) == 0 &&
        bind(fd.get(), a->ai_addr, a->ai_addrlen) == 0 &&
        listen(fd.get(), 8) == 0)
      server_.reset(fd.release());
    else
      error = errno;
  }
  freeaddrinfo(found);
  if (!server_.open())
    throw std::runtime_error("cannot listen on " + address + ": " +
                             std::strerror(error));
  nonBlocking(server_.get());
}

int TcpServer::port() const {
  sockaddr_storage a{};
  socklen_t length = sizeof a;
  getsockname(server_.get(), reinterpret_cast<sockaddr *>(&a), &length);
  return ntohs(a.ss_family == AF_INET6
                   ? reinterpret_cast<sockaddr_in6 *>(&a)->sin6_port
                   : reinterpret_cast<sockaddr_in *>(&a)->sin_port);
}

void TcpServer::watch(std::vector<pollfd> &set) const {
  set.push_back({server_.get(), POLLIN, 0});
  for (const auto &c : clients_)
    set.push_back(
        {c->fd.get(),
         static_cast<short>(POLLIN | (c->pending.empty() ? 0 : POLLOUT)), 0});
}

std::vector<std::string> TcpServer::handle(const pollfd *set, size_t size) {
  std::vector<std::string> notes;
  // consumers first: accepting changes the list
  for (size_t i = 1; i < size; ++i) {
    auto c =
        std::find_if(clients_.begin(), clients_.end(), [&](const auto &client) {
          return client->fd.get() == set[i].fd;
        });
    if (!set[i].revents || c == clients_.end())
      continue;
    bool alive = !(set[i].revents & POLLOUT) || flush(**c);
    if (alive && set[i].revents & (POLLIN | POLLERR | POLLHUP)) {
      uint8_t discard[256];
      ssize_t n = ::recv(set[i].fd, discard, sizeof discard, 0);
      alive = n > 0 || (n < 0 && (errno == EAGAIN || errno == EINTR));
    }
    if (!alive) {
      notes.push_back((*c)->name + " disconnected");
      clients_.erase(c);
    }
  }
  if (size && set[0].revents) {
    sockaddr_storage a{};
    socklen_t length = sizeof a;
    auto *generic = reinterpret_cast<sockaddr *>(&a);
    int fd =
        accept4(server_.get(), generic, &length, SOCK_CLOEXEC | SOCK_NONBLOCK);
    if (fd >= 0) {
      auto client = std::make_unique<Client>();
      client->fd.reset(fd);
      client->name = peerName(generic, length);
      if (clients_.size() < kMaxClients) {
        notes.push_back(client->name + " connected");
        clients_.push_back(std::move(client));
      } else {
        notes.push_back(client->name + " refused: too many consumers");
      }
    }
  }
  return notes;
}

std::vector<std::string> TcpServer::send(const uint8_t *data, size_t size) {
  std::vector<std::string> notes;
  for (auto c = clients_.begin(); c != clients_.end();) {
    Client &client = **c;
    const char *why = nullptr;
    if (client.pending.size() + size > kMaxBacklog) {
      why = " too slow, disconnected";
    } else {
      client.pending.insert(client.pending.end(), data, data + size);
      if (!flush(client))
        why = " disconnected";
    }
    if (why) {
      notes.push_back(client.name + why);
      c = clients_.erase(c);
    } else {
      ++c;
    }
  }
  return notes;
}

bool TcpServer::flush(Client &c) {
  while (!c.pending.empty()) {
    ssize_t n =
        ::send(c.fd.get(), c.pending.data(), c.pending.size(), MSG_NOSIGNAL);
    if (n > 0)
      c.pending.erase(c.pending.begin(), c.pending.begin() + n);
    else if (errno != EINTR)
      return errno == EAGAIN;
  }
  return true;
}

} // namespace app
