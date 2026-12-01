#pragma once
/// \file
/// The program's connections to the receivers and to consumers. All descriptors
/// are non blocking and meant to be watched with poll(); nothing here knows
/// about the data that passes through.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <poll.h>

namespace app {

/// A file descriptor that is closed with its owner.
class Descriptor {
public:
  Descriptor() = default;
  ~Descriptor() { reset(); }
  Descriptor(const Descriptor &) = delete;
  Descriptor &operator=(const Descriptor &) = delete;

  int get() const { return fd_; }
  bool open() const { return fd_ >= 0; }
  /// Close, then own `fd`.
  void reset(int fd = -1);
  /// Give up ownership without closing.
  int release() {
    int fd = fd_;
    fd_ = -1;
    return fd;
  }

private:
  int fd_ = -1;
};

/// A listening unix stream socket for one sender at a time; wradio connects to
/// it ("wradio -u path") and reconnects by itself. A new connection replaces
/// the previous one.
class UnixListener {
public:
  /// Create the socket. A stale socket file is replaced; throws
  /// std::runtime_error if the path is in use or cannot be created.
  explicit UnixListener(const std::string &path);
  /// Removes the socket file.
  ~UnixListener();

  int listenFd() const { return server_.get(); }
  /// The connected sender, or -1.
  int clientFd() const { return client_.get(); }

  /// Call when listenFd() is readable. \return true if a sender connected
  bool accept();
  /// Call when clientFd() is readable.
  /// \return bytes read; 0 if the sender is gone (or nothing was there)
  size_t read(uint8_t *data, size_t size);

private:
  std::string path_;
  Descriptor server_, client_;
};

/// The GNSS receiver: a serial device, or "tcp:host:port" for a receiver
/// behind a network serial server. Reopened after failures.
class ReceiverLink {
public:
  /// \param address  device path or tcp:host:port
  /// \param baud     serial speed; ignored for TCP
  /// Throws std::runtime_error for an unusable address or speed.
  ReceiverLink(const std::string &address, int baud);

  int fd() const { return fd_.get(); }
  /// Whether data waits to be written, i.e. poll() should watch for POLLOUT.
  bool writePending() const { return !pending_.empty(); }

  /// Close; open() starts over.
  void close() {
    fd_.reset();
    pending_.clear();
  }
  /// Try to open if closed; a TCP connection is given at most a second.
  /// \return an error text, empty on success
  std::string open();
  /// \return bytes read; closes the link on end of file or error
  size_t read(uint8_t *data, size_t size);
  /// Queue and send. Data is dropped as a whole if the link is closed or has
  /// fallen behind: late corrections are worth nothing.
  /// \return false if dropped
  bool send(const uint8_t *data, size_t size);
  /// Write queued data; call when fd() is writable.
  void flush();

private:
  std::string address_, host_, port_;
  int baud_;
  Descriptor fd_;
  std::vector<uint8_t> pending_;
};

/// A TCP server that passes a byte stream on to any number of consumers. What
/// they send is discarded.
class TcpServer {
public:
  /// Most consumers at a time.
  static constexpr size_t kMaxClients = 16;
  /// A consumer this far behind is disconnected [bytes].
  static constexpr size_t kMaxBacklog = 65536;

  /// \param address  port, host:port or [ipv6]:port; without a host only
  ///                 local connections are accepted
  /// Throws std::runtime_error if it cannot listen there.
  explicit TcpServer(const std::string &address);

  /// The port listened on.
  int port() const;
  size_t clients() const { return clients_.size(); }

  /// Append the descriptors poll() shall watch.
  void watch(std::vector<pollfd> &set) const;
  /// Handle the entries watch() appended, after poll().
  /// \return notes about consumers that came or went
  std::vector<std::string> handle(const pollfd *set, size_t size);
  /// Queue and send to every consumer.
  /// \return notes about consumers that were disconnected
  std::vector<std::string> send(const uint8_t *data, size_t size);

private:
  struct Client {
    Descriptor fd;
    std::string name;
    std::vector<uint8_t> pending;
  };
  /// \return false if the consumer is gone
  static bool flush(Client &client);

  Descriptor server_;
  std::vector<std::unique_ptr<Client>> clients_;
};

} // namespace app
