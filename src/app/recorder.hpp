#pragma once
/// \file
/// Recording of the input streams, to replay and analyse a run later.
///
/// The file is a sequence of records
///
///     <unix time> <stream> <length>\n<length bytes>
///
/// with the streams "dab" and "rover", exactly the bytes handed to the engine,
/// in pieces as they arrived. This is the format of tools/record, so the other
/// tools (unrec, replay, obscompare) read it.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

namespace app {

class Recorder {
public:
  /// A recorder that records nothing.
  Recorder() = default;
  ~Recorder() { close(); }
  Recorder(const Recorder &) = delete;
  Recorder &operator=(const Recorder &) = delete;

  /// Start recording into a new file. Throws std::runtime_error if it cannot
  /// be created; an existing file is never overwritten.
  void open(const std::string &path);
  bool active() const { return file_ != nullptr; }
  uint64_t bytes() const { return bytes_; }

  /// Append one record. Each is flushed, so little is lost if the program is
  /// killed.
  /// \param stream  "dab" or "rover"
  /// \param time    seconds since 1970
  /// \return false if writing failed just now; recording has then stopped
  bool write(const char *stream, double time, const uint8_t *data, size_t size);

private:
  void close();

  std::FILE *file_ = nullptr;
  uint64_t bytes_ = 0;
};

} // namespace app
