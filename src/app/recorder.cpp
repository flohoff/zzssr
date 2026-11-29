#include "app/recorder.hpp"

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace app {

void Recorder::open(const std::string &path) {
  close();
  // "x": fail rather than overwrite; "e": not inherited by other programs
  file_ = std::fopen(path.c_str(), "wbxe");
  if (!file_)
    throw std::runtime_error("cannot record to " + path + ": " +
                             std::strerror(errno));
  bytes_ = 0;
}

void Recorder::close() {
  if (file_)
    std::fclose(file_);
  file_ = nullptr;
}

bool Recorder::write(const char *stream, double time, const uint8_t *data,
                     size_t size) {
  if (!file_ || !size)
    return true;
  int head = std::fprintf(file_, "%.6f %s %zu\n", time, stream, size);
  if (head < 0 || std::fwrite(data, 1, size, file_) != size ||
      std::fflush(file_) != 0) {
    close();
    return false;
  }
  bytes_ += head + size;
  return true;
}

} // namespace app
