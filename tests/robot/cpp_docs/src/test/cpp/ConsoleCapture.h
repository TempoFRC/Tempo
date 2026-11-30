// what this process writes to stdout or stderr while a capture is open, read
// through a pipe. GoogleTest's CaptureStdout and CaptureStderr write to a file
// under /tmp on Linux; when that filesystem is full the writes fail, the
// capture reads back empty, and a test that waits for a console line waits
// until its deadline. A pipe needs no disk. Windows uses the C runtime's
// _pipe, _dup and _dup2, Linux and macOS the POSIX calls.
//
// Tempo prints the lines a robot loop says from its console thread, up to
// 20 ms after they are said (cpp/src/internal/ConsoleLines.h). A capture
// begins once the lines handed over before it have printed and ends once its
// own have, so it holds what was said while it was open.
#pragma once

#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include "../../../../../../cpp/src/internal/ConsoleLines.h"

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#else
#include <unistd.h>
#endif

namespace tempo_test {

namespace console_io {
#ifdef _WIN32
inline int make_pipe(int ends[2]) { return ::_pipe(ends, 65536, _O_BINARY); }
inline int dup(int fd) { return ::_dup(fd); }
inline int dup2(int from, int to) { return ::_dup2(from, to); }
inline int close(int fd) { return ::_close(fd); }
inline int read(int fd, char* buffer, unsigned size) {
  return ::_read(fd, buffer, size);
}
inline int fileno(std::FILE* stream) { return ::_fileno(stream); }
#else
inline int make_pipe(int ends[2]) { return ::pipe(ends); }
inline int dup(int fd) { return ::dup(fd); }
inline int dup2(int from, int to) { return ::dup2(from, to); }
inline int close(int fd) { return ::close(fd); }
inline int read(int fd, char* buffer, unsigned size) {
  return static_cast<int>(::read(fd, buffer, size));
}
inline int fileno(std::FILE* stream) { return ::fileno(stream); }
#endif
}  // namespace console_io

class ConsoleCapture final {
 public:
  /// redirect `stream`, stdout or stderr, until finish().
  explicit ConsoleCapture(std::FILE* stream) : fd_(console_io::fileno(stream)) {
    tempo::detail::console_flush();
    std::cout.flush();
    std::fflush(nullptr);
    int ends[2];
    if (console_io::make_pipe(ends) != 0) {
      throw std::runtime_error("ConsoleCapture: the pipe could not be made");
    }
    read_end_ = ends[0];
    saved_ = console_io::dup(fd_);
    console_io::dup2(ends[1], fd_);
    console_io::close(ends[1]);
    reader_ = std::thread([this] {
      char buffer[4096];
      for (;;) {
        const int n = console_io::read(read_end_, buffer, sizeof(buffer));
        if (n <= 0) break;
        text_.append(buffer, static_cast<std::size_t>(n));
      }
    });
  }

  ~ConsoleCapture() { finish(); }

  ConsoleCapture(const ConsoleCapture&) = delete;
  ConsoleCapture& operator=(const ConsoleCapture&) = delete;

  /// restore the stream and return what was written to it.
  std::string finish() {
    if (saved_ >= 0) {
      tempo::detail::console_flush();
      std::cout.flush();
      std::fflush(nullptr);
      // restoring the stream closes the pipe's last write end, so the reader
      // sees the end of what was written.
      console_io::dup2(saved_, fd_);
      console_io::close(saved_);
      saved_ = -1;
      reader_.join();
      console_io::close(read_end_);
    }
    return text_;
  }

 private:
  int fd_;
  int saved_ = -1;
  int read_end_ = -1;
  std::thread reader_;
  std::string text_;
};

}  // namespace tempo_test
