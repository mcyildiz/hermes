#include "gui/scene/line_reader.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <stdexcept>
#include <utility>

#include <pthread.h>
#include <sys/select.h>
#include <unistd.h>

namespace hermes::gui {

LineReader::LineReader(int fd, std::function<void()> on_input)
    : fd_(fd), tty_(isatty(fd) != 0), on_input_(std::move(on_input)) {
  if (pipe(stop_pipe_) != 0)
    throw std::runtime_error(std::string("cannot read commands from the terminal: ") + std::strerror(errno));
  thread_ = std::thread([this] { run(); });
}

LineReader::~LineReader() {
  const char c = 0;
  while (write(stop_pipe_[1], &c, 1) < 0 && errno == EINTR) {
  }
  thread_.join();
  close(stop_pipe_[0]);
  close(stop_pipe_[1]);
}

std::vector<std::string> LineReader::take() {
  std::lock_guard lk(mu_);
  return std::exchange(lines_, {});
}

bool LineReader::ended() const {
  std::lock_guard lk(mu_);
  return ended_;
}

bool LineReader::foreground() const { return !tty_ || tcgetpgrp(fd_) == getpgrp(); }

// select(), not poll(): macOS poll() has not always supported terminals.
bool LineReader::wait_readable(bool with_input, int timeout_ms, bool* readable) {
  fd_set set;
  FD_ZERO(&set);
  FD_SET(stop_pipe_[0], &set);
  if (with_input) FD_SET(fd_, &set);
  timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
  const int n = select(std::max(stop_pipe_[0], fd_) + 1, &set, nullptr, nullptr, timeout_ms < 0 ? nullptr : &tv);
  *readable = n > 0 && with_input && FD_ISSET(fd_, &set);
  if (n < 0) return errno == EINTR;
  return !(n > 0 && FD_ISSET(stop_pipe_[0], &set));
}

void LineReader::run() {
  // Signals belong to the main thread. With SIGTTIN blocked, a read that
  // races with going to the background fails (EIO) instead of stopping the
  // whole program, window included.
  sigset_t all;
  sigfillset(&all);
  pthread_sigmask(SIG_BLOCK, &all, nullptr);

  std::string partial;
  char buf[4096];
  while (true) {
    const bool fg = foreground();
    bool readable = false;
    // Wake up now and then: the terminal can change hands while we wait.
    if (!wait_readable(fg, tty_ ? 500 : -1, &readable)) return;
    if (!readable || !foreground()) continue;
    const ssize_t n = read(fd_, buf, sizeof buf);
    if (n < 0 && (errno == EINTR || errno == EAGAIN || !foreground())) continue;
    {
      std::lock_guard lk(mu_);
      if (n <= 0) {
        if (!partial.empty()) lines_.push_back(std::move(partial));
        ended_ = true;
      } else {
        for (ssize_t i = 0; i < n; ++i) {
          if (buf[i] != '\n') {
            partial += buf[i];
            continue;
          }
          if (!partial.empty() && partial.back() == '\r') partial.pop_back();
          lines_.push_back(std::exchange(partial, {}));
        }
      }
    }
    if (on_input_) on_input_();
    if (n <= 0) return;
  }
}

}  // namespace hermes::gui
