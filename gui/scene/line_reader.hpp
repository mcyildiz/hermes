#pragma once

// Reads lines from a terminal (or any descriptor) on its own thread, so the
// UI thread never waits for input: it picks up finished lines with take().

#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace hermes::gui {

class LineReader {
 public:
  /// Starts reading `fd` (not owned, blocking mode is fine). `on_input` is
  /// called on the reader thread after new lines or the end of input; it must
  /// be thread-safe and quick (wake the event loop).
  LineReader(int fd, std::function<void()> on_input);
  /// Stops at once, also in the middle of a line.
  ~LineReader();
  LineReader(const LineReader&) = delete;
  LineReader& operator=(const LineReader&) = delete;

  /// Complete lines since the last call, oldest first. Never blocks on input.
  std::vector<std::string> take();
  /// The input ended (Ctrl-D, closed pipe). Lines read before it may still
  /// be waiting in take().
  bool ended() const;
  /// False while the program is a background job of its terminal ("hermes
  /// design &"): the terminal belongs to the shell then. Reading pauses and
  /// resumes after 'fg'. Always true when fd is not a terminal.
  bool foreground() const;

 private:
  void run();
  /// Waits up to timeout_ms (-1 = no limit); false when asked to stop.
  bool wait_readable(bool with_input, int timeout_ms, bool* readable);

  int fd_;
  bool tty_ = false;
  int stop_pipe_[2] = {-1, -1};
  std::function<void()> on_input_;
  mutable std::mutex mu_;
  std::vector<std::string> lines_;
  bool ended_ = false;
  std::thread thread_;
};

}  // namespace hermes::gui
