#pragma once

// Each run writes its own log files. For the configured name "log/a.log" the
// file is "log/a.2026-12-25_23-24-05_p4182.log" (local start time and process
// id), and "log/a.log" is a link to the newest one.

#include <string>

namespace hermes::log {

struct RunFile {
  std::string path;  ///< The file to open.
  bool link;         ///< The configured name should link to it (false for devices, pipes, foreign links).
};

RunFile run_file(const std::string& configured);

/// Points `configured` at `target`, a file in the same directory. An ordinary
/// file of that name is kept under its last-write time. Returns why it
/// failed, or "".
std::string link_newest(const std::string& configured, const std::string& target);

}  // namespace hermes::log
