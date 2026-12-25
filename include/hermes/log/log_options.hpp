#pragma once

// The log settings as options (area "log").

#include <string>
#include <string_view>
#include <vector>

#include "hermes/config/config.hpp"

namespace hermes::log {

struct LogOptions {
  std::string levels, file, json_file;
  std::vector<std::string> messages;
  bool timestamps = false, quiet = false;
};

/// Levels, message limits, files and console format. Call once at startup.
void apply_options(const Config& cfg);
/// Levels and message limits only: they can change at any time. Throws ConfigError.
void apply_levels(const Config& cfg);

}  // namespace hermes::log
