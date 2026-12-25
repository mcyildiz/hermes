#pragma once

#include <string>
#include <vector>

#include "hermes/config/config.hpp"

namespace hermes::cli {

int cmd_shell(const Config& cfg, int argc, char** argv, int i);
int cmd_mcp(const Config& cfg, int argc, char** argv, int i);
int cmd_ai(int argc, char** argv, int i);

struct ShellArgs {
  std::string input;               ///< Design to open first ("" = none).
  Config config;
};

/// Interactive console on stdin (same commands as the GUI console, plus
/// 'ai'). Steps run as background jobs; a step that needs the design waits
/// for the running one (Ctrl-C cancels it).
int run_shell(const ShellArgs& a);

}  // namespace hermes::cli
