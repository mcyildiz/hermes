// hermes_gui: interactive viewer for hermes designs.
//
//   hermes_gui [<design dir | file>] [options]
//
//   -c "cmd; cmd"       run console commands after start
//   --script FILE       run a command file (one command per line)
//   --exit              quit when the commands are done (with -c/--script)
//   --screenshot FILE   wait until the view is complete, save a PNG, quit
//   --bench [N]         measure frame times on a design (default synthetic 1M), print a table
//   --config FILE, --set NAME=VALUE, --threads N, -q   as in `hermes`
//
// The window opens before anything is loaded; loading, scene building and
// engines run in the background, so the UI stays responsive.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "gui/app/launch.hpp"
#include "gui/scene/commands.hpp"
#include "hermes/log/log.hpp"
#include "hermes/log/log_options.hpp"

using namespace hermes;
using namespace hermes::gui;

namespace {

HERMES_LOG_CHANNEL(log_gui, "gui");

void usage() {
  std::puts(
      "usage: hermes_gui [<design dir | file>] [options]\n"
      "  -c \"cmd; cmd\"       run console commands after start\n"
      "  --script FILE       run a command file (one command per line)\n"
      "  --exit              quit when the commands are done\n"
      "  --screenshot FILE   wait until the view is complete, save a PNG, quit\n"
      "  --bench [N]         frame-time benchmark (synthetic N cells, default 1000000, or the given design)\n"
      "  --config FILE       option file (default: hermes.cfg in the current directory, if there is one)\n"
      "  --set NAME=VALUE    set one option, e.g. --set gui.debug.hidden=true; 'hermes config --all' lists them\n"
      "  --threads N, -q     worker threads; warnings and errors only\n"
      "keys: F fit  Z zoom to selection  Esc clear  ` console  L layers  I inspector  A assistant  +/- zoom  arrows pan\n"
      "mouse: drag pan, wheel zoom, click select, shift-drag box zoom, Ctrl/Cmd-drag move cell");
}

}  // namespace

int main(int argc, char** argv) {
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  GuiLaunch L;
  std::string script_file;
  std::vector<std::string> commands, args;
  try {
    CommandLine cl = read_command_line(argc, argv);
    log::apply_options(cl.config);
    if (!cl.config_file.empty()) HLOG_INFO(log_gui, "options from {}", cl.config_file);
    for (const auto& w : cl.config.warnings()) HLOG_WARN(log_gui, "{}", w);
    L.config = std::move(cl.config);
    args = std::move(cl.rest);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "hermes_gui: %s\n", e.what());
    return 2;
  }
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& a = args[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= args.size()) {
        std::fprintf(stderr, "hermes_gui: %s needs a value\n", a.c_str());
        std::exit(2);
      }
      return args[++i];
    };
    if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else if (a == "-c") {
      for (auto& c : split_commands(value())) commands.push_back(std::move(c));
    } else if (a == "--script") {
      script_file = value();
    } else if (a == "--exit") {
      L.exit_after = true;
    } else if (a == "--screenshot") {
      L.screenshot = value();
    } else if (a == "--bench") {
      L.bench = true;
      if (i + 1 < args.size() && args[i + 1][0] != '-') L.bench_cells = std::atoi(args[++i].c_str());
    } else if (!a.empty() && a[0] == '-') {
      std::fprintf(stderr, "hermes_gui: unknown option %s\n", a.c_str());
      usage();
      return 2;
    } else {
      L.input = a;
    }
  }
  if (!script_file.empty()) {
    try {
      for (auto& l : read_command_file(script_file)) L.commands.push_back(std::move(l));
    } catch (const std::exception& e) {
      std::fprintf(stderr, "hermes_gui: %s\n", e.what());
      return 2;
    }
  }
  L.commands.insert(L.commands.end(), commands.begin(), commands.end());
  return run_gui(L);
}
