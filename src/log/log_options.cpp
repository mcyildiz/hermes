#include "hermes/log/log_options.hpp"

#include <cstdio>
#include <memory>

#include "hermes/config/declare.hpp"
#include "hermes/log/log.hpp"
#include "hermes/log/run_files.hpp"
#include "hermes/log/sinks.hpp"

namespace hermes::log {

namespace {

template <class Fn>
void with(const Config& cfg, const char* name, Fn&& fn) {
  try {
    fn();
  } catch (const std::exception& e) {
    throw ConfigError(cfg.origin(name) + ": " + name + ": " + e.what());
  }
}

/// Opens the run's own file, then points the configured name at it.
template <class FileSink>
void add_file_sink(const std::string& name) {
  if (name.empty()) return;
  const RunFile f = run_file(name);
  add_sink(std::make_shared<FileSink>(f.path));
  if (!f.link) return;
  // The log file itself works, so go on. Not through the log: stdout may carry the MCP protocol.
  if (const std::string why = link_newest(name, f.path); !why.empty()) {
    std::fprintf(stderr, "hermes: %s; this run logs to %s\n", why.c_str(), f.path.c_str());
  }
}

const OptionArea<LogOptions> kLogOptions("log", "Messages", 80, [](auto& o) {
  using L = LogOptions;
  o.custom(
      OptionLevel::User, "levels", "text",
      [](L& l, const OptionValue& v) {
        l.levels.clear();
        for (const auto& t : v.as_items()) l.levels += (l.levels.empty() ? "" : ",") + t;
      },
      [](const L& l) { return quote_option(l.levels); },
      "Levels, e.g. \"warn,place=info,route=debug\" (off error warn info verbose debug trace)");
  o.user("messages", &L::messages, "Per message id: [\"DEF-0002=5\"] prints it 5 times; also =on, =off; id * = all");
  o.user("file", &L::file, "Also write the messages to a file. Each run gets its own: a.log becomes "
         "a.<date>_<time>_p<process id>.log, and a.log links to the newest").startup_only();
  o.user("json_file", &L::json_file, "Also write them as JSON lines to a file, named the same way").startup_only();
  o.user("timestamps", &L::timestamps, "Show time and thread on the console").startup_only();
  o.user("quiet", &L::quiet, "Console shows warnings and errors only (as -q)").startup_only();
});

}  // namespace

void apply_levels(const Config& cfg) {
  const LogOptions& o = cfg.of<LogOptions>();
  with(cfg, "log.user.levels", [&] { configure(o.levels); });
  with(cfg, "log.user.messages", [&] {
    for (const auto& m : o.messages) configure("msg:" + m);
  });
}

void apply_options(const Config& cfg) {
  const LogOptions& o = cfg.of<LogOptions>();
  apply_levels(cfg);
  with(cfg, "log.user.file", [&] { add_file_sink<TextSink>(o.file); });
  with(cfg, "log.user.json_file", [&] { add_file_sink<JsonLinesSink>(o.json_file); });
  if (o.timestamps) console_sink()->set_format({true, true, false});
  if (o.quiet) console_sink()->set_level(Level::Warn);
}

}  // namespace hermes::log
