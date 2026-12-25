#pragma once

// All hermes options, handled in one place and defined by the tools.
//
// Each tool (placer, router, QoR, readers, GUI, ...) defines its options next
// to its own code with an OptionArea (hermes/config/declare.hpp): name, type,
// allowed range, description and the field of the tool's option struct it
// sets. This file is the handler they share: it reads the option file and the
// command line at startup, before any tool runs, checks every value, lets the
// console set, show and reset options later, and writes option files.
//
// Tools never look options up by name: they get their own struct, copied from
// a Config when a step starts, so a running step is not affected by later
// changes and engines work without any of this (Python, tests).
//
//   Config cfg;                                  // every default
//   cfg.read_file("hermes.cfg");                 // throws ConfigError: file:line: ...
//   cfg.set("gr.user.max_iterations", "40", "--set");
//   GlobalRouter router(cfg.of<GlobalRouterOptions>());
//
// Names are <area>.<level>.<name>. The area says what the option acts on (pl,
// gr, db.model, sta, flow, qor, gui, log, track, io, run), the level who it
// is for:
//   pl.user.density               users
//   pl.debug.log_interval         finding out what a tool does
//   pl.private.max_backtracks     a tool's internals; setting one warns
//
// File: one `name = value` per line, # comments. The syntax is a subset of
// TOML, so [sections] and lists work too:
//   pl.user.density = 0.8
//   track.user.tags = ["sweep", "adaptec2"]
//   [gr.user]
//   max_iterations = 40           # the same as gr.user.max_iterations = 40
// Quotes may be left out around text. Every mistake in a file is reported,
// with its line.
//
// Order: defaults, then the option file, then the command line, then what the
// console sets. (Reader options in a hermes.inputs manifest count as defaults.)
//
// Secrets (API keys, tokens) are never options: they come from environment
// variables or key files.

#include <map>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeindex>
#include <vector>

namespace hermes {

class ConfigError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

enum class OptionLevel { User, Debug, Private };

/// What there is to know about an option, for listings and files.
struct OptionInfo {
  std::string name;           ///< "pl.user.density"
  std::string area;           ///< "pl"
  std::string title;          ///< "Placement"
  OptionLevel level = OptionLevel::User;
  std::string type;           ///< "number", "whole number", "true/false", "text", "list".
  std::string default_value;  ///< As written in a file.
  std::string range;          ///< e.g. "0 < x <= 1"; "" = any.
  std::string help;
  bool startup_only = false;  ///< Read once at startup; the console cannot change it.
  std::vector<std::string> shorts;  ///< Short names in console steps ("density").
};

class Config {
 public:
  // --- For the tools ------------------------------------------------------------
  /// A tool's option struct with the values set so far (its defaults if none).
  template <class T>
  const T& of() const {
    static const T defaults{};
    const auto it = slots_.find(typeid(T));
    return it == slots_.end() ? defaults : *static_cast<const T*>(it->second.get());
  }
  /// To write it (used by OptionArea; set options through set() so that they
  /// are checked).
  template <class T>
  T& edit() {
    auto p = std::make_shared<T>(of<T>());  // Copies of this Config keep the old one.
    T& r = *p;
    slots_[typeid(T)] = std::move(p);
    return r;
  }

  // --- By name --------------------------------------------------------------------
  /// Checks and sets one option; `value` as written in a file. `origin` says
  /// where it came from ("hermes.cfg:12"). Throws ConfigError; then nothing changed.
  void set(std::string_view name, std::string_view value, std::string origin);
  /// Back to the default.
  void reset(std::string_view name);
  /// The value as it would be written in a file.
  std::string get(std::string_view name) const;
  /// Where an option was set; "" = it has its default.
  std::string origin(std::string_view name) const;
  /// Names that were set, in listing order.
  std::vector<std::string> changed() const;
  /// Reads an option file. Throws ConfigError listing every mistake; then
  /// nothing changed.
  void read_file(const std::string& path);
  /// The same for text (`source` names it in messages).
  void read_text(std::string_view text, const std::string& source);

  /// A file with every user option (and debug and private ones if asked for),
  /// its default and what it does. Options that were set are active lines and
  /// always there, the others are commented out.
  std::string to_file(bool debug = false, bool private_too = false) const;
  /// The options that were set, as a JSON object (run records).
  std::string to_json() const;
  /// "x is a private option ..." for each private option that was set.
  std::vector<std::string> warnings() const;

  // --- Definitions -------------------------------------------------------------------
  static std::span<const OptionInfo> options();
  static const OptionInfo* find(std::string_view name);
  /// "unknown option 'x'; did you mean ...?".
  static std::string unknown_message(std::string_view name);
  /// The options a console step's short name stands for (density ->
  /// pl.user.density; grid -> gr.user.grid_x and grid_y).
  static std::vector<std::string> from_short(std::string_view key);

 private:
  std::map<std::type_index, std::shared_ptr<const void>> slots_;
  std::map<std::string, std::string, std::less<>> origin_;
};

// --- Command line ------------------------------------------------------------------

inline constexpr const char* kConfigFileName = "hermes.cfg";

/// Options of the program itself (area "run").
struct RunOptions {
  int threads = 0;  ///< 0 = default.
};

/// What every hermes program takes, anywhere on its command line:
///   --config FILE, --set NAME=VALUE (repeatable), --threads N, -q
struct CommandLine {
  Config config;
  std::string config_file;         ///< The file that was read ("" = none).
  std::vector<std::string> rest;   ///< The other arguments, in order.
};

/// Reads the options: the file (--config, else hermes.cfg in the current
/// directory if there is one), then --set, --threads and -q, and applies the
/// thread count. A removed option (--log-file, --opt, ...) is an error that
/// names its new home. Throws ConfigError. `find_file` false: only --config.
CommandLine read_command_line(int argc, char** argv, bool find_file = true);

}  // namespace hermes
