#include "hermes/config/config.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <sstream>

#include "hermes/config/declare.hpp"
#include "hermes/core/json.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes {

namespace {

std::string_view trim(std::string_view s) {
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string_view::npos) return {};
  return s.substr(b, s.find_last_not_of(" \t\r\n") - b + 1);
}

/// Walks over text outside quotes: a comment ends the line, brackets count.
struct Scan {
  char quote = 0;
  int depth = 0;
  /// The part of `line` before a comment. Quotes do not go over line ends.
  std::string_view line(std::string_view s) {
    quote = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
      const char c = s[i];
      if (quote) {
        if (c == '\\' && quote == '"') ++i;
        else if (c == quote) quote = 0;
      } else if (c == '"' || c == '\'') {
        quote = c;
      } else if (c == '#') {
        return s.substr(0, i);
      } else if (c == '[') {
        ++depth;
      } else if (c == ']') {
        --depth;
      }
    }
    return s;
  }
};

/// A quoted string at s[i]; i ends after it.
std::string quoted(std::string_view s, std::size_t& i) {
  const char q = s[i++];
  std::string o;
  for (; i < s.size(); ++i) {
    char c = s[i];
    if (c == q) {
      ++i;
      return o;
    }
    if (c == '\\' && q == '"' && i + 1 < s.size()) {
      c = s[++i];
      if (c == 'n') o += '\n';
      else if (c == 't') o += '\t';
      else if (c == 'r') o += '\r';
      else if (c == '"' || c == '\\') o += c;
      else throw ConfigError(std::string("unknown escape \\") + c + " (use '...' for text with backslashes)");
      continue;
    }
    o += c;
  }
  throw ConfigError("the closing quote is missing");
}

OptionValue parse_value(std::string_view s) {
  s = trim(s);
  OptionValue v;
  if (s.empty()) throw ConfigError("the value is missing");
  std::size_t i = 0;
  if (s[0] == '"' || s[0] == '\'') {
    v.text = quoted(s, i);
    v.quoted = true;
    if (i != s.size()) throw ConfigError("unexpected text after the closing quote");
    return v;
  }
  if (s[0] != '[') {
    v.text = std::string(s);
    return v;
  }
  v.list = true;
  int depth = 0;
  std::string cur;
  const auto push = [&] {
    if (const auto t = trim(cur); !t.empty()) v.items.emplace_back(t);
    cur.clear();
  };
  while (i < s.size()) {
    const char c = s[i];
    if (c == '"' || c == '\'') {
      if (!trim(cur).empty()) throw ConfigError("a comma is missing in the list");
      cur.clear();
      v.items.push_back(quoted(s, i));
      while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n')) ++i;
      if (i < s.size() && s[i] != ',' && s[i] != ']') throw ConfigError("a comma is missing in the list");
      continue;
    }
    ++i;
    if (c == '[') {
      ++depth;
    } else if (c == ']') {
      push();
      if (--depth == 0) {
        if (i != s.size()) throw ConfigError("unexpected text after the list");
        return v;
      }
    } else if (c == ',') {
      push();
    } else {
      cur += c;
    }
  }
  throw ConfigError("the closing ] is missing");
}

std::size_t distance(std::string_view a, std::string_view b) {
  std::vector<std::size_t> row(b.size() + 1);
  for (std::size_t j = 0; j <= b.size(); ++j) row[j] = j;
  for (std::size_t i = 1; i <= a.size(); ++i) {
    std::size_t diag = row[0];
    row[0] = i;
    for (std::size_t j = 1; j <= b.size(); ++j) {
      const std::size_t up = row[j];
      row[j] = std::min({up + 1, row[j - 1] + 1, diag + (a[i - 1] != b[j - 1])});
      diag = up;
    }
  }
  return row[b.size()];
}

std::string_view last_part(std::string_view name) {
  const auto dot = name.rfind('.');
  return dot == std::string_view::npos ? name : name.substr(dot + 1);
}

struct Registry {
  std::vector<OptionDef> defs;
  std::vector<OptionInfo> infos;
  std::map<std::string, std::size_t, std::less<>> index;
};

std::vector<OptionDef>& pending() {
  static std::vector<OptionDef> v;
  return v;
}

/// Every option of the tools in this program, in listing order (complete once
/// main() runs: the areas are static objects).
const Registry& registry() {
  static const Registry r = [] {
    Registry x;
    x.defs = std::move(pending());
    std::ranges::stable_sort(x.defs, {}, &OptionDef::rank);
    const Config defaults;
    for (OptionDef& d : x.defs) {
      d.info.default_value = d.get(defaults);
      if (!x.index.emplace(d.info.name, x.infos.size()).second)
        throw std::logic_error("option defined twice: " + d.info.name);
      x.infos.push_back(d.info);
    }
    return x;
  }();
  return r;
}

const OptionDef* find_def(std::string_view name) {
  const Registry& r = registry();
  const auto it = r.index.find(name);
  return it == r.index.end() ? nullptr : &r.defs[it->second];
}

const OptionDef& need(std::string_view name) {
  const OptionDef* d = find_def(name);
  if (!d) throw ConfigError(Config::unknown_message(name));
  return *d;
}


}  // namespace

// --- Definitions ---------------------------------------------------------------

namespace detail {
void register_options(std::vector<OptionDef> defs) {
  for (OptionDef& d : defs) pending().push_back(std::move(d));
}
}  // namespace detail

const std::string& OptionValue::as_text() const {
  if (list) throw ConfigError("expected one value, got a list");
  return text;
}

bool OptionValue::as_bool() const {
  const std::string& t = as_text();
  if (t == "true" || t == "1" || t == "on" || t == "yes") return true;
  if (t == "false" || t == "0" || t == "off" || t == "no") return false;
  throw ConfigError("expected true or false, got '" + t + "'");
}

double OptionValue::number(const std::string& t) {
  double v = 0;
  const char* b = t.data() + (t.starts_with("+") ? 1 : 0);
  const auto [p, ec] = std::from_chars(b, t.data() + t.size(), v);
  if (ec != std::errc() || p != t.data() + t.size() || !std::isfinite(v))
    throw ConfigError("expected a number, got '" + t + "'");
  return v;
}

double OptionValue::as_number() const { return number(as_text()); }

std::vector<std::string> OptionValue::as_items() const {
  if (list) return items;
  std::vector<std::string> out;
  if (quoted) {
    if (!text.empty()) out.push_back(text);
    return out;
  }
  std::string_view s = text;
  while (!s.empty()) {
    const auto comma = s.find(',');
    if (const auto t = trim(s.substr(0, comma)); !t.empty()) out.emplace_back(t);
    s = comma == std::string_view::npos ? std::string_view() : s.substr(comma + 1);
  }
  return out;
}

std::string OptionRange::text() const {
  const bool low = std::isfinite(lo), high = std::isfinite(hi);
  if (low && high) return std::format("{} {} x <= {}", lo, above_lo ? "<" : "<=", hi);
  if (low) return std::format("x {} {}", above_lo ? ">" : ">=", lo);
  return high ? std::format("x <= {}", hi) : std::string();
}

void OptionRange::check(double v, const std::string& as_written) const {
  if (v < lo || (above_lo && v == lo) || v > hi) throw ConfigError(as_written + " is out of range (" + text() + ")");
}

std::string quote_option(std::string_view s) {
  std::string o;
  json_escape(o, s);  // The escapes of a TOML string, too.
  return o;
}

std::string list_option(const std::vector<std::string>& texts) {
  std::string s = "[";
  for (const auto& t : texts) s += (s.size() > 1 ? ", " : "") + quote_option(t);
  return s + "]";
}

std::span<const OptionInfo> Config::options() { return registry().infos; }

const OptionInfo* Config::find(std::string_view name) {
  const OptionDef* d = find_def(name);
  return d ? &d->info : nullptr;
}

std::vector<std::string> Config::from_short(std::string_view key) {
  std::vector<std::string> v;
  for (const OptionInfo& o : options())
    if (std::ranges::find(o.shorts, key) != o.shorts.end()) v.push_back(o.name);
  return v;
}

std::string Config::unknown_message(std::string_view name) {
  const std::string head = "unknown option '" + std::string(name) + "'";
  const std::string_view last = last_part(name);
  if (last.find("token") != std::string_view::npos || last.find("api_key") != std::string_view::npos ||
      last.find("password") != std::string_view::npos)
    return head + ": keys and tokens do not belong in option files. The run server's token comes from "
                  "$HERMES_TRACK_TOKEN or track.user.token_file, the assistant's key from the places its own file names";
  if (name.starts_with("ai."))
    return head + ": the AI assistant has its own file, ~/.hermes/assistant.conf ('hermes ai init' writes it)";
  if (name.starts_with("dr.")) return head + ": the detailed router has no options yet";
  if (const auto a = from_short(name); !a.empty()) return head + "; did you mean " + a[0] + "?";
  // The same last part under another prefix or level, else the closest name.
  std::string same;
  const OptionInfo* best = nullptr;
  std::size_t best_d = std::max<std::size_t>(2, name.size() / 4) + 1;
  for (const OptionInfo& o : options()) {
    if (last_part(o.name) == last) same += (same.empty() ? "" : " or ") + o.name;
    if (const std::size_t n = distance(name, o.name); n < best_d) {
      best_d = n;
      best = &o;
    }
  }
  if (!same.empty()) return head + "; did you mean " + same + "?";
  if (best) return head + "; did you mean " + best->name + "?";
  return head + " ('hermes config --all' lists every option)";
}

// --- Values ---------------------------------------------------------------------

namespace {
void set_checked(Config& c, const OptionDef& d, std::string_view value) {
  try {
    d.set(c, parse_value(value));
  } catch (const ConfigError& e) {
    throw ConfigError(d.info.name + ": " + e.what());
  }
}
}  // namespace

void Config::set(std::string_view name, std::string_view value, std::string origin) {
  const OptionDef& d = need(name);
  // Nothing after "=" means empty text, on the command line and the console.
  set_checked(*this, d, trim(value).empty() && d.info.type == "text" ? std::string_view("\"\"") : value);
  origin_[d.info.name] = std::move(origin);
}

void Config::reset(std::string_view name) {
  const OptionDef& d = need(name);
  Config next;  // The default, with every other option of the same struct as it was.
  next.slots_ = slots_;
  set_checked(next, d, d.info.default_value);
  slots_ = std::move(next.slots_);
  origin_.erase(d.info.name);
}

std::string Config::get(std::string_view name) const { return need(name).get(*this); }

std::string Config::origin(std::string_view name) const {
  const auto it = origin_.find(name);
  return it == origin_.end() ? std::string() : it->second;
}

std::vector<std::string> Config::changed() const {
  std::vector<std::string> v;
  for (const OptionInfo& o : options())
    if (origin_.contains(o.name)) v.push_back(o.name);
  return v;
}

std::vector<std::string> Config::warnings() const {
  std::vector<std::string> v;
  for (const auto& n : changed())
    if (find(n)->level == OptionLevel::Private)
      v.push_back(n + " is a private option (" + origin(n) + "): it can change or go away without notice");
  return v;
}

void Config::read_file(const std::string& path) {
  std::error_code ec;
  std::ifstream f(path, std::ios::binary);
  if (!f || std::filesystem::is_directory(path, ec)) throw ConfigError("cannot read option file " + path);
  std::ostringstream s;
  s << f.rdbuf();
  read_text(s.str(), path);
}

void Config::read_text(std::string_view text, const std::string& source) {
  Config next = *this;
  std::map<std::string, int, std::less<>> seen;
  std::string errors;
  int errors_n = 0, line_no = 0;
  std::string section;
  if (text.starts_with("\xef\xbb\xbf")) text.remove_prefix(3);
  const auto next_line = [&]() -> std::optional<std::string_view> {
    if (text.empty()) return std::nullopt;
    ++line_no;
    const auto nl = text.find('\n');
    const std::string_view l = text.substr(0, nl);
    text = nl == std::string_view::npos ? std::string_view() : text.substr(nl + 1);
    return l;
  };
  while (const auto raw = next_line()) {
    const int at = line_no;
    try {
      Scan scan;
      std::string line(trim(scan.line(*raw)));
      if (line.empty()) continue;
      if (line[0] == '[') {
        const std::string_view name = line.size() > 2 ? trim(std::string_view(line).substr(1, line.size() - 2)) : "";
        if (line.back() != ']' || name.empty() || name.find_first_of("[]\"' ") != std::string_view::npos)
          throw ConfigError("expected [section], e.g. [pl]");
        section = std::string(name) + ".";
        const bool known = std::ranges::any_of(options(), [&](const auto& o) { return o.name.starts_with(section); });
        if (!known) throw ConfigError("no options start with '" + section + "'");
        continue;
      }
      while (scan.depth > 0) {  // A list that goes on over the next lines.
        const auto more = next_line();
        if (!more) break;
        line += "\n" + std::string(trim(scan.line(*more)));
      }
      const auto eq = line.find('=');
      if (eq == std::string::npos) throw ConfigError("expected name = value, got '" + line + "'");
      const std::string name = section + std::string(trim(std::string_view(line).substr(0, eq)));
      if (!find(name)) {
        const std::string bare = name.substr(section.size());
        if (!section.empty() && find(bare))
          throw ConfigError("'" + bare + "' is inside [" + section.substr(0, section.size() - 1) +
                            "] here; move it above the first [section]");
        throw ConfigError(unknown_message(name));
      }
      if (const auto [it, fresh] = seen.emplace(name, at); !fresh)
        throw ConfigError(std::format("{} is set twice (first on line {})", name, it->second));
      set_checked(next, need(name), std::string_view(line).substr(eq + 1));
      next.origin_[name] = std::format("{}:{}", source, at);
    } catch (const ConfigError& e) {
      ++errors_n;
      errors += std::format("{}{}:{}: {}", errors.empty() ? "" : "\n", source, at, e.what());
    }
  }
  if (errors_n) throw ConfigError(errors);
  *this = std::move(next);
}

std::string Config::to_file(bool debug, bool private_too) const {
  std::string s =
      "# hermes options. Read at startup: hermes <design> --config FILE, or automatically\n"
      "# when it is called hermes.cfg and is in the directory hermes is started from.\n"
      "#\n"
      "# One  name = value  per line. Lines that start with # are comments: the options\n"
      "# below show their defaults; remove the # to change one.\n";
  if (debug) s += "# Names with .debug. help to find out what a tool does.\n";
  if (private_too) s += "# Names with .private. are a tool's internals; they can change or go away.\n";
  std::string area;
  for (const OptionDef& d : registry().defs) {
    const OptionInfo& o = d.info;
    const bool is_set = origin_.contains(o.name);
    if (!is_set && ((o.level == OptionLevel::Debug && !debug) || (o.level == OptionLevel::Private && !private_too)))
      continue;
    if (o.title != area) {
      area = o.title;
      s += "\n# --- " + area + " " + std::string(74 - std::min<std::size_t>(70, area.size()), '-') + "\n";
    }
    s += "\n# " + o.help + (o.range.empty() ? "" : "  (" + o.range + ")") +
         (is_set ? "  default: " + o.default_value : "") + "\n";
    s += (is_set ? "" : "# ") + o.name + " = " + d.get(*this) + "\n";
  }
  return s;
}

std::string Config::to_json() const {
  JsonWriter j;
  j.begin_object();
  for (const auto& n : changed()) j.kv(n, std::string_view(get(n)));
  j.end_object();
  return j.take();
}

// --- Startup -------------------------------------------------------------------------

namespace {
const OptionArea<RunOptions> kRunOptions("run", "The program", 110, [](auto& o) {
  o.user("threads", &RunOptions::threads, "Worker threads; 0 = $HERMES_THREADS, else automatic", OptionRange{0, 1024});
});
}  // namespace

namespace {

/// Command-line options that moved: what to use now.
struct Moved {
  std::string_view flag, now;
};
constexpr Moved kMoved[] = {
    {"--opt", "io.user.<name> = <value> in the option file (e.g. io.user.def.allow_unknown_macros = true)"},
    {"--log", "log.user.levels = \"...\" in the option file"},
    {"--log-msg", "log.user.messages = [\"ID=5\"] in the option file"},
    {"--log-file", "log.user.file = \"...\" in the option file"},
    {"--log-json", "log.user.json_file = \"...\" in the option file"},
    {"--log-time", "log.user.timestamps = true in the option file"},
    {"--log-channels", "the command 'hermes log-channels'"},
    {"--no-track", "track.user.enabled = false in the option file"},
    {"--track-db", "track.user.db = \"...\" in the option file"},
    {"--runs-db", "track.user.db = \"...\" in the option file"},
    {"--track-server", "track.user.server = \"...\" in the option file"},
    {"--track-token", "the environment variable HERMES_TRACK_TOKEN, or track.user.token_file in the option file"},
    {"--run-name", "track.user.run_name = \"...\" in the option file"},
    {"--tag", "track.user.tags = [\"...\"] in the option file"},
    {"--size", "gui.user.window_size = [1600, 1000] in the option file"},
    {"--hidden", "gui.debug.hidden = true in the option file"},
    {"--no-vsync", "gui.debug.vsync = false in the option file"},
    {"--synth", "the command synth: hermes -c \"synth 20000\""},
    {"--ai-config", "the environment variable HERMES_AI_CONFIG"},
};

/// Options whose value must not be taken for an option.
constexpr std::string_view kWithValue[] = {"-c", "--commands", "--cmd", "-s", "--script", "--source",
                                           "--lef", "--def", "--screenshot"};

}  // namespace

CommandLine read_command_line(int argc, char** argv, bool find_file) {
  CommandLine cl;
  std::vector<std::string> sets;
  std::string threads;
  bool quiet = false;
  for (int i = 1; i < argc; ++i) {
    const std::string raw = argv[i];
    // Long options with one dash (-config) and with _ work too, as in other EDA tools.
    std::string a = raw;
    if (a.size() > 2 && a[0] == '-') {
      if (a[1] != '-') a = "-" + a;
      std::replace(a.begin(), a.end(), '_', '-');
    }
    const auto value = [&]() -> std::string {
      if (i + 1 >= argc) throw ConfigError(raw + " needs a value");
      return argv[++i];
    };
    if (a == "--config") {
      if (!cl.config_file.empty()) throw ConfigError("--config is given twice");
      cl.config_file = value();
    } else if (a == "--set") {
      sets.push_back(value());
    } else if (a == "--threads") {
      threads = value();
    } else if (a == "-q" || a == "--quiet") {
      quiet = true;
    } else if (const auto* m = std::ranges::find(kMoved, a, &Moved::flag); m != std::end(kMoved)) {
      throw ConfigError(raw + " is gone; use " + std::string(m->now) +
                        ".\n'hermes config hermes.cfg' writes an option file to start from; --set NAME=VALUE sets an "
                        "option for one run.");
    } else {
      cl.rest.push_back(raw);
      if (std::ranges::find(kWithValue, a) != std::end(kWithValue) && i + 1 < argc) cl.rest.push_back(argv[++i]);
    }
  }
  std::error_code ec;
  if (cl.config_file.empty() && find_file && std::filesystem::is_regular_file(kConfigFileName, ec))
    cl.config_file = kConfigFileName;
  if (!cl.config_file.empty()) cl.config.read_file(cl.config_file);
  for (const auto& s : sets) {
    const auto eq = s.find('=');
    if (eq == std::string::npos) throw ConfigError("--set needs NAME=VALUE, got '" + s + "'");
    cl.config.set(trim(std::string_view(s).substr(0, eq)), std::string_view(s).substr(eq + 1), "--set");
  }
  if (!threads.empty()) cl.config.set("run.user.threads", threads, "--threads");
  if (quiet) cl.config.set("log.user.quiet", "true", "-q");
  if (const int n = cl.config.of<RunOptions>().threads; n > 0) par::set_num_threads(n);
  return cl;
}

}  // namespace hermes
