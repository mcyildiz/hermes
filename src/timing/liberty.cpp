#include "hermes/timing/liberty.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <filesystem>
#include <map>
#include <stdexcept>
#include <tuple>

#if HERMES_HAVE_ZLIB
#include <zlib.h>
#endif

#include "hermes/io/common.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "timing/file_glob.hpp"

namespace hermes {

namespace {

HERMES_LOG_CHANNEL(log_lib, "sta.liberty");

bool space(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\\' || c == ','; }

std::string_view strip(std::string_view s) {
  while (!s.empty() && (space(s.front()) || s.front() == '"')) s.remove_prefix(1);
  while (!s.empty() && (space(s.back()) || s.back() == '"')) s.remove_suffix(1);
  return s;
}

/// Words between spaces, commas and quotes.
template <class F>
void for_words(std::string_view s, F&& f) {
  std::size_t p = 0;
  const auto sep = [](char c) { return space(c) || c == '"'; };
  while (true) {
    while (p < s.size() && sep(s[p])) ++p;
    if (p >= s.size()) return;
    const std::size_t b = p;
    while (p < s.size() && !sep(s[p])) ++p;
    f(s.substr(b, p - b));
  }
}

/// The statements of a Liberty file, one at a time, without copying text.
class Scanner {
 public:
  Scanner(std::string_view text, const std::string& file) : s_(text), file_(file) {}

  enum class Kind { End, Attribute, Group };
  std::string_view name;
  std::string_view value;  ///< After the colon, or what the parentheses hold.

  /// The next statement of the group; End at its closing brace or the end of the file.
  Kind next() {
    while (true) {
      blank();
      if (p_ < s_.size() && s_[p_] == ';') ++p_;
      else break;
    }
    if (p_ >= s_.size()) return Kind::End;
    if (s_[p_] == '}') {
      ++p_;
      return Kind::End;
    }
    const std::size_t b = p_;
    while (p_ < s_.size() && !space(s_[p_]) && s_[p_] != ':' && s_[p_] != '(' && s_[p_] != ';' && s_[p_] != '{' && s_[p_] != '}') ++p_;
    name = s_.substr(b, p_ - b);
    if (name.empty()) fail("unexpected '" + std::string(1, s_[p_]) + "'");
    blank();
    if (p_ < s_.size() && s_[p_] == ':') {
      const std::size_t v = ++p_;
      bool quote = false;
      while (p_ < s_.size() && (quote || (s_[p_] != ';' && s_[p_] != '\n' && s_[p_] != '}'))) {
        if (s_[p_] == '"') quote = !quote;
        ++p_;
      }
      value = strip(s_.substr(v, p_ - v));
      return Kind::Attribute;
    }
    if (p_ >= s_.size() || s_[p_] != '(') fail("expected ':' or '(' after '" + std::string(name) + "'");
    const std::size_t v = ++p_;
    bool quote = false;
    int depth = 1;
    for (; p_ < s_.size(); ++p_) {
      const char c = s_[p_];
      if (c == '"') quote = !quote;
      else if (!quote && c == '(') ++depth;
      else if (!quote && c == ')' && --depth == 0) break;
    }
    if (p_ >= s_.size()) fail("no closing ')' for '" + std::string(name) + "'");
    value = s_.substr(v, p_ - v);
    ++p_;
    blank();
    if (p_ < s_.size() && s_[p_] == '{') {
      ++p_;
      return Kind::Group;
    }
    return Kind::Attribute;
  }

  /// To the end of the group just entered.
  void skip() {
    int depth = 1;
    while (p_ < s_.size()) {
      const char c = s_[p_++];
      if (c == '"') {
        const std::size_t q = s_.find('"', p_);
        p_ = q == std::string_view::npos ? s_.size() : q + 1;
      } else if (c == '{') {
        ++depth;
      } else if (c == '}') {
        if (--depth == 0) return;
      } else if (c == '/' && p_ < s_.size() && s_[p_] == '*') {
        --p_;
        blank();
      }
    }
    fail("a group is not closed");
  }

  [[noreturn]] void fail(const std::string& what) const {
    const auto line = 1 + std::count(s_.begin(), s_.begin() + static_cast<std::ptrdiff_t>(std::min(p_, s_.size())), '\n');
    throw io::ParseError(file_ + ":" + std::to_string(line) + ": " + what);
  }

 private:
  void blank() {
    while (p_ < s_.size()) {
      if (space(s_[p_])) {
        ++p_;
      } else if (s_[p_] == '/' && p_ + 1 < s_.size() && s_[p_ + 1] == '*') {
        const std::size_t e = s_.find("*/", p_ + 2);
        p_ = e == std::string_view::npos ? s_.size() : e + 2;
      } else if (s_[p_] == '/' && p_ + 1 < s_.size() && s_[p_ + 1] == '/') {
        const std::size_t e = s_.find('\n', p_);
        p_ = e == std::string_view::npos ? s_.size() : e;
      } else {
        return;
      }
    }
  }

  std::string_view s_;
  std::size_t p_ = 0;
  const std::string& file_;
};
using Kind = Scanner::Kind;

enum class Axis : std::uint8_t { None, InputSlew, Load, DataSlew, ClockSlew, Other };

struct Template {
  Axis axis[2] = {Axis::None, Axis::None};
  std::vector<float> index[2];  // as in the file
};

struct RawTable {
  std::vector<float> x, y, v;  // converted; v[ix * ny + iy]
  bool given() const { return !v.empty(); }
};

enum TableKind { kCellRise, kCellFall, kRiseTransition, kFallTransition, kRiseConstraint, kFallConstraint, kNumTables };

struct RawTiming {
  std::string_view type, sense;
  std::string related;
  std::size_t pin = 0;
  RawTable table[kNumTables];
};

/// Turns the `function` of an output into a truth table.
class FunctionReader {
 public:
  FunctionReader(const TimingCell& c, std::string_view text) : cell_(c), text_(text) {}
  void read(TimingCellPin& out) {
    // The inputs first, then the value for every combination of them.
    any_ = 0;
    either();
    skip();
    if (bad_ || p_ != text_.size() || of_.size() > 10) return;
    std::vector<std::uint64_t> bits(std::max<std::size_t>(1, (std::size_t{1} << of_.size()) / 64), 0);
    for (std::uint32_t i = 0; i < 1u << of_.size(); ++i) {
      p_ = 0;
      any_ = i;
      if (either()) bits[i >> 6] |= std::uint64_t{1} << (i & 63);
    }
    out.function_of = of_;
    out.function = std::move(bits);
  }

 private:
  void skip() {
    while (p_ < text_.size() && (text_[p_] == ' ' || text_[p_] == '\t' || text_[p_] == '\\' || text_[p_] == '\n')) ++p_;
  }
  char peek() {
    skip();
    return p_ < text_.size() ? text_[p_] : '\0';
  }
  bool either() {
    bool v = both();
    while (peek() == '+' || peek() == '|') {
      ++p_;
      v = both() || v;
    }
    return v;
  }
  bool both() {
    bool v = differ();
    for (char c = peek(); c != '\0' && c != ')' && c != '+' && c != '|' && !bad_; c = peek()) {
      if (c == '*' || c == '&') ++p_;
      v = differ() && v;
    }
    return v;
  }
  bool differ() {
    bool v = one();
    while (peek() == '^') {
      ++p_;
      v = one() != v;
    }
    return v;
  }
  bool one() {
    const char c = peek();
    bool v = false;
    if (c == '!') {
      ++p_;
      return !one();
    }
    if (c == '(') {
      ++p_;
      v = either();
      if (peek() == ')') ++p_;
      else bad_ = true;
    } else {
      const std::size_t b = p_;
      while (p_ < text_.size() && (std::isalnum(static_cast<unsigned char>(text_[p_])) || text_[p_] == '_' || text_[p_] == '[' || text_[p_] == ']')) ++p_;
      const std::string_view name = text_.substr(b, p_ - b);
      const int pin = cell_.find_pin(name);
      if (name == "0" || name == "1") {
        v = name == "1";
      } else if (pin < 0) {
        bad_ = true;  // state of a flip-flop, or not understood
      } else {
        auto it = std::find(of_.begin(), of_.end(), pin);
        if (it == of_.end()) it = of_.insert(of_.end(), static_cast<std::uint16_t>(pin));
        v = any_ >> (it - of_.begin()) & 1;
      }
    }
    while (peek() == '\'') {
      ++p_;
      v = !v;
    }
    return v;
  }

  const TimingCell& cell_;
  std::string_view text_;
  std::size_t p_ = 0;
  std::uint32_t any_ = 0;
  std::vector<std::uint16_t> of_;
  bool bad_ = false;
};

class Reader {
 public:
  Reader(std::string_view text, const std::string& name) : s_(text, name) { lib_.files.push_back(name); }

  TimingLibrary read() {
    if (s_.next() != Kind::Group || s_.name != "library") s_.fail("expected 'library (...) {'");
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Attribute) {
        library_attribute();
      } else if (s_.name == "lu_table_template") {
        read_template();
      } else if (s_.name == "type") {
        read_type();
      } else if (s_.name == "cell") {
        read_cell();
      } else {
        s_.skip();
      }
    }
    lib_.time_unit_ps = time_;
    lib_.cap_unit_ff = cap_;
    lib_.res_unit_kohm = res_;
    return std::move(lib_);
  }

 private:
  double number(std::string_view t) const {
    double v = 0;
    if (!io::parse_double(strip(t), v)) s_.fail("expected a number, got '" + std::string(t) + "'");
    return v;
  }
  std::vector<float> numbers(std::string_view t) const {
    std::vector<float> v;
    for_words(t, [&](std::string_view w) { v.push_back(static_cast<float>(number(w))); });
    return v;
  }
  /// "1ns" and the like, in the base unit without prefix.
  double unit(std::string_view t) const {
    t = strip(t);
    double v = 1.0;
    const auto [p, ec] = std::from_chars(t.data(), t.data() + t.size(), v);
    if (ec != std::errc()) v = 1.0;
    else t.remove_prefix(static_cast<std::size_t>(p - t.data()));
    return v * prefix(strip(t));
  }
  static double prefix(std::string_view t) {
    if (t.size() < 2) return 1.0;
    switch (t[0]) {
      case 'f': return 1e-15;
      case 'p': return 1e-12;
      case 'n': return 1e-9;
      case 'u': return 1e-6;
      case 'm': return t[1] == 'e' || t[1] == 'E' ? 1.0 : 1e-3;
      case 'k': case 'K': return 1e3;
      case 'M': return 1e6;
      default: return 1.0;
    }
  }

  void library_attribute() {
    const std::string_view n = s_.name;
    if (n == "time_unit") time_ = unit(s_.value) * 1e12;
    else if (n == "pulling_resistance_unit") res_ = unit(s_.value) * 1e-3;
    else if (n == "capacitive_load_unit") {
      double v = 1.0;
      int i = 0;
      for_words(s_.value, [&](std::string_view w) {
        if (i++ == 0) v = number(w);
        else v *= prefix(w == "FF" ? "ff" : w == "PF" ? "pf" : w);
      });
      cap_ = v * 1e15;
    } else if (n == "slew_lower_threshold_pct_rise") lower_ = number(s_.value);
    else if (n == "slew_upper_threshold_pct_rise") upper_ = number(s_.value);
    else if (n == "slew_derate_from_library") derate_ = number(s_.value);
    else if (n == "default_input_pin_cap") default_cap_ = number(s_.value);
    if (upper_ > lower_) slew_ = 80.0 / (upper_ - lower_) * derate_;
  }

  void read_template() {
    const std::string name(strip(s_.value));
    Template t;
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Group) s_.skip();
      else if (s_.name == "variable_1") t.axis[0] = axis(s_.value);
      else if (s_.name == "variable_2") t.axis[1] = axis(s_.value);
      else if (s_.name == "variable_3") t.axis[0] = t.axis[1] = Axis::Other;
      else if (s_.name == "index_1") t.index[0] = numbers(s_.value);
      else if (s_.name == "index_2") t.index[1] = numbers(s_.value);
    }
    templates_[name] = std::move(t);
  }
  static Axis axis(std::string_view n) {
    if (n == "input_net_transition" || n == "input_transition_time") return Axis::InputSlew;
    if (n == "total_output_net_capacitance") return Axis::Load;
    if (n == "constrained_pin_transition") return Axis::DataSlew;
    if (n == "related_pin_transition") return Axis::ClockSlew;
    return Axis::Other;
  }

  void read_type() {
    const std::string name(strip(s_.value));
    int from = 0, to = 0;
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Group) s_.skip();
      else if (s_.name == "bit_from") from = static_cast<int>(number(s_.value));
      else if (s_.name == "bit_to") to = static_cast<int>(number(s_.value));
    }
    types_[name] = {from, to};
  }

  // --- Cells ----------------------------------------------------------------

  void read_cell() {
    cell_ = TimingCell{};
    cell_.name = std::string(strip(s_.value));
    raw_.clear();
    functions_.clear();
    behavior_.clear();
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Attribute) {
        if (s_.name == "dont_use") cell_.dont_use = s_.value == "true";
        if (s_.name == "clock_gating_integrated_cell") behavior_ += "gate " + std::string(s_.value) + ';';
        continue;
      }
      if (s_.name == "pin") {
        std::vector<std::size_t> pins;
        for_words(s_.value, [&](std::string_view w) { pins.push_back(add_pin(w)); });
        read_pin(pins);
      } else if (s_.name == "bus") {
        read_bus();
      } else if (s_.name == "bundle") {
        read_bundle();
      } else {
        if (s_.name == "ff" || s_.name == "ff_bank") cell_.sequential = true;
        if (s_.name == "latch" || s_.name == "latch_bank") cell_.sequential = cell_.latch = true;
        if (cell_.sequential || s_.name == "statetable") read_behavior();
        else s_.skip();
      }
    }
    finish_cell();
  }

  /// A group that says how a register works, as text to compare cells by.
  void read_behavior() {
    std::vector<std::string> v;
    const auto plain = [](std::string_view t) {
      std::string x;
      for (char c : t)
        if (c != ' ' && c != '\t' && c != '\n' && c != '\r' && c != '\\' && c != '"') x += c;
      return x;
    };
    std::string head = std::string(s_.name) + '(' + plain(s_.value) + ')';
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Group) s_.skip();
      else v.push_back(std::string(s_.name) + '=' + plain(s_.value));
    }
    std::sort(v.begin(), v.end());
    behavior_ += head;
    for (const std::string& x : v) behavior_ += x + ',';
    behavior_ += ';';
  }

  std::size_t add_pin(std::string_view name) {
    const int i = cell_.find_pin(name);
    if (i >= 0) return static_cast<std::size_t>(i);
    TimingCellPin p;
    p.name = std::string(name);
    p.cap[0] = p.cap[1] = p.min_cap[0] = p.min_cap[1] = -1.0f;
    cell_.pins.push_back(std::move(p));
    return cell_.pins.size() - 1;
  }

  void read_bus() {
    const std::string name(strip(s_.value));
    std::vector<std::size_t> pins;
    read_pins([&] {
      if (s_.name != "bus_type") return;
      const auto it = types_.find(std::string(s_.value));
      if (it == types_.end()) s_.fail("unknown bus_type '" + std::string(s_.value) + "'");
      const auto [from, to] = it->second;
      for (int b = from;; b += from > to ? -1 : 1) {
        pins.push_back(add_pin(name + "[" + std::to_string(b) + "]"));
        if (b == to) break;
      }
      buses_[name] = pins;
    }, pins);
  }
  void read_bundle() {
    std::vector<std::size_t> pins;
    read_pins([&] {
      if (s_.name == "members") for_words(s_.value, [&](std::string_view w) { pins.push_back(add_pin(w)); });
    }, pins);
  }
  void read_pin(std::vector<std::size_t>& pins) {
    read_pins([] {}, pins);
  }

  /// The body of a pin, bus or bundle group; what it says holds for `pins`.
  template <class F>
  void read_pins(F&& attribute, std::vector<std::size_t>& pins) {
    const auto each = [&](auto&& f) {
      for (std::size_t i : pins) f(cell_.pins[i]);
    };
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Group) {
        if (s_.name == "timing") {
          RawTiming t = read_timing();
          for (std::size_t i : pins) {
            t.pin = i;
            raw_.push_back(t);
          }
        } else if (s_.name == "pin") {
          std::vector<std::size_t> own;
          for_words(s_.value, [&](std::string_view w) { own.push_back(add_pin(w)); });
          read_pin(own);
        } else {
          s_.skip();
        }
        continue;
      }
      attribute();
      const std::string_view n = s_.name;
      if (n == "direction") {
        const std::string_view d = s_.value;
        each([&](TimingCellPin& p) {
          p.input = d == "input" || d == "inout";
          p.output = d == "output" || d == "inout";
        });
      } else if (n == "function") {
        for (std::size_t i : pins) functions_.emplace_back(i, std::string(s_.value));
      } else if (n == "max_capacitance") {
        each([&](TimingCellPin& p) { p.max_cap = static_cast<float>(number(s_.value) * cap_); });
      } else if (n == "clock") {
        each([&](TimingCellPin& p) { p.clock = s_.value == "true"; });
      } else if (n == "capacitance") {
        const float c = static_cast<float>(number(s_.value) * cap_);
        each([&](TimingCellPin& p) {
          for (float& x : p.cap)
            if (x < 0) x = c;
        });
      } else if (n == "rise_capacitance_range" || n == "fall_capacitance_range") {
        const std::vector<float> v = numbers(s_.value);
        if (!v.empty()) each([&](TimingCellPin& p) { p.min_cap[n[0] == 'r'] = static_cast<float>(v[0] * cap_); });
      } else if (n == "rise_capacitance" || n == "fall_capacitance") {
        const float c = static_cast<float>(number(s_.value) * cap_);
        each([&](TimingCellPin& p) { p.cap[n[0] == 'r'] = c; });
      }
    }
  }

  RawTiming read_timing() {
    RawTiming t;
    static constexpr std::pair<std::string_view, TableKind> kNames[] = {
        {"cell_rise", kCellRise},             {"cell_fall", kCellFall},
        {"rise_transition", kRiseTransition}, {"fall_transition", kFallTransition},
        {"rise_constraint", kRiseConstraint}, {"fall_constraint", kFallConstraint}};
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Attribute) {
        if (s_.name == "related_pin") t.related = std::string(s_.value);
        else if (s_.name == "timing_type") t.type = s_.value;
        else if (s_.name == "timing_sense") t.sense = s_.value;
        continue;
      }
      const auto* it = std::find_if(std::begin(kNames), std::end(kNames), [&](const auto& n) { return n.first == s_.name; });
      if (it == std::end(kNames)) s_.skip();
      else t.table[it->second] = read_table(it->second);
    }
    return t;
  }

  RawTable read_table(TableKind kind) {
    const std::string name(strip(s_.value));
    static const Template kScalar;
    const Template* t = &kScalar;
    if (name != "scalar") {
      const auto it = templates_.find(name);
      if (it == templates_.end()) s_.fail("unknown lu_table_template '" + name + "'");
      t = &it->second;
    }
    std::vector<float> index[2] = {t->index[0], t->index[1]}, v;
    for (Kind k; (k = s_.next()) != Kind::End;) {
      if (k == Kind::Group) s_.skip();
      else if (s_.name == "index_1") index[0] = numbers(s_.value);
      else if (s_.name == "index_2") index[1] = numbers(s_.value);
      else if (s_.name == "values") v = numbers(s_.value);
    }
    for (int a = 0; a < 2; ++a) {
      if (t->axis[a] == Axis::None) index[a].clear();
      if (t->axis[a] == Axis::Other) s_.fail("table template '" + name + "' has an axis hermes does not know");
      if (index[a].empty()) index[a].push_back(0.0f);
      for (std::size_t i = 1; i < index[a].size(); ++i)
        if (!(index[a][i] > index[a][i - 1])) s_.fail("the index of a table must increase");
      const double scale = t->axis[a] == Axis::Load ? cap_ : time_ * slew_;
      for (float& x : index[a]) x = static_cast<float>(x * scale);
    }
    if (v.size() != index[0].size() * index[1].size())
      s_.fail("a table has " + std::to_string(v.size()) + " values for " + std::to_string(index[0].size()) + " x " +
              std::to_string(index[1].size()) + " index points");
    const double scale = kind == kRiseTransition || kind == kFallTransition ? time_ * slew_ : time_;
    for (float& x : v) x = static_cast<float>(x * scale);
    // x is the input or data slew, y the load or clock slew.
    const auto first = [](Axis a) { return a == Axis::InputSlew || a == Axis::DataSlew; };
    RawTable r;
    if (first(t->axis[1]) || (t->axis[1] == Axis::None && t->axis[0] != Axis::None && !first(t->axis[0]))) {
      r.v.resize(v.size());
      const std::size_t n0 = index[0].size(), n1 = index[1].size();
      for (std::size_t i = 0; i < n0; ++i)
        for (std::size_t j = 0; j < n1; ++j) r.v[j * n0 + i] = v[i * n1 + j];
      std::swap(index[0], index[1]);
    } else {
      r.v = std::move(v);
    }
    r.x = std::move(index[0]);
    r.y = std::move(index[1]);
    return r;
  }

  // --- From the groups of a cell to its arcs --------------------------------

  std::uint32_t axis_numbers(const std::vector<float>& a) {
    const auto [it, fresh] = axes_.try_emplace(a, static_cast<std::uint32_t>(lib_.numbers.size()));
    if (fresh) lib_.numbers.insert(lib_.numbers.end(), a.begin(), a.end());
    return it->second;
  }

  /// Stores the tables that are the largest (`sign` 1) or smallest (-1) somewhere.
  TableRange store(const std::vector<const RawTable*>& in, int sign) {
    std::vector<char> gone(in.size(), 0);
    const auto covers = [&](const RawTable& a, const RawTable& b) {
      if (a.x != b.x || a.y != b.y) return false;
      for (std::size_t i = 0; i < a.v.size(); ++i)
        if (static_cast<float>(sign) * (a.v[i] - b.v[i]) < 0) return false;
      return true;
    };
    for (std::size_t i = 0; i < in.size(); ++i)
      for (std::size_t j = 0; j < in.size() && !gone[i]; ++j)
        if (i != j && !gone[j] && covers(*in[j], *in[i])) gone[i] = 1;
    TableRange r{static_cast<std::uint32_t>(lib_.tables.size()), 0};
    for (std::size_t i = 0; i < in.size(); ++i) {
      if (gone[i]) continue;
      TimingTable t;
      t.x = axis_numbers(in[i]->x);
      t.y = axis_numbers(in[i]->y);
      t.nx = static_cast<std::uint16_t>(in[i]->x.size());
      t.ny = static_cast<std::uint16_t>(in[i]->y.size());
      const auto [it, fresh] = values_.try_emplace(in[i], static_cast<std::uint32_t>(lib_.numbers.size()));
      if (fresh) lib_.numbers.insert(lib_.numbers.end(), in[i]->v.begin(), in[i]->v.end());
      t.v = it->second;
      lib_.tables.push_back(t);
      ++r.count;
    }
    return r;
  }

  void finish_cell() {
    TimingCell& c = cell_;
    if (c.pins.size() > 0xFFFF) s_.fail("cell '" + c.name + "' has too many pins");
    for (TimingCellPin& p : c.pins)
      for (int e = 0; e < 2; ++e) {
        if (p.cap[e] < 0) p.cap[e] = p.input ? static_cast<float>(default_cap_ * cap_) : 0.0f;
        if (p.min_cap[e] < 0 || p.min_cap[e] > p.cap[e]) p.min_cap[e] = p.cap[e];
      }

    struct ArcTables {
      std::vector<const RawTable*> delay, slew;
    };
    std::map<std::tuple<std::size_t, std::size_t, bool, bool, bool>, ArcTables> arcs;            // to, from, in, out, clocked
    std::map<std::tuple<std::size_t, std::size_t, bool, bool, bool>, std::vector<const RawTable*>> checks;  // data, clock, data edge, clock edge, hold
    for (const RawTiming& t : raw_) {
      std::vector<std::size_t> related;
      for_words(t.related, [&](std::string_view w) {
        if (const int i = c.find_pin(w); i >= 0) related.push_back(static_cast<std::size_t>(i));
        else if (const auto b = buses_.find(std::string(w)); b != buses_.end()) related.insert(related.end(), b->second.begin(), b->second.end());
      });
      const std::string_view ty = t.type;
      const bool setup = ty.starts_with("setup_") || ty.starts_with("recovery_");
      const bool hold = ty.starts_with("hold_") || ty.starts_with("removal_");
      const bool clocked = ty == "rising_edge" || ty == "falling_edge";
      const bool comb = ty.empty() || ty.starts_with("combinational") || ty.starts_with("three_state_enable");
      if (clocked) c.sequential = true;
      for (std::size_t from : related) {
        if (setup || hold) {
          for (int rise = 0; rise < 2; ++rise)
            if (const RawTable& x = t.table[rise ? kRiseConstraint : kFallConstraint]; x.given())
              checks[{t.pin, from, rise != 0, ty.ends_with("rising"), hold}].push_back(&x);
        } else if (clocked || comb) {
          for (int out = 0; out < 2; ++out) {
            if ((out == 1 && ty.ends_with("_fall")) || (out == 0 && ty.ends_with("_rise"))) continue;
            const RawTable& d = t.table[out ? kCellRise : kCellFall];
            const RawTable& s = t.table[out ? kRiseTransition : kFallTransition];
            if (!d.given() || !s.given()) continue;
            for (int in = 0; in < 2; ++in) {
              if (clocked ? in != (ty == "rising_edge") : (t.sense == "positive_unate" && in != out) || (t.sense == "negative_unate" && in == out))
                continue;
              ArcTables& a = arcs[{t.pin, from, in != 0, out != 0, clocked}];
              a.delay.push_back(&d);
              a.slew.push_back(&s);
            }
          }
        }
        // Not used: preset and clear, pulse widths, three_state_disable, non_seq checks.
      }
    }
    for (const auto& [key, a] : arcs) {
      const auto [to, from, in, out, clocked] = key;
      // Data through an open latch: not followed, see graph_sta.hpp.
      if (c.latch && !clocked &&
          std::any_of(checks.begin(), checks.end(), [&](const auto& k) { return std::get<0>(k.first) == from; }))
        continue;
      TimingArc x;
      x.from = static_cast<std::uint16_t>(from);
      x.to = static_cast<std::uint16_t>(to);
      x.in_rise = in;
      x.out_rise = out;
      x.clocked = clocked;
      for (int e = 0; e < 2; ++e) {
        x.delay[e] = store(a.delay, e ? -1 : 1);
        x.slew[e] = store(a.slew, e ? -1 : 1);
      }
      c.arcs.push_back(x);
    }
    for (const auto& [key, tables] : checks) {
      TimingCheck x;
      x.data = static_cast<std::uint16_t>(std::get<0>(key));
      x.clock = static_cast<std::uint16_t>(std::get<1>(key));
      x.data_rise = std::get<2>(key);
      x.clock_rise = std::get<3>(key);
      x.hold = std::get<4>(key);
      x.margin = store(tables, 1);
      c.checks.push_back(x);
    }
    for (const auto& [pin, text] : functions_) FunctionReader(c, text).read(c.pins[pin]);
    if (c.sequential || !behavior_.empty()) {
      std::vector<std::string> out;
      for (const auto& [pin, text] : functions_) {
        std::string t = c.pins[pin].name + '=';
        for (char ch : text)
          if (ch != ' ' && ch != '\t' && ch != '"') t += ch;
        out.push_back(std::move(t));
      }
      std::sort(out.begin(), out.end());
      c.behavior = behavior_;
      for (const std::string& t : out) c.behavior += t + ';';
    }
    values_.clear();
    buses_.clear();
    lib_.cells.push_back(std::move(c));
  }

  Scanner s_;
  TimingLibrary lib_;
  double time_ = 1000.0, cap_ = 1000.0, res_ = 1.0;  // Liberty's defaults: 1 ns, 1 pF, 1 kohm
  double lower_ = 20.0, upper_ = 80.0, derate_ = 1.0, slew_ = 80.0 / 60.0;
  double default_cap_ = 0.0;
  std::map<std::string, Template> templates_;
  std::map<std::string, std::pair<int, int>> types_;
  std::map<std::vector<float>, std::uint32_t> axes_;
  // Of the current cell:
  TimingCell cell_;
  std::vector<RawTiming> raw_;
  std::vector<std::pair<std::size_t, std::string>> functions_;
  std::string behavior_;
  std::map<std::string, std::vector<std::size_t>> buses_;
  std::unordered_map<const RawTable*, std::uint32_t> values_;
};

std::string gunzip(std::string_view in, const std::string& path) {
#if HERMES_HAVE_ZLIB
  z_stream z{};
  if (inflateInit2(&z, 15 + 32) != Z_OK) throw std::runtime_error(path + ": cannot start zlib");
  std::string out;
  out.resize(std::max<std::size_t>(in.size() * 6, 1 << 16));
  z.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(in.data()));
  z.avail_in = static_cast<uInt>(in.size());
  int r = Z_OK;
  while (r == Z_OK) {
    if (z.total_out == out.size()) out.resize(out.size() * 2);
    z.next_out = reinterpret_cast<Bytef*>(out.data() + z.total_out);
    z.avail_out = static_cast<uInt>(out.size() - z.total_out);
    r = inflate(&z, Z_NO_FLUSH);
  }
  const std::size_t n = z.total_out;
  inflateEnd(&z);
  if (r != Z_STREAM_END) throw std::runtime_error(path + ": not a complete gzip file");
  out.resize(n);
  return out;
#else
  (void)in;
  throw std::runtime_error(path + ": this hermes was built without zlib; unpack the file first (gunzip -k)");
#endif
}

}  // namespace

int TimingCell::find_pin(std::string_view pin) const {
  for (std::size_t i = 0; i < pins.size(); ++i)
    if (pins[i].name == pin) return static_cast<int>(i);
  return -1;
}

int TimingLibrary::find(std::string_view cell) const {
  const auto it = index_.find(std::string(cell));
  return it == index_.end() ? -1 : it->second;
}

std::size_t TimingLibrary::memory_bytes() const {
  std::size_t b = numbers.capacity() * sizeof(float) + tables.capacity() * sizeof(TimingTable) + cells.capacity() * sizeof(TimingCell);
  for (const TimingCell& c : cells)
    b += c.pins.capacity() * (sizeof(TimingCellPin) + 32) + c.arcs.capacity() * sizeof(TimingArc) + c.checks.capacity() * sizeof(TimingCheck);
  return b;
}

void TimingLibrary::merge(TimingLibrary&& o) {
  if (files.empty()) {
    time_unit_ps = o.time_unit_ps;
    cap_unit_ff = o.cap_unit_ff;
    res_unit_kohm = o.res_unit_kohm;
  }
  files.insert(files.end(), o.files.begin(), o.files.end());
  const auto n0 = static_cast<std::uint32_t>(numbers.size()), t0 = static_cast<std::uint32_t>(tables.size());
  numbers.insert(numbers.end(), o.numbers.begin(), o.numbers.end());
  for (TimingTable t : o.tables) {
    t.x += n0;
    t.y += n0;
    t.v += n0;
    tables.push_back(t);
  }
  for (TimingCell& c : o.cells) {
    if (!index_.try_emplace(c.name, static_cast<int>(cells.size())).second) {
      HLOG_WARN_ID(log_lib, "STA-0001", "cell {} is in more than one Liberty file: the one in {} is not used", c.name, o.files.front());
      continue;
    }
    for (TimingArc& a : c.arcs)
      for (int e = 0; e < 2; ++e) {
        a.delay[e].first += t0;
        a.slew[e].first += t0;
      }
    for (TimingCheck& k : c.checks) k.margin.first += t0;
    cells.push_back(std::move(c));
  }
}

TimingLibrary read_liberty_text(std::string_view text, const std::string& name) {
  TimingLibrary lib;
  lib.merge(Reader(text, name).read());
  return lib;
}

TimingLibrary read_liberty(const std::string& path) {
  const io::InputFile f(path);
  const std::string_view t = f.text();
  if (t.size() > 2 && t[0] == '\x1f' && t[1] == '\x8b') return read_liberty_text(gunzip(t, path), path);
  return read_liberty_text(t, path);
}

std::shared_ptr<const TimingLibrary> read_liberty_files(const std::vector<std::string>& patterns) {
  const std::vector<std::string> paths = expand_files(patterns);
  std::vector<TimingLibrary> part(paths.size());
  par::parallel_for_each(0, paths.size(), [&](std::size_t i) { part[i] = read_liberty(paths[i]); });
  auto lib = std::make_shared<TimingLibrary>();
  for (TimingLibrary& p : part) lib->merge(std::move(p));
  HLOG_INFO(log_lib, "Liberty: {} cells from {} files, {:.1f} MB", lib->cells.size(), paths.size(),
            static_cast<double>(lib->memory_bytes()) / 1e6);
  return lib;
}

}  // namespace hermes
