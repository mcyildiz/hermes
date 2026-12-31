#include "hermes/io/lefdef.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <array>
#include <unordered_map>
#include <sstream>

#include "hermes/db/design_access.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "lef_cut_rules.hpp"

namespace hermes::io {

namespace {
HERMES_LOG_CHANNEL(lg_lef, "io.lef");
HERMES_LOG_CHANNEL(lg_def, "io.def");
}  // namespace

// ---------------------------------------------------------------------------
// Library containers
// ---------------------------------------------------------------------------

const LefPin* LefMacro::find_pin(std::string_view pin) const {
  const auto it = pin_index_.find(pin);
  return it == pin_index_.end() ? nullptr : &pins_[it->second];
}

void LefMacro::add_pin(LefPin p) {
  const auto it = pin_index_.find(p.name);
  if (it != pin_index_.end()) {
    pins_[it->second] = std::move(p);
    return;
  }
  pin_index_.emplace(p.name, pins_.size());
  pins_.push_back(std::move(p));
}

const LefMacro* LefLibrary::find_macro(std::string_view name) const {
  const auto it = macros_.find(name);
  return it == macros_.end() ? nullptr : &it->second;
}

const LefSite* LefLibrary::find_site(std::string_view name) const {
  const auto it = sites_.find(name);
  return it == sites_.end() ? nullptr : &it->second;
}

LefMacro& LefLibrary::add_macro(LefMacro m) {
  std::string key = m.name;
  return macros_.insert_or_assign(std::move(key), std::move(m)).first->second;
}

void LefLibrary::add_routing_layer(LefLayer l) {
  for (LefLayer& o : routing_layers) {
    if (o.name == l.name) {
      o = std::move(l);
      return;
    }
  }
  add_layer_ref(LayerRef::Kind::Routing, l.name);
  routing_layers.push_back(std::move(l));
}

void LefLibrary::add_cut_layer(LefCutLayer l) {
  for (LefCutLayer& o : cut_layers) {
    if (o.name == l.name) {
      o = std::move(l);
      return;
    }
  }
  add_layer_ref(LayerRef::Kind::Cut, l.name);
  cut_layers.push_back(std::move(l));
}

void LefLibrary::add_layer_ref(LayerRef::Kind kind, const std::string& name) {
  for (const LayerRef& o : layer_order)
    if (o.name == name) return;
  layer_order.push_back({kind, name});
}

void LefLibrary::add_via(LefVia v) {
  const auto [it, fresh] = via_index_.try_emplace(v.name, vias.size());
  if (fresh) vias.push_back(std::move(v));
  else vias[it->second] = std::move(v);
}

const LefVia* LefLibrary::find_via(std::string_view name) const {
  const auto it = via_index_.find(name);
  return it == via_index_.end() ? nullptr : &vias[it->second];
}

void LefLibrary::add_via_rule(LefViaRule r) {
  for (LefViaRule& o : via_rules) {
    if (o.name == r.name) {
      o = std::move(r);
      return;
    }
  }
  via_rules.push_back(std::move(r));
}

void LefLibrary::add_rule(LefRule r) {
  for (LefRule& o : rules) {
    if (o.name == r.name) {
      o = std::move(r);
      return;
    }
  }
  rules.push_back(std::move(r));
}

LefSite& LefLibrary::add_site(LefSite s) {
  std::string key = s.name;
  return sites_.insert_or_assign(std::move(key), std::move(s)).first->second;
}

// Pure rotation/mirror about the origin (no translation). Used for DEF I/O
// pin shapes, which are given relative to the pin's placement point.
static Point orient_about_origin(Point p, Orient o) {
  switch (o) {
    case Orient::N:  return {p.x, p.y};
    case Orient::S:  return {-p.x, -p.y};
    case Orient::W:  return {-p.y, p.x};
    case Orient::E:  return {p.y, -p.x};
    case Orient::FN: return {-p.x, p.y};
    case Orient::FS: return {p.x, -p.y};
    case Orient::FW: return {p.y, p.x};
    case Orient::FE: return {-p.y, -p.x};
  }
  return p;
}

// ---------------------------------------------------------------------------
// Lexer shared by both readers
// ---------------------------------------------------------------------------

namespace {

class Lexer {
 public:
  Lexer(std::string_view text, std::string_view source, std::size_t line0 = 1)
      : text_(text), source_(source), line_(line0), tok_line_(line0) {}

  std::string_view text() const { return text_; }
  /// Byte offset of the next unread character (no token may be pending).
  std::size_t offset() const { return pos_; }
  std::size_t cur_line() const { return line_; }
  void seek(std::size_t pos, std::size_t line) {
    pos_ = pos;
    line_ = tok_line_ = line;
    pending_ = {};
  }

  /// Next token, or an empty view at end of input. Tokens are separated by
  /// whitespace; `#` starts a comment; "..." is one token (quotes kept).
  /// A trailing ';' glued to a word is split off as its own token.
  std::string_view next() {
    if (!pending_.empty()) {
      const std::string_view t = pending_;
      pending_ = {};
      return t;
    }
    skip_space_and_comments();
    if (pos_ >= text_.size()) return {};
    tok_line_ = line_;
    const std::size_t start = pos_;
    if (text_[pos_] == '"') {
      ++pos_;
      while (pos_ < text_.size() && text_[pos_] != '"') {
        if (text_[pos_] == '\n') ++line_;
        ++pos_;
      }
      if (pos_ < text_.size()) ++pos_;
      return text_.substr(start, pos_ - start);
    }
    while (pos_ < text_.size() && !is_space(text_[pos_])) ++pos_;
    std::string_view t = text_.substr(start, pos_ - start);
    if (t.size() > 1 && t.back() == ';') {
      pending_ = t.substr(t.size() - 1);
      t.remove_suffix(1);
    }
    return t;
  }

  std::string_view peek() {
    if (!pending_.empty()) return pending_;
    const std::size_t p = pos_, l = line_, tl = tok_line_;
    const std::string_view t = next();
    // Re-lexing is cheap; restore state but keep any split ';' consistent.
    pos_ = p;
    line_ = l;
    tok_line_ = tl;
    pending_ = {};
    return t;
  }

  std::string_view expect_any(const char* what) {
    const std::string_view t = next();
    if (t.empty()) fail(std::string("unexpected end of file, expected ") + what);
    return t;
  }

  void expect(std::string_view want) {
    const std::string_view t = next();
    if (t != want) {
      fail("expected '" + std::string(want) + "', got '" + std::string(t) + "'");
    }
  }

  double number(const char* what) {
    const std::string_view t = expect_any(what);
    double v = 0.0;
    const auto [p, ec] = std::from_chars(t.data(), t.data() + t.size(), v);
    if (ec != std::errc() || p != t.data() + t.size()) {
      fail(std::string("expected ") + what + ", got '" + std::string(t) + "'");
    }
    return v;
  }

  /// Skip tokens up to and including the next ';'.
  void skip_statement() {
    for (std::string_view t = next(); t != ";"; t = next()) {
      if (t.empty()) fail("unexpected end of file inside a statement");
    }
  }

  /// Skip tokens up to and including `END <name>` (name may be empty: `END`
  /// followed by anything is not enough, so callers pass the block name).
  void skip_block(std::string_view name) {
    for (;;) {
      const std::string_view t = next();
      if (t.empty()) fail("unexpected end of file, missing 'END " + std::string(name) + "'");
      if (t == "END" && peek() == name) {
        next();
        return;
      }
    }
  }

  [[noreturn]] void fail(const std::string& msg) const {
    std::ostringstream os;
    os << source_ << ':' << tok_line_ << ": " << msg;
    throw ParseError(os.str());
  }

  std::size_t line() const { return tok_line_; }
  std::string_view source() const { return source_; }

 private:
  static bool is_space(char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
  }

  void skip_space_and_comments() {
    while (pos_ < text_.size()) {
      const char c = text_[pos_];
      if (c == '\n') {
        ++line_;
        ++pos_;
      } else if (is_space(c)) {
        ++pos_;
      } else if (c == '#') {
        while (pos_ < text_.size() && text_[pos_] != '\n') ++pos_;
      } else {
        break;
      }
    }
  }

  std::string_view text_;
  std::string_view source_;
  std::size_t pos_ = 0;
  std::size_t line_ = 1;
  std::size_t tok_line_ = 1;
  std::string_view pending_;
};

Dbu to_dbu(double v) { return static_cast<Dbu>(std::llround(v)); }

PinDir parse_lef_dir(std::string_view s) {
  if (s == "OUTPUT") return PinDir::Output;
  if (s == "INOUT" || s == "FEEDTHRU") return PinDir::Inout;
  return PinDir::Input;
}

PinUse parse_use(std::string_view s) {
  if (s == "SIGNAL") return PinUse::Signal;
  if (s == "CLOCK") return PinUse::Clock;
  if (s == "POWER") return PinUse::Power;
  if (s == "GROUND") return PinUse::Ground;
  if (s == "ANALOG") return PinUse::Analog;
  return PinUse::Other;
}

}  // namespace

// ---------------------------------------------------------------------------
// LEF
// ---------------------------------------------------------------------------

/// `t` is `word` (upper case), in any spelling: ASAP7 writes "VIA VIA12 Default".
bool same_word(std::string_view t, std::string_view word) {
  return std::equal(t.begin(), t.end(), word.begin(), word.end(),
                    [](char a, char b) { return std::toupper(static_cast<unsigned char>(a)) == b; });
}

/// Adds the bounding box of the points x0 y0 x1 y1 ... to a via.
void add_via_shape(LefVia& v, const std::string& layer, const std::vector<double>& c, const Lexer& lx) {
  if (c.size() < 4 || c.size() % 2) lx.fail("bad shape in via '" + v.name + "'");
  LefVia::Shape s{layer, c[0], c[1], c[0], c[1]};
  for (std::size_t i = 2; i < c.size(); i += 2) {
    s.xlo = std::min(s.xlo, c[i]);
    s.ylo = std::min(s.ylo, c[i + 1]);
    s.xhi = std::max(s.xhi, c[i]);
    s.yhi = std::max(s.yhi, c[i + 1]);
  }
  v.shapes.push_back(std::move(s));
}

/// Cuts a polygon with axis-parallel edges into rectangles, one or more per
/// band between two corner heights: f(xlo, ylo, xhi, yhi). Slanted edges are
/// taken at the middle of a band, so their rectangles are approximate.
template <class T, class F>
void polygon_boxes(const std::vector<T>& c, F&& f) {
  const std::size_t n = c.size() / 2;
  std::vector<T> ys, xs;
  for (std::size_t i = 0; i < n; ++i) ys.push_back(c[2 * i + 1]);
  std::sort(ys.begin(), ys.end());
  ys.erase(std::unique(ys.begin(), ys.end()), ys.end());
  for (std::size_t b = 0; b + 1 < ys.size(); ++b) {
    const double y = 0.5 * (static_cast<double>(ys[b]) + static_cast<double>(ys[b + 1]));
    xs.clear();
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t k = (i + 1) % n;
      const double y0 = static_cast<double>(c[2 * i + 1]), y1 = static_cast<double>(c[2 * k + 1]);
      if ((y0 < y) == (y1 < y)) continue;
      const double x0 = static_cast<double>(c[2 * i]), x1 = static_cast<double>(c[2 * k]);
      xs.push_back(static_cast<T>(x0 + (x1 - x0) * (y - y0) / (y1 - y0)));
    }
    std::sort(xs.begin(), xs.end());
    for (std::size_t i = 0; i + 1 < xs.size(); i += 2) f(xs[i], ys[b], xs[i + 1], ys[b + 1]);
  }
}

/// A via given by the parameters of a VIARULE GENERATE (LEF VIA and DEF VIAS
/// share the keywords): ROWCOL cuts, centered on the origin, and metal that
/// encloses the cut array.
struct GeneratedVia {
  std::string bottom, cut, top;
  double cut_size[2] = {0, 0}, cut_spacing[2] = {0, 0};
  double enclosure[4] = {0, 0, 0, 0}, offset[4] = {0, 0, 0, 0};  // bottom x y, top x y
  double origin[2] = {0, 0};
  double rowcol[2] = {1, 1};
  bool pattern = false;

  /// Reads the values of keyword `t`; false if it is not one of these.
  bool option(Lexer& lx, std::string_view t) {
    const auto read = [&](double* v, int n) {
      for (int i = 0; i < n; ++i) v[i] = lx.number("via parameter");
    };
    if (t == "LAYERS") {
      bottom = std::string(lx.expect_any("layer name"));
      cut = std::string(lx.expect_any("layer name"));
      top = std::string(lx.expect_any("layer name"));
    } else if (t == "CUTSIZE") {
      read(cut_size, 2);
    } else if (t == "CUTSPACING") {
      read(cut_spacing, 2);
    } else if (t == "ENCLOSURE") {
      read(enclosure, 4);
    } else if (t == "ROWCOL") {
      read(rowcol, 2);
    } else if (t == "ORIGIN") {
      read(origin, 2);
    } else if (t == "OFFSET") {
      read(offset, 4);
    } else if (t == "PATTERN") {
      lx.expect_any("cut pattern");
      pattern = true;
    } else {
      return false;
    }
    return true;
  }

  void add_shapes(LefVia& v) const {
    if (bottom.empty()) return;
    v.has_pattern = pattern;
    const double hx = 0.5 * (rowcol[1] * cut_size[0] + (rowcol[1] - 1) * cut_spacing[0]);
    const double hy = 0.5 * (rowcol[0] * cut_size[1] + (rowcol[0] - 1) * cut_spacing[1]);
    const auto add = [&](const std::string& layer, const double* enc, const double* off) {
      const double x = origin[0] + off[0], y = origin[1] + off[1];
      v.shapes.push_back({layer, x - hx - enc[0], y - hy - enc[1], x + hx + enc[0], y + hy + enc[1]});
    };
    add(bottom, enclosure, offset);
    add(top, enclosure + 2, offset + 2);
    for (int j = 0; j < static_cast<int>(rowcol[0]); ++j)
      for (int i = 0; i < static_cast<int>(rowcol[1]); ++i) {
        const double x = origin[0] - hx + i * (cut_size[0] + cut_spacing[0]), y = origin[1] - hy + j * (cut_size[1] + cut_spacing[1]);
        v.shapes.push_back({cut, x, y, x + cut_size[0], y + cut_size[1]});
      }
  }
};

class LefParser {
 public:
  LefParser(std::string_view text, std::string_view source, LefLibrary& lib)
      : lx_(text, source), lib_(lib) {}

  void parse() {
    for (std::string_view t = lx_.next(); !t.empty(); t = lx_.next()) {
      if (t == "END") {
        const std::string_view what = lx_.next();
        if (what == "LIBRARY" || what.empty()) return;
        lx_.fail("unexpected 'END " + std::string(what) + "'");
      } else if (t == "UNITS") {
        parse_units();
      } else if (t == "SITE") {
        parse_site();
      } else if (t == "MACRO") {
        parse_macro();
      } else if (t == "LAYER") {
        parse_layer();
      } else if (t == "NONDEFAULTRULE") {
        parse_rule();
      } else if (same_word(t, "VIA")) {
        parse_via();
      } else if (same_word(t, "VIARULE")) {
        parse_via_rule();
      } else if (t == "MANUFACTURINGGRID") {
        lib_.manufacturing_grid = lx_.number("grid");
        lx_.skip_statement();
      } else if (t == "PROPERTYDEFINITIONS") {
        parse_property_definitions();
      } else if (t == "PROPERTY") {
        parse_properties(nullptr);
      } else if (t == "USEMINSPACING") {
        const bool obs = lx_.expect_any("OBS or PIN") == "OBS";
        const std::string_view on = lx_.expect_any("ON or OFF");
        if (obs) lib_.obs_min_spacing = on != "OFF";
        if (on != ";") lx_.skip_statement();
      } else if (t == "SPACING" || t == "ARRAY" ||
                 t == "IRDROP" || t == "NOISETABLE" || t == "CORRECTIONTABLE" ||
                 t == "MAXVIASTACK" || t == "BEGINEXT") {
        if (t == "MAXVIASTACK") {
          lx_.skip_statement();
        } else if (t == "BEGINEXT") {
          while (lx_.expect_any("ENDEXT") != "ENDEXT") {}
        } else if (t == "ARRAY") {
          const std::string name(lx_.expect_any("name"));
          lx_.skip_block(name);
        } else {
          lx_.skip_block(t);
        }
      } else {
        // VERSION, BUSBITCHARS, DIVIDERCHAR, CLEARANCEMEASURE,
        // NAMESCASESENSITIVE, ...: single statements.
        lx_.skip_statement();
      }
    }
  }

 private:
  // --- LEF 5.8 properties (rules written as quoted strings) ---

  /// Words of a quoted property value; ';' is always a word of its own.
  static std::vector<std::string_view> property_words(std::string_view s) {
    if (!s.empty() && s.front() == '"') s.remove_prefix(1);
    if (!s.empty() && s.back() == '"') s.remove_suffix(1);
    std::vector<std::string_view> w;
    for (std::size_t i = 0; i < s.size();) {
      if (s[i] == ';') {
        w.push_back(s.substr(i++, 1));
      } else if (std::isspace(static_cast<unsigned char>(s[i]))) {
        ++i;
      } else {
        const std::size_t b = i;
        while (i < s.size() && s[i] != ';' && !std::isspace(static_cast<unsigned char>(s[i]))) ++i;
        w.push_back(s.substr(b, i - b));
      }
    }
    return w;
  }

  // PROPERTYDEFINITIONS ... END PROPERTYDEFINITIONS. A library property may
  // carry its value here.
  void parse_property_definitions() {
    std::string_view prev;
    for (;;) {
      const std::string_view t = lx_.expect_any("END PROPERTYDEFINITIONS");
      if (t == "END" && lx_.peek() == "PROPERTYDEFINITIONS") {
        lx_.next();
        return;
      }
      if (t == "LEF58_CELLEDGESPACINGTABLE") prev = t;
      else if (t == ";") prev = {};
      else if (!prev.empty() && t.front() == '"') parse_edge_table(t);
    }
  }

  // PROPERTY name value [name value ...] ;  (`m` = null at library level)
  void parse_properties(LefMacro* m) {
    for (std::string_view name = lx_.expect_any(";"); name != ";"; name = lx_.expect_any(";")) {
      const std::string_view value = lx_.expect_any("property value");
      if (value == ";") return;
      if (m && name == "LEF58_EDGETYPE") parse_edge_types(value, *m);
      if (!m && name == "LEF58_CELLEDGESPACINGTABLE") parse_edge_table(value);
    }
  }

  // CELLEDGESPACINGTABLE [NODEFAULT] {EDGETYPE type1 type2 [EXCEPTABUTTED]
  //   [EXCEPTNONFILLERINBETWEEN] [OPTIONAL] [SOFT] [EXACT] spacing}... ;
  void parse_edge_table(std::string_view value) {
    const auto w = property_words(value);
    lib_.edge_spacings.clear();
    std::size_t i = 0;
    auto bad = [&] { lx_.fail("bad LEF58_CELLEDGESPACINGTABLE near '" + std::string(i < w.size() ? w[i] : "end") + "'"); };
    while (i < w.size()) {
      if (w[i] == "CELLEDGESPACINGTABLE" || w[i] == "NODEFAULT" || w[i] == ";") {
        ++i;
        continue;
      }
      if (w[i] != "EDGETYPE" || i + 3 >= w.size()) bad();
      LefEdgeSpacing e;
      e.a = std::string(w[i + 1]);
      e.b = std::string(w[i + 2]);
      for (i += 3;; ++i) {
        if (i >= w.size()) bad();
        if (w[i] == "EXCEPTABUTTED") e.except_abutted = true;
        else if (w[i] == "EXACT") e.exact = true;
        // Enforced like a plain rule, which is always legal.
        else if (w[i] != "EXCEPTNONFILLERINBETWEEN" && w[i] != "OPTIONAL" && w[i] != "SOFT") break;
      }
      const auto [p, ec] = std::from_chars(w[i].data(), w[i].data() + w[i].size(), e.spacing);
      if (ec != std::errc() || p != w[i].data() + w[i].size() || e.spacing < 0) bad();
      ++i;
      lib_.edge_spacings.push_back(std::move(e));
    }
  }

  // {EDGETYPE {LEFT|RIGHT|TOP|BOTTOM} type [CELLROW n | HALFROW n | RANGE a b] ;}...
  void parse_edge_types(std::string_view value, LefMacro& m) {
    const auto w = property_words(value);
    for (std::size_t i = 0; i < w.size(); ++i) {
      if (w[i] == ";") continue;
      if (w[i] != "EDGETYPE" || i + 2 >= w.size()) lx_.fail("bad LEF58_EDGETYPE of macro '" + m.name + "'");
      if (w[i + 1] == "LEFT") m.left_edge_types.emplace_back(w[i + 2]);
      else if (w[i + 1] == "RIGHT") m.right_edge_types.emplace_back(w[i + 2]);
      else if (w[i + 1] == "TOP" || w[i + 1] == "BOTTOM") {
        if (!warned_vertical_) HLOG_WARN(lg_lef, "LEF58_EDGETYPE TOP/BOTTOM edges are read but not enforced");
        warned_vertical_ = true;
      } else {
        lx_.fail("bad edge '" + std::string(w[i + 1]) + "' in LEF58_EDGETYPE of macro '" + m.name + "'");
      }
      while (i < w.size() && w[i] != ";") ++i;
    }
  }
  bool warned_vertical_ = false;

  void parse_units() {
    for (;;) {
      const std::string_view t = lx_.expect_any("END UNITS");
      if (t == "END") {
        lx_.expect("UNITS");
        return;
      }
      if (t == "DATABASE") {
        lx_.expect("MICRONS");
        lib_.database_microns = lx_.number("DATABASE MICRONS value");
        lx_.expect(";");
      } else if (t != ";") {
        lx_.skip_statement();
      }
    }
  }

  struct EolRule {
    double spacing, below;  // for wires narrower than `below`
    bool parallel;          // only next to a parallel edge
  };

  // "SPACING s ENDOFLINE w ... ; ..." of a LEF58_SPACING property.
  static void parse_eol_property(std::string_view value, std::vector<EolRule>& eol) {
    const auto w = property_words(value);
    const auto num = [](std::string_view s, double& v) {
      const auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
      return ec == std::errc() && p == s.data() + s.size();
    };
    for (std::size_t i = 0; i < w.size(); ++i) {
      EolRule r{0, 0, false};
      const bool ok = w[i] == "SPACING" && i + 3 < w.size() && w[i + 2] == "ENDOFLINE" && num(w[i + 1], r.spacing) && num(w[i + 3], r.below);
      for (; i < w.size() && w[i] != ";"; ++i) r.parallel |= w[i] == "PARALLELEDGE";
      if (ok) eol.push_back(r);
    }
  }

  /// The statements of a property value, each up to its ';'.
  static void property_statements(std::string_view name, std::string_view value, std::vector<LefStatement>& out) {
    LefStatement s{std::string(name), {}};
    for (const std::string_view w : property_words(value)) {
      if (w != ";") {
        s.words.emplace_back(w);
      } else if (!s.words.empty()) {
        out.push_back(s);
        s.words.clear();
      }
    }
    if (!s.words.empty()) out.push_back(std::move(s));
  }

  /// Keyword `first` with the rest of its statement.
  LefStatement statement(std::string_view first) {
    LefStatement s;
    s.words.emplace_back(first);
    for (std::string_view w = lx_.expect_any(";"); w != ";"; w = lx_.expect_any(";")) s.words.emplace_back(w);
    return s;
  }

  // LAYER name ... END name. Keeps TYPE ROUTING layers (direction, pitch,
  // offset, width, spacing, RC); other layer types and statements are skipped.
  void parse_layer() {
    LefLayer l;
    l.name = std::string(lx_.expect_any("layer name"));
    std::string type;
    double per_cut = -1.0;                                   // RESISTANCE of a cut layer
    std::vector<LefStatement> rules;                         // for vias
    double pitch[2] = {0.0, 0.0}, offset[2] = {-1.0, -1.0};  // x, y
    double plain = 0.0, conditional = 0.0;                   // SPACING
    std::vector<std::pair<double, double>> table;            // SPACINGTABLE: wider than, spacing
    std::vector<EolRule> eol;
    auto finish = [&] {
      if (lx_.peek() != ";") lx_.skip_statement(); else lx_.next();
    };
    auto pair = [&](double (&v)[2]) {
      v[0] = v[1] = lx_.number("value");
      if (lx_.peek() != ";") v[1] = lx_.number("value");
      finish();
    };
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END" && lx_.peek() == l.name) {
        lx_.next();
        break;
      }
      if (t == "TYPE") {
        type = std::string(lx_.expect_any("layer type"));
        lx_.skip_statement();
      } else if (type == "CUT" && (t == "WIDTH" || t == "SPACING" || t == "SPACINGTABLE" || t == "ARRAYSPACING" || t == "ENCLOSURE" || t == "PREFERENCLOSURE")) {
        rules.push_back(statement(t));
      } else if (type == "ROUTING" && (t == "MINWIDTH" || t == "MAXWIDTH" || t == "MINIMUMCUT")) {
        rules.push_back(statement(t));
      } else if (t == "DIRECTION") {
        l.horizontal = lx_.expect_any("direction") == "HORIZONTAL";
        lx_.skip_statement();
      } else if (t == "PITCH") {
        pair(pitch);
      } else if (t == "OFFSET") {
        pair(offset);
      } else if (t == "WIDTH") {
        l.width = lx_.number("value");
        finish();
      } else if (t == "SPACING") {
        const double v = lx_.number("spacing");
        double& s = lx_.peek() == ";" ? plain : conditional;  // e.g. ... ENDOFLINE, RANGE
        if (s == 0.0) s = v;
        if (lx_.peek() == "ENDOFLINE") {
          lx_.next();
          const double below = lx_.number("end-of-line width");
          bool parallel = false;
          while (lx_.peek() != ";") parallel |= lx_.expect_any(";") == "PARALLELEDGE";
          eol.push_back({v, below, parallel});
        }
        finish();
      } else if (t == "AREA") {
        l.min_area = lx_.number("area");
        finish();
      } else if (t == "PROPERTY") {
        for (std::string_view name = lx_.expect_any(";"); name != ";"; name = lx_.expect_any(";")) {
          const std::string_view value = lx_.expect_any("property value");
          if (value == ";") break;
          if (type == "CUT" ? name.starts_with("LEF58_") : name == "LEF58_WIDTHTABLE" || name == "LEF58_MINWIDTH" || name == "LEF58_MINIMUMCUT")
            property_statements(name, value, rules);
          if (name == "LEF58_SPACING") parse_eol_property(value, eol);
          if (name == "LEF58_TYPE")
            if (const auto w = property_words(value); w.size() > 1 && w[0] == "TYPE") l.special = std::string(w[1]);
          if (name == "LEF58_BACKSIDE") l.special = "BACKSIDE";
          // A piece against the direction would make a bend with the wire it joins.
          if (name == "LEF58_RIGHTWAYONGRIDONLY" || name == "LEF58_RECTONLY") l.right_way_only = true;
        }
      } else if (t == "SPACINGTABLE") {
        parse_spacing_table(table, l);
      } else if (t == "RESISTANCE" && type == "CUT") {
        per_cut = lx_.number("resistance per cut");
        finish();
      } else if (t == "RESISTANCE" || t == "CAPACITANCE") {
        double& v = t == "RESISTANCE" ? l.res_sq : l.cap_area;
        if (lx_.peek() == "RPERSQ" || lx_.peek() == "CPERSQDIST") {
          lx_.next();
          if (lx_.peek() != "PWL") v = lx_.number("value");
        }
        finish();
      } else if (t == "EDGECAPACITANCE") {
        l.cap_edge = lx_.number("value");
        finish();
      } else if (t != ";") {
        lx_.skip_statement();
      }
    }
    if (type == "MASTERSLICE") lib_.add_layer_ref(LefLibrary::LayerRef::Kind::Master, l.name);
    if (type == "CUT") lib_.add_cut_layer({l.name, per_cut, std::move(rules)});
    if (type != "ROUTING") return;
    l.via_rules = std::move(rules);
    l.pitch = pitch[l.horizontal ? 1 : 0];
    l.offset = offset[l.horizontal ? 1 : 0];
    double from_table = table.empty() ? 0.0 : table.front().second;
    for (const auto& [wider_than, spacing] : table)
      if (l.width > wider_than) from_table = spacing;
    l.spacing = std::max(plain, from_table);
    if (l.spacing == 0.0) l.spacing = conditional;
    double eol_parallel = 0.0;
    for (const EolRule& r : eol)
      if (l.width < r.below) (r.parallel ? eol_parallel : l.eol_spacing) = std::max(r.parallel ? eol_parallel : l.eol_spacing, r.spacing);
    if (l.eol_spacing == 0.0) l.eol_spacing = eol_parallel;
    lib_.add_routing_layer(std::move(l));
  }

  // SPACINGTABLE PARALLELRUNLENGTH ... or TWOWIDTHS ...: per WIDTH row its
  // first spacing (zero run length, or next to the narrowest wire). Other
  // kinds (INFLUENCE) are skipped.
  // PARALLELRUNLENGTH also fills the layer's full table.
  void parse_spacing_table(std::vector<std::pair<double, double>>& rows, LefLayer& l) {
    const std::string_view kind = lx_.expect_any("SPACINGTABLE kind");
    if (kind == ";") return;
    if (kind != "PARALLELRUNLENGTH" && kind != "TWOWIDTHS") {
      lx_.skip_statement();
      return;
    }
    const bool prl = kind == "PARALLELRUNLENGTH";
    if (prl) {
      l.table_widths.clear();
      l.table_lengths.clear();
      l.table_spacing.clear();
      while (lx_.peek() != "WIDTH" && lx_.peek() != ";") l.table_lengths.push_back(lx_.number("run length"));
    }
    for (std::string_view t = lx_.expect_any(";"); t != ";"; t = lx_.expect_any(";")) {
      if (t != "WIDTH") continue;
      const double w = lx_.number("width");
      if (lx_.peek() == "PRL") {
        lx_.next();
        lx_.number("run length");
      }
      const double first = lx_.number("spacing");
      rows.emplace_back(w, first);
      if (!prl) continue;
      l.table_widths.push_back(w);
      l.table_spacing.push_back(first);
      for (std::size_t k = 1; k < l.table_lengths.size(); ++k) l.table_spacing.push_back(lx_.number("spacing"));
    }
  }

  // NONDEFAULTRULE name ... END name. Keeps the width and spacing of each
  // LAYER ... END block; vias, cuts and same-net spacings are skipped.
  void parse_rule() {
    LefRule r;
    r.name = std::string(lx_.expect_any("rule name"));
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END") {
        lx_.expect(r.name);
        break;
      }
      if (t == "LAYER") {
        LefRule::Layer l;
        l.name = std::string(lx_.expect_any("layer name"));
        for (;;) {
          const std::string_view u = lx_.expect_any("END");
          if (u == "END") {
            lx_.expect(l.name);
            break;
          }
          if (u == "WIDTH" || u == "SPACING") {
            (u == "WIDTH" ? l.width : l.spacing) = lx_.number("value");
            lx_.skip_statement();
          } else if (u != ";") {
            lx_.skip_statement();
          }
        }
        r.layers.push_back(std::move(l));
      } else if (t == "VIA") {
        const std::string via(lx_.expect_any("via name"));
        lx_.skip_block(via);
      } else if (t == "SPACING") {
        lx_.skip_block("SPACING");
      } else if (t != ";") {
        lx_.skip_statement();
      }
    }
    lib_.add_rule(std::move(r));
  }

  // VIARULE name GENERATE [DEFAULT] LAYER ... END name. Without GENERATE it
  // only lists vias for crossing wires; that kind is skipped.
  void parse_via_rule() {
    LefViaRule r;
    r.name = std::string(lx_.expect_any("rule name"));
    bool generate = false;
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END") {
        lx_.expect(r.name);
        break;
      }
      const auto read = [&](double* v, int n) {
        for (int i = 0; i < n; ++i) {
          if (lx_.peek() == "BY" || lx_.peek() == "TO") lx_.next();
          v[i] = lx_.number("value");
        }
        lx_.skip_statement();
      };
      if (same_word(t, "GENERATE")) {
        generate = true;
      } else if (same_word(t, "DEFAULT")) {
        r.is_default = true;
      } else if (t == "LAYER") {
        r.layers.emplace_back().name = std::string(lx_.expect_any("layer name"));
        lx_.skip_statement();
      } else if (t == "VIA") {
        lx_.skip_statement();
      } else if (!generate || r.layers.empty()) {
        if (t != ";") lx_.skip_statement();
      } else if (t == "ENCLOSURE") {
        read(r.layers.back().enclosure, 2);
      } else if (t == "WIDTH") {
        read(r.layers.back().width, 2);
      } else if (t == "RECT") {
        r.layers.back().cut = true;
        read(r.layers.back().rect, 4);
      } else if (t == "SPACING") {
        read(r.layers.back().spacing, 2);
      } else if (t != ";") {
        lx_.skip_statement();
      }
    }
    if (generate) lib_.add_via_rule(std::move(r));
  }

  // VIA name [DEFAULT | GENERATED ...] ... END name.
  void parse_via() {
    LefVia v;
    v.name = std::string(lx_.expect_any("via name"));
    GeneratedVia gen;
    std::string layer;
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END") {
        lx_.expect(v.name);
        break;
      }
      if (t == "LAYER") {
        layer = std::string(lx_.expect_any("layer name"));
        lx_.skip_statement();
      } else if (t == "RECT" || t == "POLYGON") {
        if (lx_.peek() == "MASK") {
          lx_.next();
          lx_.next();
        }
        std::vector<double> c;
        while (lx_.peek() != ";") c.push_back(lx_.number("coordinate"));
        lx_.next();
        add_via_shape(v, layer, c, lx_);
      } else if (same_word(t, "DEFAULT")) {
        v.is_default = true;
      } else if (t == "RESISTANCE") {
        v.resistance = lx_.number("resistance");
        lx_.skip_statement();
      } else if (same_word(t, "VIARULE")) {
        v.rule = std::string(lx_.expect_any("rule name"));
        lx_.skip_statement();
      } else if (!gen.option(lx_, t) && t != ";" && !same_word(t, "GENERATED") && !same_word(t, "TOPOFSTACKONLY")) {
        lx_.skip_statement();
      }
    }
    gen.add_shapes(v);
    lib_.add_via(std::move(v));
  }

  void parse_site() {
    LefSite s;
    s.name = std::string(lx_.expect_any("site name"));
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END") {
        lx_.expect(s.name);
        break;
      }
      if (t == "SIZE") {
        s.width = lx_.number("SITE width");
        lx_.expect("BY");
        s.height = lx_.number("SITE height");
        lx_.expect(";");
      } else {
        lx_.skip_statement();
      }
    }
    lib_.add_site(std::move(s));
  }

  void parse_macro() {
    LefMacro m;
    m.name = std::string(lx_.expect_any("macro name"));
    double ox = 0.0, oy = 0.0;
    std::vector<LefPin> pins;
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END") {
        lx_.expect(m.name);
        break;
      }
      if (t == "CLASS") {
        std::string cls;
        for (std::string_view w = lx_.expect_any(";"); w != ";"; w = lx_.expect_any(";")) {
          if (!cls.empty()) cls += ' ';
          cls += w;
        }
        m.cls = std::move(cls);
      } else if (t == "SIZE") {
        m.width = lx_.number("MACRO width");
        lx_.expect("BY");
        m.height = lx_.number("MACRO height");
        lx_.expect(";");
      } else if (t == "ORIGIN") {
        ox = lx_.number("ORIGIN x");
        oy = lx_.number("ORIGIN y");
        lx_.expect(";");
      } else if (t == "PIN") {
        pins.push_back(parse_pin());
      } else if (t == "OBS") {
        parse_shapes(m.obs, [](double, double) {});
      } else if (t == "PROPERTY") {
        parse_properties(&m);
      } else {
        lx_.skip_statement();
      }
    }
    const auto shift = [&](std::vector<LefShape>& v) {
      for (LefShape& s : v)
        for (std::size_t i = 0; i < s.points.size(); ++i) s.points[i] += i % 2 ? oy : ox;
    };
    shift(m.obs);
    // Shapes are in the macro's coordinate system; the macro's lower-left
    // corner sits at -ORIGIN in that system.
    for (LefPin& p : pins) {
      p.x += ox;
      p.y += oy;
      shift(p.shapes);
      for (LefPin::Box& s : p.boxes) s.xlo += ox, s.xhi += ox, s.ylo += oy, s.yhi += oy;
      m.add_pin(std::move(p));
    }
    lib_.add_macro(std::move(m));
  }

  LefPin parse_pin() {
    LefPin p;
    p.name = std::string(lx_.expect_any("pin name"));
    double xlo = std::numeric_limits<double>::max(), ylo = xlo;
    double xhi = std::numeric_limits<double>::lowest(), yhi = xhi;
    auto add_pt = [&](double x, double y) {
      xlo = std::min(xlo, x);
      ylo = std::min(ylo, y);
      xhi = std::max(xhi, x);
      yhi = std::max(yhi, y);
      p.has_shape = true;
    };
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END") {
        lx_.expect(p.name);
        break;
      }
      if (t == "DIRECTION") {
        p.dir = parse_lef_dir(lx_.expect_any("direction"));
        lx_.skip_statement();  // OUTPUT TRISTATE ;
      } else if (t == "USE") {
        p.use = parse_use(lx_.expect_any("use"));
        lx_.skip_statement();
      } else if (t == "PORT") {
        parse_shapes(p.shapes, add_pt);
      } else {
        lx_.skip_statement();
      }
    }
    if (p.has_shape) {
      p.x = 0.5 * (xlo + xhi);
      p.y = 0.5 * (ylo + yhi);
      for (const LefShape& s : p.shapes) {
        const std::vector<double>& v = s.points;
        if (!s.via.empty()) continue;
        if (v.size() == 4)
          p.boxes.push_back({s.layer, std::min(v[0], v[2]), std::min(v[1], v[3]), std::max(v[0], v[2]), std::max(v[1], v[3])});
        else
          polygon_boxes(v, [&](double x0, double y0, double x1, double y1) { p.boxes.push_back({s.layer, x0, y0, x1, y1}); });
      }
    }
    // The boxes say where wires join the pin; the shapes block tracks. Other
    // nets keep clear of a signal pin's metal too, but its own wire takes that
    // track anyway.
    if (p.use != PinUse::Power && p.use != PinUse::Ground) p.shapes = {};
    return p;
  }

  /// Shapes up to END, of an OBS or a PORT: LAYER, WIDTH, RECT, POLYGON, PATH
  /// and VIA, with MASK and ITERATE. `corner(x, y)` gets the points of
  /// rectangles and polygons.
  template <class F>
  void parse_shapes(std::vector<LefShape>& out, F&& corner) {
    LefShape at;         // the layer and its rules
    double width = 0.0;  // WIDTH of the paths; 0 = the layer's
    for (;;) {
      const std::string_view t = lx_.expect_any("END");
      if (t == "END") return;
      if (t == "LAYER") {
        at = {};
        width = 0.0;
        at.layer = std::string(lx_.expect_any("layer name"));
        for (std::string_view w = lx_.expect_any(";"); w != ";"; w = lx_.expect_any(";")) {
          if (w == "SPACING") at.spacing = lx_.number("spacing");
          else if (w == "DESIGNRULEWIDTH") at.design_rule_width = lx_.number("width");
        }
        continue;
      }
      if (t == "WIDTH") {
        width = lx_.number("width");
        lx_.skip_statement();
        continue;
      }
      const bool rect = t == "RECT", polygon = t == "POLYGON", path = t == "PATH", via = t == "VIA";
      if (!rect && !polygon && !path && !via) {
        lx_.skip_statement();  // CLASS ...
        continue;
      }
      const std::string what(t);
      bool iterate = false;
      LefShape s = via ? LefShape{} : at;
      long nx = 1, ny = 1;
      double sx = 0.0, sy = 0.0;
      while (lx_.peek() != ";") {
        const std::string_view w = lx_.peek();
        if (w == "MASK") {
          lx_.next();
          lx_.next();
        } else if (w == "ITERATE") {
          lx_.next();
          iterate = true;
        } else if (w == "DO" && iterate) {
          lx_.next();
          nx = static_cast<long>(lx_.number("DO count"));
          lx_.expect("BY");
          ny = static_cast<long>(lx_.number("BY count"));
          lx_.expect("STEP");
          sx = lx_.number("STEP x");
          sy = lx_.number("STEP y");
          if (nx < 1 || ny < 1 || nx > 100000 || ny > 100000 || nx * ny > 1000000) lx_.fail("bad ITERATE count");
        } else if (via && s.points.size() == 2 && s.via.empty()) {
          s.via = std::string(lx_.next());
        } else {
          s.points.push_back(lx_.number("coordinate"));
        }
      }
      lx_.next();
      const std::size_t n = s.points.size();
      if (n % 2 || n < (via || path ? 2u : 4u) || (via && s.via.empty())) lx_.fail("bad " + what + " coordinates");
      for (long j = 0; j < ny; ++j)
        for (long i = 0; i < nx; ++i) {
          LefShape c = s;
          for (std::size_t k = 0; k < n; ++k) c.points[k] += k % 2 ? static_cast<double>(j) * sy : static_cast<double>(i) * sx;
          if (rect || polygon)
            for (std::size_t k = 0; k < n; k += 2) corner(c.points[k], c.points[k + 1]);
          if (!path) {
            out.push_back(std::move(c));
            continue;
          }
          double w = width;
          for (const LefLayer& l : lib_.routing_layers)
            if (w <= 0.0 && l.name == at.layer) w = l.width;
          // One rectangle per segment (a point: a square), half a width longer at both ends.
          for (std::size_t k = 0; k < std::max<std::size_t>(n - 2, 1); k += 2) {
            const std::size_t e = std::min(k + 2, n - 2);
            LefShape q = at;
            q.points = {std::min(c.points[k], c.points[e]) - w / 2, std::min(c.points[k + 1], c.points[e + 1]) - w / 2,
                        std::max(c.points[k], c.points[e]) + w / 2, std::max(c.points[k + 1], c.points[e + 1]) + w / 2};
            out.push_back(std::move(q));
          }
        }
    }
  }

  Lexer lx_;
  LefLibrary& lib_;
};

void read_lef_string(std::string_view text, LefLibrary& lib, std::string_view source) {
  LefParser(text, source, lib).parse();
}

void read_lef(const std::string& path, LefLibrary& lib) {
  const InputFile f(path);
  read_lef_string(f.text(), lib, path);
  HLOG_INFO(lg_lef, "read LEF {}: library now has {} macros, {} sites", path, lib.num_macros(),
            lib.num_sites());
}

// ---------------------------------------------------------------------------
// DEF
// ---------------------------------------------------------------------------

namespace {

struct CompRec {
  std::string_view name, macro;
  Point loc;
  Orient orient = Orient::N;
  bool placed = false, fixed = false;
  std::size_t line = 0;
};
struct NetRec {
  std::string_view name;
  std::uint32_t first = 0, count = 0;  // global connection numbers
  const struct ConnRec* conns = nullptr;  // this net's connection records
  double weight = 1.0;
  std::string_view rule;  // + NONDEFAULTRULE, empty = default
  bool mustjoin = false;
  std::size_t line = 0;
};
struct ConnRec {
  std::string_view comp, pin;
};

struct IoPin {
  std::string net;
  PinDir dir = PinDir::Inout;   // Net-side direction.
  Point loc;
  bool placed = false;
  bool connected = false;
  struct Shape {
    std::string layer;
    Rect box;
  };
  std::vector<Shape> shapes;    // Where they are in the design.
};

class DefParser {
 public:
  DefParser(std::string_view text, std::string_view source, const LefLibrary& lib,
            DefReadReport& rep, const DefReadOptions& opts)
      : lx_(text, source), lib_(lib), rep_(rep), opts_(opts) {}

  Design parse() {
    for (std::string_view t = lx_.next(); !t.empty(); t = lx_.next()) {
      if (t == "END") {
        const std::string_view what = lx_.next();
        if (what == "DESIGN" || what.empty()) break;
        lx_.fail("unexpected 'END " + std::string(what) + "'");
      } else if (t == "DESIGN") {
        rep_.design_name = std::string(lx_.expect_any("design name"));
        lx_.expect(";");
        if (!comps_.empty() || !nets_.empty() || !io_pins_.empty()) {
          lx_.fail("DESIGN must come before COMPONENTS, PINS and NETS");
        }
        design_ = Design(rep_.design_name);
      } else if (t == "UNITS") {
        lx_.expect("DISTANCE");
        lx_.expect("MICRONS");
        dbu_ = lx_.number("DISTANCE MICRONS value");
        lx_.expect(";");
      } else if (t == "DIEAREA") {
        parse_diearea();
      } else if (t == "ROW") {
        parse_row();
      } else if (t == "TRACKS") {
        parse_tracks();
      } else if (t == "COMPONENTS") {
        parse_components();
      } else if (t == "PINS") {
        parse_pins();
      } else if (t == "NETS") {
        parse_nets();
      } else if (t == "NONDEFAULTRULES") {
        parse_rules();
      } else if (t == "VIAS") {
        parse_vias();
      } else if (t == "SPECIALNETS") {
        parse_special_nets();
      } else if (t == "BLOCKAGES") {
        parse_blockages();
      } else if (t == "REGIONS" || t == "GROUPS" || t == "FILLS" ||
                 t == "SCANCHAINS" || t == "PINPROPERTIES" ||
                 t == "PROPERTYDEFINITIONS" || t == "STYLES" || t == "SLOTS" ||
                 t == "COMPONENTMASKSHIFT" || t == "BEGINEXT") {
        if (t == "BEGINEXT") {
          while (lx_.expect_any("ENDEXT") != "ENDEXT") {}
        } else if (t == "COMPONENTMASKSHIFT") {
          lx_.skip_statement();
        } else {
          lx_.skip_block(t);
        }
      } else {
        // VERSION, DIVIDERCHAR, BUSBITCHARS, TECHNOLOGY, GCELLGRID,
        // HISTORY, ...
        lx_.skip_statement();
      }
    }
    return finish();
  }

 private:
  // Every warning goes to the log (channel io.def, id DEF-xxxx, so it can be
  // switched off or capped) and, up to max_warnings, into the report.
#define HERMES_DEF_WARN(id, ...)                                         \
  do {                                                                   \
    static constinit ::hermes::log::detail::MessageSite def_site_{id};   \
    warn(def_site_, __VA_ARGS__);                                        \
  } while (0)

#define HERMES_DEF_WARN_AT(id, line, ...)                                \
  do {                                                                   \
    static constinit ::hermes::log::detail::MessageSite def_site_{id};   \
    warn(def_site_, line, __VA_ARGS__);                                  \
  } while (0)

  void warn(log::detail::MessageSite& site, const std::string& msg) { warn(site, lx_.line(), msg); }
  void warn(log::detail::MessageSite& site, std::size_t line, const std::string& msg) {
    ++rep_.num_warnings;
    const bool keep = rep_.warnings.size() < opts_.max_warnings;
    if (!keep && !log_def().enabled(log::Level::Warn)) return;
    std::string text = std::string(lx_.source()) + ':' + std::to_string(line) + ": " + msg;
    log::write(log_def(), log::Level::Warn, text, site.get());
    if (keep) rep_.warnings.push_back(std::move(text));
  }
  static const log::Channel& log_def() { return lg_def; }

  void require_units() {
    if (dbu_ <= 0.0) lx_.fail("UNITS DISTANCE MICRONS must come before geometry");
  }

  Dbu um(double microns) const { return to_dbu(microns * dbu_); }

  // "( x y )" with '*' meaning "same as the previous point".
  Point point(Point prev = {}) {
    lx_.expect("(");
    Point p = prev;
    std::string_view t = lx_.peek();
    if (t == "*") lx_.next(); else p.x = to_dbu(lx_.number("x"));
    t = lx_.peek();
    if (t == "*") lx_.next(); else p.y = to_dbu(lx_.number("y"));
    // Optional extension value (e.g. in paths) before ')'.
    while (lx_.peek() != ")") lx_.number("point value");
    lx_.next();
    return p;
  }

  Orient orient() {
    const std::string_view t = lx_.expect_any("orientation");
    Orient o = Orient::N;
    if (!parse_orient(t, o)) lx_.fail("bad orientation '" + std::string(t) + "'");
    return o;
  }

  void parse_diearea() {
    Rect r{std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::max(),
           std::numeric_limits<Dbu>::min(), std::numeric_limits<Dbu>::min()};
    Point prev;
    int n = 0;
    while (lx_.peek() == "(") {
      prev = point(prev);
      r.xlo = std::min(r.xlo, prev.x);
      r.ylo = std::min(r.ylo, prev.y);
      r.xhi = std::max(r.xhi, prev.x);
      r.yhi = std::max(r.yhi, prev.y);
      ++n;
    }
    lx_.expect(";");
    if (n < 2) lx_.fail("DIEAREA needs at least two points");
    die_ = r;
    have_die_ = true;
  }

  void parse_row() {
    require_units();
    lx_.expect_any("row name");
    const std::string site(lx_.expect_any("site name"));
    const Dbu x = to_dbu(lx_.number("row x"));
    const Dbu y = to_dbu(lx_.number("row y"));
    const Orient o = orient();
    long nx = 1, ny = 1;
    Dbu sx = 0, sy = 0;
    if (lx_.peek() == "DO") {
      lx_.next();
      nx = static_cast<long>(lx_.number("DO count"));
      lx_.expect("BY");
      ny = static_cast<long>(lx_.number("BY count"));
      if (lx_.peek() == "STEP") {
        lx_.next();
        sx = to_dbu(lx_.number("STEP x"));
        sy = to_dbu(lx_.number("STEP y"));
      }
    }
    lx_.skip_statement();  // [+ PROPERTY ...] ;
    ++rep_.num_rows;
    const LefSite* s = lib_.find_site(site);
    if (!s) {
      HERMES_DEF_WARN("DEF-0001", "ROW uses unknown site '" + site + "'");
      return;
    }
    const Dbu sw = um(s->width), sh = um(s->height);
    ++site_count_[{sw, sh}];
    Row r;
    r.site_width = sw;
    r.site_height = sh;
    r.site_step = sx > 0 ? sx : sw;
    r.num_sites = static_cast<std::int32_t>(std::max(1L, nx));
    r.orient = o;
    for (long j = 0; j < std::max(1L, ny); ++j) {
      r.origin = {x, y + j * (sy > 0 ? sy : sh)};
      rows_.push_back(r);
      row_sites_.push_back(site);
    }
  }

  // BLOCKAGES n ; {- LAYER name [+ option]... {RECT pt pt | POLYGON pt...}... ;
  //   | - PLACEMENT [+ SOFT | + PARTIAL density] [+ PUSHDOWN] [+ COMPONENT name]
  //     {RECT pt pt}... ;}... END BLOCKAGES. Keeps where signal wires may not
  // go and the soft and hard placement blockages; counts the rest for a warning.
  void parse_blockages() {
    section_count();
    for (;;) {
      const std::string_view t = lx_.expect_any("END BLOCKAGES");
      if (t == "END" && lx_.peek() == "BLOCKAGES") {
        lx_.next();
        return;
      }
      if (t != "-") continue;
      if (lx_.expect_any("LAYER or PLACEMENT") != "LAYER") {
        parse_placement_blockage();
        continue;
      }
      const std::string layer(lx_.expect_any("layer name"));
      bool wires = true;
      WireBlockage b;
      for (std::string_view u = lx_.expect_any(";"); u != ";"; u = lx_.expect_any(";")) {
        if (u == "FILLS" || u == "SLOTS") {
          wires = false;
          ++unhandled_blockages_["LAYER + " + std::string(u)];
        } else if (u == "COMPONENT") {
          b.component = std::string(lx_.expect_any("component name"));
        } else if (u == "SPACING") {
          b.spacing = to_dbu(lx_.number("spacing"));
        } else if (u == "DESIGNRULEWIDTH") {
          b.rule_width = to_dbu(lx_.number("width"));
        } else if (u == "RECT") {
          const Point p = point({}), q = point(p);
          b.rects.push_back({std::min(p.x, q.x), std::min(p.y, q.y), std::max(p.x, q.x), std::max(p.y, q.y)});
        } else if (u == "POLYGON") {
          std::vector<Point> c;
          while (lx_.peek() == "(") c.push_back(point(c.empty() ? Point{} : c.back()));
          if (!c.empty()) polygon_rects(c, b.rects);
        }
      }
      if (wires) wire_blockages_[layer].push_back(std::move(b));
    }
  }

  void parse_placement_blockage() {
    PlacementBlockage b;
    bool soft = false, partial = false;
    for (std::string_view u = lx_.expect_any(";"); u != ";"; u = lx_.expect_any(";")) {
      if (u == "SOFT") soft = true;
      else if (u == "PARTIAL") partial = true;
      else if (u == "COMPONENT") b.component = std::string(lx_.expect_any("component name"));
      else if (u == "RECT") {
        const Point p = point({}), q = point(p);
        b.rects.push_back({std::min(p.x, q.x), std::min(p.y, q.y), std::max(p.x, q.x), std::max(p.y, q.y)});
      }
    }
    b.soft = soft;
    if (partial) ++unhandled_blockages_["PLACEMENT + PARTIAL"];
    else placement_blockages_.push_back(std::move(b));
  }

  /// Placement blockages into the design, and one warning for all
  /// blockages that are not used.
  void finish_blockages() {
    std::vector<Rect> soft, hard;
    for (const PlacementBlockage& b : placement_blockages_) {
      // One that belongs to a component moves with it.
      if (!b.component.empty()) {
        const Id c = design_.find_cell(b.component);
        if (c == kInvalidId || !design_.cells()[static_cast<std::size_t>(c)].fixed) {
          ++unhandled_blockages_[std::string(b.soft ? "PLACEMENT + SOFT" : "PLACEMENT") + " of a component that is not fixed"];
          continue;
        }
      }
      auto& to = b.soft ? soft : hard;
      to.insert(to.end(), b.rects.begin(), b.rects.end());
    }
    if (!soft.empty()) design_.set_soft_blockages(std::move(soft));
    if (!hard.empty()) design_.set_hard_blockages(std::move(hard));
    for (const auto& [layer, q] : wire_blockages_)
      if (!q.empty() && std::none_of(lib_.routing_layers.begin(), lib_.routing_layers.end(), [&](const LefLayer& l) { return l.name == layer; }))
        unhandled_blockages_["LAYER " + layer + " (no routing layer)"] += q.size();
    if (unhandled_blockages_.empty()) return;
    std::string list;
    for (const auto& [kind, n] : unhandled_blockages_) list += (list.empty() ? "" : ", ") + std::to_string(n) + " " + kind;
    HERMES_DEF_WARN("DEF-0017", "BLOCKAGES not used by hermes, cells and wires can end up there: " + list);
  }

  // TRACKS X|Y start DO count STEP step [MASK n [SAMEMASK]] [LAYER name ...] ;
  // X: vertical lines at x positions. No LAYER = every layer.
  void parse_tracks() {
    DefTracks t;
    t.grid.dir = lx_.expect_any("X or Y") == "X" ? LayerDir::Vertical : LayerDir::Horizontal;
    t.grid.start = to_dbu(lx_.number("start"));
    lx_.expect("DO");
    t.grid.count = std::max(0L, static_cast<long>(lx_.number("count")));
    lx_.expect("STEP");
    t.grid.step = to_dbu(lx_.number("step"));
    bool names = false;
    for (std::string_view u = lx_.expect_any(";"); u != ";"; u = lx_.expect_any(";")) {
      if (names) t.layers.emplace_back(u);
      else if (u == "LAYER") names = true;
    }
    if (t.grid.count > 0 && t.grid.step > 0) def_tracks_.push_back(std::move(t));
  }

  // Reads "COUNT ;" after a section keyword; returns the declared count.
  long section_count() {
    const double n = lx_.number("count");
    lx_.expect(";");
    return static_cast<long>(n);
  }

  // Declared section counts are only hints: clamp so a bogus count cannot
  // trigger a huge allocation.
  static std::size_t reserve_hint(long n) {
    constexpr long kMax = 1L << 24;
    return static_cast<std::size_t>(std::clamp(n, 0L, kMax));
  }

  // --- COMPONENTS and NETS: parsed in parallel chunks ----------------------
  //
  // The section body is cut at lines starting with '-' (one record each),
  // every chunk is tokenized by its own Lexer into plain records, and
  // finish() builds the Design from the records in bulk.

  /// Position of `END <name>` after `from` (parallel search over blocks;
  /// the first match wins, so the result does not depend on threads).
  std::size_t find_section_end(std::string_view name, std::size_t from) const {
    const std::string_view text = lx_.text();
    const std::string pat = "END " + std::string(name);
    auto valid = [&](std::size_t p) {
      const std::size_t e = p + pat.size();
      return (p == 0 || Tokens::is_space(text[p - 1])) && (e == text.size() || Tokens::is_space(text[e]));
    };
    constexpr std::size_t kBlock = std::size_t{1} << 22;
    const std::size_t n = text.size() - from;
    const std::size_t nb = n / kBlock + 1;
    std::atomic<std::size_t> best{std::string_view::npos};
    par::parallel_for_each(0, nb, [&](std::size_t blk) {
      const std::size_t lo = from + blk * kBlock;
      if (lo >= best.load(std::memory_order_relaxed)) return;  // An earlier block already matched.
      const std::size_t hi = std::min(text.size(), lo + kBlock + pat.size());
      const std::string_view w = text.substr(lo, hi - lo);
      for (std::size_t q = w.find(pat); q != std::string_view::npos; q = w.find(pat, q + 1)) {
        if (!valid(lo + q)) continue;
        std::size_t cur = best.load();
        while (lo + q < cur && !best.compare_exchange_weak(cur, lo + q)) {}
        return;
      }
    });
    if (best.load() != std::string_view::npos) return best.load();
    // Unusual spacing ("END\n  COMPONENTS"): token scan.
    for (std::size_t p = text.find("END", from); p != std::string_view::npos; p = text.find("END", p + 3)) {
      if (p > 0 && !Tokens::is_space(text[p - 1])) continue;
      std::size_t q = p + 3;
      if (q >= text.size() || !Tokens::is_space(text[q])) continue;
      while (q < text.size() && Tokens::is_space(text[q])) ++q;
      if (text.compare(q, name.size(), name) == 0 &&
          (q + name.size() == text.size() || Tokens::is_space(text[q + name.size()]))) {
        return p;
      }
    }
    lx_.fail("missing 'END " + std::string(name) + "'");
  }

  static bool starts_record(std::string_view line) {
    std::size_t s = 0;
    while (s < line.size() && Tokens::is_space(line[s])) ++s;
    return s + 1 < line.size() && line[s] == '-' && Tokens::is_space(line[s + 1]);
  }

  /// Parses the body of section `name` (from the lexer position to
  /// `END <name>`) in parallel chunks cut at '-' lines:
  /// parse_chunk(lexer, out) fills one Out per chunk. Leaves the lexer
  /// after `END <name>`. Outputs are in file order.
  template <class Out, class F>
  std::vector<Out> parse_section(std::string_view name, F&& parse_chunk,
                                 bool (*is_start)(std::string_view) = &starts_record) {
    const std::size_t b = lx_.offset(), line0 = lx_.cur_line();
    const std::size_t e = find_section_end(name, b);
    const std::string_view body = lx_.text().substr(b, e - b);
    const std::size_t parts = std::min<std::size_t>(body.size() / (1 << 18) + 1,
                                                    static_cast<std::size_t>(par::num_threads()) * 4);
    const auto cuts = split_lines(body, parts, 1 << 18, is_start);
    const std::size_t n = cuts.size() - 1;
    std::vector<std::size_t> nl(n + 1, 0);
    par::parallel_for_each(0, n, [&](std::size_t i) {
      nl[i + 1] = static_cast<std::size_t>(std::count(body.data() + cuts[i], body.data() + cuts[i + 1], '\n'));
    });
    std::vector<std::size_t> line(n + 1, line0);
    for (std::size_t i = 1; i <= n; ++i) line[i] = line[i - 1] + nl[i];
    std::vector<Out> outs(n);
    par::parallel_for_each(0, n, [&](std::size_t i) {
      Lexer lx(body.substr(cuts[i], cuts[i + 1] - cuts[i]), lx_.source(), line[i]);
      parse_chunk(lx, outs[i]);
    });
    lx_.seek(e, line[n]);
    lx_.expect("END");
    lx_.expect(name);
    return outs;
  }

  /// Appends the per-chunk vectors to `dst` (parallel copy).
  template <class T, class Get>
  static void append_parts(std::vector<T>& dst, std::size_t n, Get get) {
    std::vector<std::size_t> off(n + 1, dst.size());
    for (std::size_t i = 0; i < n; ++i) off[i + 1] = off[i] + get(i).size();
    dst.resize(off[n]);
    par::parallel_for_each(0, n, [&](std::size_t i) {
      auto& v = get(i);
      std::move(v.begin(), v.end(), dst.begin() + static_cast<std::ptrdiff_t>(off[i]));
      std::remove_reference_t<decltype(v)>().swap(v);
    });
  }

  void parse_components() {
    require_units();
    section_count();
    PhaseTimer pt(lg_def, std::string(lx_.source()) + " COMPONENTS");
    auto chunks = parse_section<std::vector<CompRec>>("COMPONENTS", [](Lexer& lx, std::vector<CompRec>& out) {
      out.reserve(lx.text().size() / 64);
      for (std::string_view t = lx.next(); !t.empty(); t = lx.next()) {
        if (t != "-") lx.fail("expected '-' to start a component, got '" + std::string(t) + "'");
        out.push_back(parse_component(lx));
      }
    });
    pt.lap("parse");
    append_parts(comps_, chunks.size(), [&](std::size_t i) -> std::vector<CompRec>& { return chunks[i]; });
    pt.lap("concat");
  }

  static Point def_point(Lexer& lx, Point prev = {}) {
    lx.expect("(");
    Point p = prev;
    std::string_view t = lx.peek();
    if (t == "*") lx.next(); else p.x = to_dbu(lx.number("x"));
    t = lx.peek();
    if (t == "*") lx.next(); else p.y = to_dbu(lx.number("y"));
    while (lx.peek() != ")") lx.number("point value");
    lx.next();
    return p;
  }

  static Orient def_orient(Lexer& lx) {
    const std::string_view t = lx.expect_any("orientation");
    Orient o = Orient::N;
    if (!parse_orient(t, o)) lx.fail("bad orientation '" + std::string(t) + "'");
    return o;
  }

  static CompRec parse_component(Lexer& lx) {
    CompRec r;
    r.name = lx.expect_any("component name");
    r.line = lx.line();
    r.macro = lx.expect_any("macro name");
    for (std::string_view t = lx.expect_any(";"); t != ";";) {
      if (t != "+") {
        t = lx.expect_any(";");
        continue;
      }
      const std::string_view kw = lx.expect_any("component option");
      if (kw == "PLACED" || kw == "FIXED" || kw == "COVER") {
        r.loc = def_point(lx);
        r.orient = def_orient(lx);
        r.placed = true;
        r.fixed = kw != "PLACED";
      } else if (kw == "UNPLACED") {
        r.placed = false;
      }
      // Skip the rest of this option (SOURCE, WEIGHT, REGION, PROPERTY, HALO, ...).
      t = lx.expect_any(";");
      while (t != "+" && t != ";") t = lx.expect_any(";");
    }
    return r;
  }

  void parse_pins() {
    require_units();
    section_count();
    for (;;) {
      const std::string_view t = lx_.expect_any("END PINS");
      if (t == "END") {
        lx_.expect("PINS");
        return;
      }
      if (t != "-") lx_.fail("expected '-' to start a pin, got '" + std::string(t) + "'");
      parse_io_pin();
    }
  }

  void parse_io_pin() {
    std::string name(lx_.expect_any("pin name"));
    IoPin io;
    bool have_shape = false;
    Point shape_center;
    Point place;
    Orient o = Orient::N;
    std::vector<IoPin::Shape> port;  // of the current port, before placement
    auto end_port = [&] {
      for (IoPin::Shape& s : port) {
        const Point a = place + orient_about_origin({s.box.xlo, s.box.ylo}, o), b = place + orient_about_origin({s.box.xhi, s.box.yhi}, o);
        io.shapes.push_back({std::move(s.layer), {std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)}});
      }
      port.clear();
    };
    for (std::string_view t = lx_.expect_any(";"); t != ";";) {
      if (t != "+") {
        t = lx_.expect_any(";");
        continue;
      }
      const std::string_view kw = lx_.expect_any("pin option");
      if (kw == "NET") {
        io.net = std::string(lx_.expect_any("net name"));
      } else if (kw == "DIRECTION") {
        const std::string_view d = lx_.expect_any("direction");
        // Net-side view: a chip input drives the net.
        io.dir = d == "INPUT" ? PinDir::Output : d == "OUTPUT" ? PinDir::Input : PinDir::Inout;
      } else if (kw == "PORT") {
        if (io.placed) end_port();
        port.clear();
      } else if (kw == "LAYER" || kw == "POLYGON") {
        const std::string layer(lx_.expect_any("layer name"));
        while (lx_.peek() != "(") {
          lx_.next();  // MASK n | SPACING d | DESIGNRULEWIDTH d
          lx_.next();
        }
        if (kw == "POLYGON") {
          std::vector<Dbu> c;
          Point a{};
          while (lx_.peek() == "(") {
            a = point(a);
            c.push_back(a.x);
            c.push_back(a.y);
          }
          polygon_boxes(c, [&](Dbu x0, Dbu y0, Dbu x1, Dbu y1) { port.push_back({layer, {x0, y0, x1, y1}}); });
        } else {
          const Point a = point();
          const Point b = point(a);
          if (!have_shape) shape_center = {(a.x + b.x) / 2, (a.y + b.y) / 2};
          have_shape = true;
          port.push_back({layer, {std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)}});
        }
      } else if (kw == "PLACED" || kw == "FIXED" || kw == "COVER") {
        place = point();
        o = orient();
        io.placed = true;
      }
      t = lx_.expect_any(";");
      while (t != "+" && t != ";") t = lx_.expect_any(";");
    }
    if (io.placed) {
      end_port();
      io.loc = place + (have_shape ? orient_about_origin(shape_center, o) : Point{});
    } else {
      HERMES_DEF_WARN("DEF-0003", "I/O pin '" + name + "' is not placed; using (0, 0)");
    }
    ++rep_.num_io_pins;
    io_pins_.insert_or_assign(std::move(name), std::move(io));
  }

  // NONDEFAULTRULES n ; - name + LAYER l WIDTH w [SPACING s] ... ;
  void parse_rules() {
    section_count();
    for (;;) {
      const std::string_view t = lx_.expect_any("END NONDEFAULTRULES");
      if (t == "END") {
        lx_.expect("NONDEFAULTRULES");
        return;
      }
      if (t != "-") lx_.fail("expected '-' to start a rule, got '" + std::string(t) + "'");
      DefRule r;
      r.name = std::string(lx_.expect_any("rule name"));
      for (std::string_view u = lx_.expect_any(";"); u != ";"; u = lx_.expect_any(";")) {
        if (u == "LAYER") {
          r.layers.push_back({std::string(lx_.expect_any("layer name")), 0, 0});
        } else if ((u == "WIDTH" || u == "SPACING") && !r.layers.empty()) {
          (u == "WIDTH" ? r.layers.back().width : r.layers.back().spacing) = to_dbu(lx_.number("value"));
        } else if (u == "VIA" || u == "VIARULE") {
          lx_.expect_any("via name");
        }
      }
      def_rules_.push_back(std::move(r));
    }
  }

  /// The design's rules: the LEF's, then the DEF's (a DEF rule replaces a
  /// LEF rule of the same name). Fills rule_ids_ for the nets.
  void build_rules() {
    rule_ids_.clear();
    std::vector<RouteRule> rules;
    auto layer_index = [&](const std::string& name) {
      for (std::size_t i = 0; i < lib_.routing_layers.size(); ++i)
        if (lib_.routing_layers[i].name == name) return static_cast<int>(i);
      return -1;  // cut layer, or not in the LEF
    };
    auto add = [&](const std::string& name, bool from_lef, const auto& layers, auto to_len) {
      const auto [it, fresh] = rule_ids_.try_emplace(name, static_cast<Id>(rules.size()));
      if (fresh) rules.emplace_back();
      RouteRule r;
      r.name = name;
      r.from_lef = from_lef;
      r.width.assign(lib_.routing_layers.size(), 0);
      r.spacing.assign(lib_.routing_layers.size(), 0);
      for (const auto& l : layers) {
        const int i = layer_index(l.name);
        if (i < 0) continue;
        r.width[static_cast<std::size_t>(i)] = to_len(l.width);
        r.spacing[static_cast<std::size_t>(i)] = to_len(l.spacing);
      }
      rules[static_cast<std::size_t>(it->second)] = std::move(r);
    };
    if (dbu_ > 0.0)
      for (const LefRule& r : lib_.rules) add(r.name, true, r.layers, [&](double v) { return um(v); });
    for (const DefRule& r : def_rules_) add(r.name, false, r.layers, [](Dbu v) { return v; });
    if (!rules.empty()) design_.set_route_rules(std::move(rules));
  }

  /// Cell edge spacing: groups the edges by their set of types (class 0 =
  /// none) and gives each pair of classes its strictest rule.
  void build_edge_rules() {
    if (lib_.edge_spacings.empty() || dbu_ <= 0.0) return;
    CellEdgeRules e;
    std::vector<std::vector<std::string>> classes{{"DEFAULT"}};
    auto class_of = [&](std::vector<std::string> types) -> std::int32_t {
      if (types.empty()) return 0;
      std::sort(types.begin(), types.end());
      types.erase(std::unique(types.begin(), types.end()), types.end());
      const std::ptrdiff_t k = std::find(classes.begin(), classes.end(), types) - classes.begin();
      if (k == std::ssize(classes)) classes.push_back(std::move(types));
      return static_cast<std::int32_t>(k);
    };
    const NameTable& masters = design_.master_names();
    for (Id k = 0; k < static_cast<Id>(masters.size()); ++k) {
      const LefMacro* m = lib_.find_macro(masters.name(k));
      const std::int32_t l = m ? class_of(m->left_edge_types) : 0;
      const std::int32_t r = m ? class_of(m->right_edge_types) : 0;
      e.left.push_back(l);
      e.right.push_back(r);
    }
    const std::size_t n = classes.size();
    e.num_classes = static_cast<std::int32_t>(n);
    e.gaps.resize(n * n);
    auto has = [&](std::size_t c, const std::string& t) {
      return std::binary_search(classes[c].begin(), classes[c].end(), t);
    };
    for (std::size_t a = 0; a < n; ++a)
      for (std::size_t b = 0; b < n; ++b) {
        CellEdgeRules::Gap& g = e.gaps[a * n + b];
        g.abut_ok = true;
        for (const LefEdgeSpacing& s : lib_.edge_spacings) {
          if (!((has(a, s.a) && has(b, s.b)) || (has(a, s.b) && has(b, s.a)))) continue;
          const Dbu v = static_cast<Dbu>(std::ceil(s.spacing * dbu_ - 1e-6));
          if (s.exact) {
            g.forbidden = std::max(g.forbidden, v);
          } else {
            g.min = std::max(g.min, v);
            g.abut_ok = g.abut_ok && s.except_abutted;
          }
        }
        g.abut_ok = g.abut_ok && g.min > 0;
      }
    design_.set_cell_edge_rules(std::move(e));
  }

  /// Obstructions and power/ground pins of the masters in use.
  void build_master_shapes() {
    if (lib_.routing_layers.empty() || dbu_ <= 0.0) return;
    MasterShapes out;
    const auto layer_of = [&](const std::string& name) {
      for (std::size_t i = 0; i < lib_.routing_layers.size(); ++i)
        if (lib_.routing_layers[i].name == name) return static_cast<std::int32_t>(i);
      return std::int32_t{-1};  // cut layers, OVERLAP
    };
    const auto add = [&](const std::string& layer, const Rect& r, Dbu rule_width, Dbu spacing) {
      const std::int32_t l = layer_of(layer);
      if (l >= 0 && r.xhi > r.xlo && r.yhi > r.ylo) out.shapes.push_back({r, l, rule_width, spacing});
    };
    const auto add_all = [&](const std::vector<LefShape>& v, bool obs) {
      const Dbu any_width = obs && lib_.obs_min_spacing ? 0 : -1;
      std::vector<Point> p;
      std::vector<Rect> rects;
      for (const LefShape& s : v) {
        if (!s.via.empty()) {
          const LefVia* v = lib_.find_via(s.via);
          if (!v) continue;
          for (const LefVia::Shape& q : v->shapes)
            add(q.layer, {um(s.points[0] + q.xlo), um(s.points[1] + q.ylo), um(s.points[0] + q.xhi), um(s.points[1] + q.yhi)}, any_width, -1);
          continue;
        }
        p.clear();
        rects.clear();
        for (std::size_t i = 0; i + 1 < s.points.size(); i += 2) p.push_back({um(s.points[i]), um(s.points[i + 1])});
        if (p.size() == 2) {
          rects.push_back({std::min(p[0].x, p[1].x), std::min(p[0].y, p[1].y), std::max(p[0].x, p[1].x), std::max(p[0].y, p[1].y)});
        } else {
          polygon_rects(p, rects);
        }
        for (const Rect& r : rects)
          add(s.layer, r, s.design_rule_width >= 0 ? um(s.design_rule_width) : any_width, s.spacing >= 0 ? um(s.spacing) : -1);
      }
    };
    const NameTable& masters = design_.master_names();
    for (Id k = 0; k < static_cast<Id>(masters.size()); ++k) {
      MasterShapes::Master& x = out.masters.emplace_back();
      x.begin = static_cast<std::uint32_t>(out.shapes.size());
      if (const LefMacro* m = lib_.find_macro(masters.name(k))) {
        x.width = um(m->width);
        x.height = um(m->height);
        x.has_obs = !m->obs.empty();
        add_all(m->obs, true);
        x.obs_end = static_cast<std::uint32_t>(out.shapes.size());
        for (const LefPin& p : m->pins()) add_all(p.shapes, false);
      }
      x.end = static_cast<std::uint32_t>(out.shapes.size());
      x.obs_end = std::max(x.obs_end, x.begin);
    }
    out.spacing = spacing_tables();
    design_.set_master_shapes(std::make_shared<const MasterShapes>(std::move(out)));
  }

  std::vector<PgNetwork::SpacingTable> spacing_tables() const {
    std::vector<PgNetwork::SpacingTable> v;
    for (const LefLayer& l : lib_.routing_layers) {
      PgNetwork::SpacingTable& t = v.emplace_back();
      for (double x : l.table_widths) t.widths.push_back(um(x));
      for (double x : l.table_lengths) t.lengths.push_back(um(x));
      for (double x : l.table_spacing) t.spacing.push_back(um(x));
    }
    return v;
  }

  // --- VIAS and SPECIALNETS: power/ground metal ----------------------------

  // VIAS n ; - name + RECT layer pt pt | + POLYGON layer pt ... | + VIARULE ... ;
  void parse_vias() {
    section_count();
    for (;;) {
      const std::string_view t = lx_.expect_any("END VIAS");
      if (t == "END") {
        lx_.expect("VIAS");
        return;
      }
      if (t != "-") lx_.fail("expected '-' to start a via, got '" + std::string(t) + "'");
      LefVia v;
      v.name = std::string(lx_.expect_any("via name"));
      GeneratedVia gen;
      for (std::string_view u = lx_.expect_any(";"); u != ";"; u = lx_.expect_any(";")) {
        if (u != "+") continue;
        u = lx_.expect_any("via option");
        if (u == "RECT" || u == "POLYGON") {
          const std::string layer(lx_.expect_any("layer name"));
          std::vector<double> c;
          for (const Point p : shape_points(lx_)) {
            c.push_back(static_cast<double>(p.x));
            c.push_back(static_cast<double>(p.y));
          }
          add_via_shape(v, layer, c, lx_);
        } else if (u == "VIARULE") {
          v.rule = std::string(lx_.expect_any("rule name"));
        } else {
          gen.option(lx_, u);
        }
      }
      gen.add_shapes(v);
      std::string key = v.name;
      const auto [it, fresh] = def_via_index_.try_emplace(std::move(key), def_vias_.size());
      if (fresh) def_vias_.push_back(std::move(v));
      else def_vias_[it->second] = std::move(v);
    }
  }

  /// The design's via types: those of the LEF, then those of the DEF, which
  /// replace LEF vias of the same name. Once: VIAS comes before all that uses it.
  const ViaTypes& via_types() {
    if (via_types_) return *via_types_;
    via_types_ = std::make_shared<ViaTypes>();
    ViaTypes& out = *via_types_;
    std::unordered_map<std::string_view, std::int32_t> routing, cut;
    for (std::size_t i = 0; i < lib_.routing_layers.size(); ++i) routing.emplace(lib_.routing_layers[i].name, static_cast<std::int32_t>(i));
    std::vector<CutLayer> cuts;
    for (const LefCutLayer& l : lib_.cut_layers) {
      cut.emplace(l.name, static_cast<std::int32_t>(cuts.size()));
      cuts.push_back({l.name, -1, -1, l.resistance, read_cut_rules(l, dbu_)});
    }
    // The next metal or master layer each way.
    using Kind = LefLibrary::LayerRef::Kind;
    const auto metal = [&](const LefLibrary::LayerRef& r) { return r.kind == Kind::Routing ? routing.at(r.name) : -1; };
    std::int32_t last = -1;
    std::vector<std::int32_t> open;  // cut layers without a layer above so far
    for (const auto& r : lib_.layer_order) {
      if (r.kind == Kind::Cut) {
        open.push_back(cut.at(r.name));
        cuts[static_cast<std::size_t>(open.back())].below = last;
        continue;
      }
      last = metal(r);
      for (const std::int32_t c : open) cuts[static_cast<std::size_t>(c)].above = last;
      open.clear();
    }
    out.set_cut_layers(std::move(cuts));
    out.set_grid(um(lib_.manufacturing_grid));
    std::vector<ViaRule> rules;
    for (const LefViaRule& r : lib_.via_rules) {
      ViaRule v;
      v.name = r.name;
      v.is_default = r.is_default;
      std::vector<ViaRule::Metal> metals;
      for (const LefViaRule::Layer& l : r.layers) {
        if (l.cut) {
          if (const auto c = cut.find(l.name); c != cut.end()) v.cut_layer = c->second;
          const Dbu x = um(l.rect[0]), y = um(l.rect[1]);
          v.cut = {x, y, x + um(l.rect[2] - l.rect[0]), y + um(l.rect[3] - l.rect[1])};
          v.pitch_x = um(l.spacing[0]);
          v.pitch_y = um(l.spacing[1]);
        } else if (const auto m = routing.find(l.name); m != routing.end()) {
          metals.push_back({m->second, l.enclosure[0] < 0 ? -1 : um(l.enclosure[0]), l.enclosure[1] < 0 ? -1 : um(l.enclosure[1]), um(l.width[0]), um(l.width[1])});
        }
      }
      if (v.cut_layer < 0) continue;
      for (const ViaRule::Metal& m : metals) {
        const CutLayer& c = out.cut_layers()[static_cast<std::size_t>(v.cut_layer)];
        if (m.layer == c.below) v.metal[0] = m;
        if (m.layer == c.above) v.metal[1] = m;
      }
      rules.push_back(std::move(v));
    }
    out.set_rules(std::move(rules));
    std::size_t mixed = 0, patterns = 0;
    const auto add = [&](const LefVia& v, double scale, ViaSource source) {
      ViaType t;
      t.name = v.name;
      t.source = source;
      t.is_default = v.is_default;
      t.resistance = v.resistance;
      t.rule = v.rule;
      bool other = false;
      for (const LefVia::Shape& s : v.shapes) {
        const auto dbu = [&](double x) { return to_dbu(x * scale); };
        if (const auto l = routing.find(s.layer); l != routing.end()) {
          t.pads.push_back({l->second, {dbu(s.xlo), dbu(s.ylo), dbu(s.xhi), dbu(s.yhi)}});
        } else if (const auto c = cut.find(s.layer); c != cut.end()) {
          if (t.cut_layer >= 0 && t.cut_layer != c->second) {
            other = true;
            continue;
          }
          t.cut_layer = c->second;
          // From its corner: rounding must not change its size.
          const Dbu x = dbu(s.xlo), y = dbu(s.ylo);
          t.cuts.push_back({x, y, x + dbu(s.xhi - s.xlo), y + dbu(s.yhi - s.ylo)});
        }
      }
      mixed += other;
      patterns += v.has_pattern;
      out.add(std::move(t));
    };
    for (const LefVia& v : lib_.vias)
      if (!def_via_index_.contains(v.name)) add(v, dbu_, ViaSource::Lef);
    for (const LefVia& v : def_vias_) add(v, 1.0, ViaSource::Def);
    if (mixed) HERMES_DEF_WARN("DEF-0020", std::to_string(mixed) + " via types have cuts on more than one layer; only those of the first are kept");
    if (patterns) HERMES_DEF_WARN("DEF-0021", std::to_string(patterns) + " via types leave out some cuts of their array (PATTERN); hermes keeps all of them");
    def_vias_ = {};
    return out;
  }

  /// A via type placed in another orientation is one of its own.
  std::int32_t turned_type(std::int32_t type, Orient o) {
    const auto [it, fresh] = turned_types_.try_emplace({type, o}, static_cast<std::int32_t>(via_types_->size()));
    if (fresh) {
      ViaType t = (*via_types_)[type];
      t.orient = o;
      const auto turn = [&](Rect& r) {
        const Point a = orient_about_origin({r.xlo, r.ylo}, o), b = orient_about_origin({r.xhi, r.yhi}, o);
        r = {std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)};
      };
      for (ViaType::Pad& p : t.pads) turn(p.box);
      for (Rect& r : t.cuts) turn(r);
      via_types_->add(std::move(t));
    }
    return it->second;
  }

  /// "[+ MASK n] ( x y ) ( x y ) ..." up to the next word that is no point.
  static std::vector<Point> shape_points(Lexer& lx) {
    if (lx.peek() == "+") {
      lx.next();
      lx.expect("MASK");
    } else if (lx.peek() == "MASK") {
      lx.next();
    }
    if (lx.peek() != "(") lx.next();  // The mask number.
    std::vector<Point> v;
    while (lx.peek() == "(") v.push_back(def_point(lx, v.empty() ? Point{} : v.back()));
    if (v.size() < 2) lx.fail("a shape needs at least two points");
    return v;
  }

  struct PgChunk {
    // Net index within the chunk; -1 = the last net of the chunk before.
    std::vector<std::string_view> nets;
    std::vector<PgNetwork::Use> uses;
    PgNetwork::Use carried_use = PgNetwork::Use::Other;  // a USE met while the net was -1
    std::vector<PgNetwork::Wire> wires;
    std::vector<PgNetwork::Via> vias;       // type = index into via_types()
    std::vector<std::pair<std::uint32_t, Orient>> turned;  // vias not in orientation N
    std::vector<std::string_view> bad_layers, bad_vias;
    std::size_t diagonal = 0;
  };

  /// The chunks of SPECIALNETS also start at NEW: a design has few special
  /// nets, but each may have millions of shapes.
  static bool starts_special(std::string_view line) {
    if (starts_record(line)) return true;
    std::size_t s = 0;
    while (s < line.size() && Tokens::is_space(line[s])) ++s;
    return line.substr(s, 3) == "NEW" && s + 3 < line.size() && Tokens::is_space(line[s + 3]);
  }

  void parse_special_nets() {
    require_units();
    section_count();
    PhaseTimer pt(lg_def, std::string(lx_.source()) + " SPECIALNETS");
    // Everything the chunks look up: layers, and the DEF's and LEF's vias
    // (a DEF via replaces a LEF via of the same name).
    std::unordered_map<std::string_view, std::int32_t> layers, vias;
    for (std::size_t i = 0; i < lib_.routing_layers.size(); ++i)
      layers.emplace(lib_.routing_layers[i].name, static_cast<std::int32_t>(i));
    const ViaTypes& types = via_types();
    for (std::size_t i = 0; i < types.size(); ++i) vias.emplace(types.all()[i].name, static_cast<std::int32_t>(i));
    auto chunks = parse_section<PgChunk>("SPECIALNETS", [&](Lexer& lx, PgChunk& c) {
      parse_special_chunk(lx, c, layers, vias, types);
    }, &starts_special);
    pt.lap("parse");

    // Nets get global numbers; a chunk that starts inside a net continues
    // the last one before it.
    PgNetwork& pg = pg_;
    std::vector<std::int32_t> base(chunks.size()), carry(chunks.size());
    for (std::size_t i = 0; i < chunks.size(); ++i) {
      base[i] = static_cast<std::int32_t>(pg.nets.size());
      carry[i] = base[i] - 1;
      if (chunks[i].carried_use != PgNetwork::Use::Other && carry[i] >= 0)
        pg.nets[static_cast<std::size_t>(carry[i])].use = chunks[i].carried_use;
      for (std::size_t k = 0; k < chunks[i].nets.size(); ++k)
        pg.nets.push_back({std::string(chunks[i].nets[k]), chunks[i].uses[k]});
    }
    for (PgChunk& c : chunks)
      for (const auto& [k, o] : c.turned) c.vias[k].type = turned_type(c.vias[k].type, o);
    par::parallel_for_each(0, chunks.size(), [&](std::size_t i) {
      for (auto& w : chunks[i].wires) w.net = w.net < 0 ? carry[i] : base[i] + w.net;
      for (auto& v : chunks[i].vias) v.net = v.net < 0 ? carry[i] : base[i] + v.net;
    });
    append_parts(pg.wires, chunks.size(), [&](std::size_t i) -> auto& { return chunks[i].wires; });
    append_parts(pg.vias, chunks.size(), [&](std::size_t i) -> auto& { return chunks[i].vias; });
    pt.lap("concat");

    std::map<std::string_view, std::size_t> bad_layers, bad_vias;
    std::size_t diagonal = 0;
    for (const PgChunk& c : chunks) {
      for (auto n : c.bad_layers) ++bad_layers[n];
      for (auto n : c.bad_vias) ++bad_vias[n];
      diagonal += c.diagonal;
    }
    for (const auto& [n, k] : bad_layers)
      HERMES_DEF_WARN("DEF-0010", "SPECIALNETS: " + std::to_string(k) + " shapes on '" + std::string(n) + "', which is no routing layer of the LEF, are skipped");
    for (const auto& [n, k] : bad_vias)
      HERMES_DEF_WARN("DEF-0011", "SPECIALNETS: " + std::to_string(k) + " vias of unknown type '" + std::string(n) + "' are skipped");
    if (diagonal)
      HERMES_DEF_WARN("DEF-0012", "SPECIALNETS: " + std::to_string(diagonal) + " diagonal segments are skipped");
  }

  /// Rectangles covering a polygon given by its corners: slabs between its
  /// y coordinates. Only for polygons with horizontal and vertical edges;
  /// others become their bounding box.
  static void polygon_rects(const std::vector<Point>& p, std::vector<Rect>& out) {
    const std::size_t n = p.size();
    bool straight = n >= 4;
    std::vector<Dbu> ys;
    Rect bb{p[0].x, p[0].y, p[0].x, p[0].y};
    for (std::size_t i = 0; i < n; ++i) {
      const Point a = p[i], b = p[(i + 1) % n];
      straight = straight && (a.x == b.x || a.y == b.y);
      ys.push_back(a.y);
      bb = {std::min(bb.xlo, a.x), std::min(bb.ylo, a.y), std::max(bb.xhi, a.x), std::max(bb.yhi, a.y)};
    }
    if (!straight) {
      out.push_back(bb);
      return;
    }
    std::sort(ys.begin(), ys.end());
    ys.erase(std::unique(ys.begin(), ys.end()), ys.end());
    std::vector<Dbu> xs;
    for (std::size_t k = 0; k + 1 < ys.size(); ++k) {
      xs.clear();
      for (std::size_t i = 0; i < n; ++i) {
        const Point a = p[i], b = p[(i + 1) % n];
        if (a.x == b.x && std::min(a.y, b.y) <= ys[k] && std::max(a.y, b.y) >= ys[k + 1]) xs.push_back(a.x);
      }
      std::sort(xs.begin(), xs.end());
      for (std::size_t i = 0; i + 1 < xs.size(); i += 2) out.push_back({xs[i], ys[k], xs[i + 1], ys[k + 1]});
    }
  }

  static void parse_special_chunk(Lexer& lx, PgChunk& c, const std::unordered_map<std::string_view, std::int32_t>& layers,
                                  const std::unordered_map<std::string_view, std::int32_t>& vias,
                                  const ViaTypes& types) {
    std::int32_t net = -1;
    const auto layer_of = [&](std::string_view name) {
      const auto it = layers.find(name);
      if (it != layers.end()) return it->second;
      c.bad_layers.push_back(name);
      return std::int32_t{-1};
    };
    const auto add_wire = [&](std::int32_t layer, const Rect& r) {
      if (layer >= 0 && r.xhi > r.xlo && r.yhi > r.ylo) c.wires.push_back({r, net, layer});
    };
    const auto via_id = [&](std::string_view name) {
      const auto it = vias.find(name);
      if (it != vias.end()) return it->second;
      c.bad_vias.push_back(name);
      return std::int32_t{-1};
    };
    const auto add_via = [&](std::int32_t id, Point at, Orient o) {
      if (id < 0) return;
      if (o != Orient::N) c.turned.emplace_back(static_cast<std::uint32_t>(c.vias.size()), o);
      c.vias.push_back({at, id, net});
    };
    const auto opt_orient = [&] {
      Orient o = Orient::N;
      if (parse_orient(lx.peek(), o)) lx.next();
      return o;
    };

    // layer width [+ SHAPE s] [+ STYLE n] [+ MASK n] ( x y [ext] ) ...
    const auto path = [&] {
      std::int32_t layer = layer_of(lx.expect_any("layer name"));
      const Dbu width = to_dbu(lx.number("wire width"));
      Point at;
      Dbu ext = 0;
      bool have = false;
      for (;;) {
        const std::string_view t = lx.peek();
        if (t == "+") {
          // SHAPE, STYLE and MASK belong to the path if points follow.
          if (have) return;
          lx.next();
          lx.expect_any("wire option");
          lx.expect_any("option value");
        } else if (t == "MASK") {
          lx.next();
          lx.expect_any("mask number");
        } else if (t == "(") {
          lx.next();
          Point p = at;
          if (lx.peek() == "*") lx.next(); else p.x = to_dbu(lx.number("x"));
          if (lx.peek() == "*") lx.next(); else p.y = to_dbu(lx.number("y"));
          Dbu e = 0;
          while (lx.peek() != ")") e = to_dbu(lx.number("wire extension"));
          lx.next();
          if (have && width > 0 && !(p == at)) {
            const Dbu lo = width / 2, hi = width - lo;
            // The extension belongs to its own point's end of the segment.
            if (p.y == at.y) {
              const bool right = p.x > at.x;
              add_wire(layer, {std::min(at.x, p.x) - (right ? ext : e), p.y - lo, std::max(at.x, p.x) + (right ? e : ext), p.y + hi});
            } else if (p.x == at.x) {
              const bool up = p.y > at.y;
              add_wire(layer, {p.x - lo, std::min(at.y, p.y) - (up ? ext : e), p.x + hi, std::max(at.y, p.y) + (up ? e : ext)});
            } else {
              ++c.diagonal;
            }
          }
          at = p;
          ext = e;
          have = true;
        } else if (t == "NEW" || t == ";" || t == "-" || t.empty()) {
          return;
        } else {
          // viaName [orient] [DO nx BY ny STEP sx sy]
          const std::int32_t id = via_id(lx.next());
          const Orient o = opt_orient();
          if (lx.peek() == "DO") {
            lx.next();
            const auto nx = static_cast<long>(lx.number("DO count"));
            lx.expect("BY");
            const auto ny = static_cast<long>(lx.number("BY count"));
            lx.expect("STEP");
            const Dbu sx = to_dbu(lx.number("STEP x")), sy = to_dbu(lx.number("STEP y"));
            if (nx < 0 || ny < 0 || nx > 1000000 || ny > 1000000 || nx * ny > 10000000) lx.fail("bad via array size");
            for (long j = 0; j < ny; ++j)
              for (long i = 0; i < nx; ++i) add_via(id, {at.x + i * sx, at.y + j * sy}, o);
          } else {
            add_via(id, at, o);
          }
          // The path goes on on the via's other layer.
          if (id >= 0) {
            const auto& pads = types[id].pads;
            const auto other = std::find_if(pads.begin(), pads.end(), [&](const auto& p) { return p.layer != layer; });
            const bool here = std::any_of(pads.begin(), pads.end(), [&](const auto& p) { return p.layer == layer; });
            if (here && other != pads.end()) layer = other->layer;
          }
        }
      }
    };

    std::vector<Rect> rects;
    for (std::string_view t = lx.next(); !t.empty(); t = lx.next()) {
      if (t == "-") {
        c.nets.push_back(lx.expect_any("net name"));
        c.uses.push_back(PgNetwork::Use::Other);
        net = static_cast<std::int32_t>(c.nets.size()) - 1;
      } else if (t == "NEW") {
        path();
      } else if (t == "+") {
        const std::string_view kw = lx.expect_any("net option");
        if (kw == "ROUTED" || kw == "FIXED" || kw == "COVER" || kw == "SHIELD") {
          if (kw == "SHIELD") lx.expect_any("shielded net name");
          if (lx.peek() != "+") path();  // Else + SHAPE, + RECT, + VIA ... follow.
        } else if (kw == "RECT" || kw == "POLYGON") {
          const std::int32_t layer = layer_of(lx.expect_any("layer name"));
          const std::vector<Point> p = shape_points(lx);
          if (kw == "RECT") {
            add_wire(layer, {std::min(p[0].x, p[1].x), std::min(p[0].y, p[1].y), std::max(p[0].x, p[1].x), std::max(p[0].y, p[1].y)});
          } else {
            rects.clear();
            polygon_rects(p, rects);
            for (const Rect& r : rects) add_wire(layer, r);
          }
        } else if (kw == "VIA") {
          const std::int32_t id = via_id(lx.expect_any("via name"));
          const Orient o = opt_orient();
          Point p;
          while (lx.peek() == "(") {
            p = def_point(lx, p);
            add_via(id, p, o);
          }
        } else if (kw == "USE") {
          const std::string_view u = lx.expect_any("use");
          const auto use = u == "POWER" ? PgNetwork::Use::Power : u == "GROUND" ? PgNetwork::Use::Ground : PgNetwork::Use::Other;
          (net < 0 ? c.carried_use : c.uses[static_cast<std::size_t>(net)]) = use;
        }
        // Other options: their values are skipped word by word.
      }
    }
  }

  /// What the wires of NETS look up.
  struct WireNames {
    std::unordered_map<std::string_view, std::int32_t> layers, vias;
    const StringMap<Id>* rules = nullptr;
    const ViaTypes* types = nullptr;
  };
  struct NetChunk {
    std::vector<NetRec> nets;
    std::vector<ConnRec> conns;
    std::optional<StoredWires> wires;  // net = index in `nets`
    std::vector<std::pair<std::uint32_t, Orient>> turned;  // vias not in orientation N
    std::vector<std::string_view> bad_layers, bad_vias, bad_rules;
    std::size_t diagonal = 0, virtuals = 0, styles = 0, masks = 0, outside = 0;
  };
  std::vector<std::vector<ConnRec>> conn_chunks_;
  std::uint32_t total_conns_ = 0;

  void parse_nets() {
    section_count();
    PhaseTimer pt(lg_def, std::string(lx_.source()) + " NETS");
    WireNames names;
    const bool want = opts_.wires && !lib_.routing_layers.empty();
    const Point from = have_die_ ? Point{die_.xlo, die_.ylo} : Point{};
    LayerDirections vertical;
    if (want) {
      for (std::size_t i = 0; i < lib_.routing_layers.size(); ++i) {
        names.layers.emplace(lib_.routing_layers[i].name, static_cast<std::int32_t>(i));
        vertical[i] = !lib_.routing_layers[i].horizontal;
      }
      require_units();
      build_rules();
      names.rules = &rule_ids_;
      names.types = &via_types();
      for (std::size_t i = 0; i < names.types->size(); ++i)
        if (const ViaType& v = names.types->all()[i]; v.orient == Orient::N) names.vias.emplace(v.name, static_cast<std::int32_t>(i));
    }
    auto chunks = parse_section<NetChunk>("NETS", [&](Lexer& lx, NetChunk& c) {
      if (want) c.wires.emplace(from, vertical);
      c.conns.reserve(lx.text().size() / (want ? 48 : 12));
      c.nets.reserve(lx.text().size() / (want ? 256 : 64));
      for (std::string_view t = lx.next(); !t.empty(); t = lx.next()) {
        if (t != "-") lx.fail("expected '-' to start a net, got '" + std::string(t) + "'");
        parse_net(lx, c, names);
      }
    });
    pt.lap("parse");
    // Rebase connection indices to one global numbering; connection records
    // stay in their chunk (NetRec::conns points at them).
    std::uint32_t base = total_conns_;
    std::vector<Id> first_net;
    Id net = static_cast<Id>(nets_.size());
    for (auto& c : chunks) {
      for (NetRec& n : c.nets) {
        n.conns = c.conns.data() + n.first;
        n.first += base;
      }
      base += static_cast<std::uint32_t>(c.conns.size());
      first_net.push_back(net);
      net += static_cast<Id>(c.nets.size());
    }
    total_conns_ = base;
    append_parts(nets_, chunks.size(), [&](std::size_t i) -> std::vector<NetRec>& { return chunks[i].nets; });
    for (auto& c : chunks) conn_chunks_.push_back(std::move(c.conns));
    pt.lap("concat");
    if (!want) return;
    std::vector<StoredWires> parts;
    if (wires_) {  // a second NETS section
      parts.push_back(std::move(*wires_));
      first_net.insert(first_net.begin(), 0);
    }
    for (NetChunk& c : chunks) {
      for (const auto& [k, o] : c.turned) c.wires->set_via_type(k, turned_type(c.wires->data().vias[k].type(), o));
      parts.push_back(std::move(*c.wires));
    }
    wires_ = StoredWires::join(parts, first_net);
    wire_warnings(chunks);
    pt.lap("wires");
  }

  void wire_warnings(const std::vector<NetChunk>& chunks) {
    std::map<std::string_view, std::size_t> bad_layers, bad_vias, bad_rules;
    NetChunk n;
    for (const NetChunk& c : chunks) {
      for (auto s : c.bad_layers) ++bad_layers[s];
      for (auto s : c.bad_vias) ++bad_vias[s];
      for (auto s : c.bad_rules) ++bad_rules[s];
      n.diagonal += c.diagonal, n.virtuals += c.virtuals, n.styles += c.styles, n.masks += c.masks, n.outside += c.outside;
    }
    for (const auto& [s, k] : bad_layers) HERMES_DEF_WARN("DEF-0022", "NETS: " + std::to_string(k) + " wires on '" + std::string(s) + "', which is no routing layer of the LEF, are skipped");
    for (const auto& [s, k] : bad_vias) HERMES_DEF_WARN("DEF-0023", "NETS: " + std::to_string(k) + " vias of type '" + std::string(s) + "' are skipped: the type is unknown, or has no metal on two layers");
    for (const auto& [s, k] : bad_rules) HERMES_DEF_WARN("DEF-0024", "NETS: " + std::to_string(k) + " wires with unknown rule '" + std::string(s) + "' get the default width");
    std::string lost;
    const auto add = [&](std::size_t k, const char* what) {
      if (k > 0) lost += (lost.empty() ? "" : ", ") + std::to_string(k) + ' ' + what;
    };
    add(n.diagonal, "diagonal wires");
    add(n.virtuals, "VIRTUAL connections (no metal)");
    add(n.styles, "STYLE numbers");
    add(n.masks, "MASK numbers");
    add(n.outside, "shapes too far from the die");
    if (!lost.empty()) HERMES_DEF_WARN("DEF-0025", "NETS: not kept of the wires: " + lost);
  }

  static std::optional<WireStatus> wire_status(std::string_view t) {
    if (t == "ROUTED" || t == "NOSHIELD") return WireStatus::Detailed;
    if (t == "FIXED" || t == "COVER") return WireStatus::Fixed;
    return std::nullopt;
  }

  /// The wiring after ROUTED, FIXED, COVER or NOSHIELD, up to the next '+' or ';'.
  /// `rule`: that of a subnet, else WireForm::kNetRule.
  static void parse_wiring(Lexer& lx, NetChunk& c, const WireNames& names, WireStatus status, Id subnet_rule) {
    StoredWires& out = *c.wires;
    const Point o = out.from();
    const auto fits = [&](Point p) {
      constexpr Dbu kFar = std::numeric_limits<std::int32_t>::max() / 2;
      if (std::abs(p.x - o.x) < kFar && std::abs(p.y - o.y) < kFar) return true;
      ++c.outside;
      return false;
    };
    const auto local = [](Dbu v) { return static_cast<std::int32_t>(std::clamp<Dbu>(v, std::numeric_limits<std::int32_t>::min() / 2, std::numeric_limits<std::int32_t>::max() / 2)); };
    do {
      const std::string_view layer_name = lx.expect_any("layer name");
      const auto found = names.layers.find(layer_name);
      std::int32_t layer = found != names.layers.end() ? found->second : -1;
      bool bad = layer < 0;
      WireForm form;
      form.rule = subnet_rule;
      Point at;
      std::int32_t beyond = WireForm::kHalfWidth;
      bool have = false, jump = false;  // jump: no wire to the next point
      for (;;) {
        const std::string_view t = lx.peek();
        if (t == "NEW" || t == "+" || t == ";" || t == "-" || t.empty()) break;
        lx.next();
        if (t == "(") {
          Point p = at;
          if (lx.peek() == "*") lx.next(); else p.x = to_dbu(lx.number("x"));
          if (lx.peek() == "*") lx.next(); else p.y = to_dbu(lx.number("y"));
          std::int32_t e = WireForm::kHalfWidth;
          while (lx.peek() != ")") e = std::max(0, local(to_dbu(lx.number("wire extension"))));
          lx.next();
          if (have && !jump && layer >= 0 && fits(at) && fits(p)) {
            if (p.x != at.x && p.y != at.y) {
              ++c.diagonal;
            } else {
              // The extension belongs to its own point's end of the wire.
              const bool back = p.x < at.x || p.y < at.y;
              const Point a = back ? p : at, b = back ? at : p;
              form.beyond_lo = back ? e : beyond;
              form.beyond_hi = back ? beyond : e;
              WireShape w;
              w.x = local(a.x - o.x);
              w.y = local(a.y - o.y);
              w.vertical = a == b ? out.vertical()[static_cast<std::size_t>(layer)] : a.x == b.x;
              w.length = local(w.vertical ? b.y - a.y : b.x - a.x);
              w.layer = static_cast<std::uint8_t>(layer);
              out.add(w, status, form);
            }
          }
          if (bad && have) c.bad_layers.push_back(layer_name), bad = false;
          at = p;
          beyond = e;
          have = true;
          jump = false;
        } else if (t == "TAPER") {
          form.rule = kInvalidId;
        } else if (t == "TAPERRULE") {
          const std::string_view name = lx.expect_any("rule name");
          const auto r = names.rules->find(name);
          if (r == names.rules->end()) c.bad_rules.push_back(name);
          form.rule = r == names.rules->end() ? kInvalidId : r->second;
        } else if (t == "STYLE") {
          lx.expect_any("style number");
          ++c.styles;
        } else if (t == "MASK") {
          lx.expect_any("mask number");
          ++c.masks;
        } else if (t == "VIRTUAL") {
          ++c.virtuals;
          jump = true;
        } else if (t == "RECT") {
          lx.expect("(");
          WirePatch p;
          for (std::int32_t* v : {&p.xlo, &p.ylo, &p.xhi, &p.yhi}) *v = local(to_dbu(lx.number("RECT distance")));
          lx.expect(")");
          if (p.xlo > p.xhi) std::swap(p.xlo, p.xhi);
          if (p.ylo > p.yhi) std::swap(p.ylo, p.yhi);
          if (bad) c.bad_layers.push_back(layer_name), bad = false;
          if (layer < 0 || !have || !fits(at)) continue;
          p.x = local(at.x - o.x);
          p.y = local(at.y - o.y);
          p.layer = static_cast<std::uint8_t>(layer);
          p.status = status;
          out.add(p);
        } else {
          const auto v = names.vias.find(t);
          Orient turn = Orient::N;
          if (parse_orient(lx.peek(), turn)) lx.next();
          const ViaType* const type = v != names.vias.end() ? &(*names.types)[v->second] : nullptr;
          const std::int32_t lo = type ? type->lower() : -1, hi = type ? type->upper() : -1;
          if (lo < 0 || lo == hi || v->second >= ViaStack::kMaxTypes) {
            c.bad_vias.push_back(t);
            continue;
          }
          if (have && fits(at)) {
            if (turn != Orient::N) c.turned.emplace_back(static_cast<std::uint32_t>(out.data().vias.size()), turn);
            out.add(ViaStack(local(at.x - o.x), local(at.y - o.y), lo, hi, v->second), status);
          }
          // The path goes on on the via's other layer.
          layer = layer == lo ? hi : layer == hi ? lo : layer;
          bad = false;
        }
      }
    } while (lx.peek() == "NEW" && !lx.next().empty());
  }

  static void parse_net(Lexer& lx, NetChunk& c, const WireNames& names) {
    NetRec n;
    n.name = lx.expect_any("net name");
    n.line = lx.line();
    n.first = static_cast<std::uint32_t>(c.conns.size());
    if (n.name == "MUSTJOIN") {
      n.mustjoin = true;
      lx.skip_statement();
      c.nets.push_back(n);
      return;
    }
    if (c.wires) c.wires->begin_net(static_cast<Id>(c.nets.size()), 0);
    std::string_view t = lx.expect_any(";");
    for (; t != ";" && t != "+"; t = lx.expect_any(";")) {
      if (t != "(") lx.fail("expected '(' in net '" + std::string(n.name) + "', got '" + std::string(t) + "'");
      ConnRec cr;
      cr.comp = lx.expect_any("component name");
      cr.pin = lx.expect_any("pin name");
      // Optional "+ SYNTHESIZED" inside the parentheses.
      for (std::string_view w = lx.expect_any(")"); w != ")"; w = lx.expect_any(")")) {}
      c.conns.push_back(cr);
    }
    // Net options and wires.
    Id subnet_rule = WireForm::kNetRule;
    while (t == "+") {
      const std::string_view o = lx.peek();
      if (o == "WEIGHT") {
        lx.next();
        n.weight = lx.number("net weight");
      } else if (o == "NONDEFAULTRULE") {
        lx.next();
        n.rule = lx.expect_any("rule name");
      } else if (o == "SUBNET" && c.wires) {
        lx.next();
        lx.expect_any("subnet name");
        while (lx.peek() == "(")
          while (lx.expect_any(")") != ")") {}
        subnet_rule = WireForm::kNetRule;
        if (lx.peek() == "NONDEFAULTRULE") {
          lx.next();
          const auto r = names.rules->find(lx.expect_any("rule name"));
          subnet_rule = r == names.rules->end() ? kInvalidId : r->second;
        }
        // Its wires follow with a '+' or, as some tools write it, without.
        if (const auto s = wire_status(lx.peek())) {
          lx.next();
          parse_wiring(lx, c, names, *s, subnet_rule);
          subnet_rule = WireForm::kNetRule;
        }
      } else if (const auto s = c.wires ? wire_status(o) : std::nullopt) {
        lx.next();
        parse_wiring(lx, c, names, *s, subnet_rule);
      }
      // The rest of the option, word by word.
      for (t = lx.expect_any(";"); t != ";" && t != "+"; t = lx.expect_any(";")) {}
    }
    if (c.wires && c.wires->net_empty()) c.wires->drop_net();
    n.count = static_cast<std::uint32_t>(c.conns.size()) - n.first;
    c.nets.push_back(n);
  }

  [[noreturn]] void fail_line(std::size_t line, const std::string& msg) const {
    throw ParseError(std::string(lx_.source()) + ':' + std::to_string(line) + ": " + msg);
  }

  /// Builds the Design from the records (bulk, mostly parallel).
  void build_netlist() {
    using DA = detail::DesignAccess;
    PhaseTimer pt(lg_def, std::string(lx_.source()) + " build");
    const std::size_t nc = comps_.size();
    // Macro lookup without allocations: string_view -> (macro, index).
    std::unordered_map<std::string_view, std::pair<const LefMacro*, std::uint32_t>> macros;
    std::vector<const LefMacro*> macro_list;
    lib_.for_each_macro([&](const LefMacro& m) {
      macros.emplace(m.name, std::make_pair(&m, static_cast<std::uint32_t>(macro_list.size())));
      macro_list.push_back(&m);
    });

    // --- Cells ---
    {
      std::vector<std::string_view> names(nc);
      par::parallel_for(0, nc, 16384, [&](std::size_t lo, std::size_t hi) {
        for (std::size_t i = lo; i < hi; ++i) names[i] = comps_[i].name;
      });
      try {
        DA::cell_names(design_).assign(names);
      } catch (const std::invalid_argument&) {
        // Report the second occurrence, as a serial reader would.
        std::unordered_map<std::string_view, std::size_t> seen;
        for (std::size_t i = 0; i < nc; ++i) {
          if (!seen.emplace(comps_[i].name, i).second) {
            fail_line(comps_[i].line, "duplicate component '" + std::string(comps_[i].name) + "'");
          }
        }
        throw;
      }
    }
    comp_macro_.assign(nc, nullptr);
    std::vector<std::uint32_t> macro_idx(nc, ~0u);
    std::vector<std::uint8_t> used(macro_list.size(), 0);
    std::vector<Cell>& cells = DA::cells(design_);
    cells.resize(nc);
    struct Counts {
      std::size_t macros = 0, fixed = 0, unplaced = 0, unknown = 0;
    };
    const Counts cnt = par::parallel_reduce(
        0, nc, 8192, Counts{},
        [&](std::size_t lo, std::size_t hi) {
          Counts k;
          for (std::size_t i = lo; i < hi; ++i) {
            const CompRec& r = comps_[i];
            const auto it = macros.find(r.macro);
            const LefMacro* m = nullptr;
            if (it != macros.end()) {
              m = it->second.first;
              macro_idx[i] = it->second.second;
              used[it->second.second] = 1;  // Benign race: every writer stores 1.
            }
            comp_macro_[i] = m;
            const Dbu w0 = m ? um(m->width) : 0, h0 = m ? um(m->height) : 0;
            const bool rot = swaps_xy(r.orient);
            Cell c;
            c.width = rot ? h0 : w0;
            c.height = rot ? w0 : h0;
            c.is_macro = m && m->is_block();
            c.loc = r.loc;
            c.orient = r.orient;
            // Tools often write the pad ring as PLACED; no placer may move it.
            c.fixed = r.fixed || (r.placed && m && m->is_io_ring());
            c.placed = r.placed;
            cells[i] = c;
            k.macros += c.is_macro;
            k.fixed += c.fixed;
            k.unplaced += !r.placed;
            k.unknown += m == nullptr;
          }
          return k;
        },
        [](Counts a, Counts b) {
          a.macros += b.macros;
          a.fixed += b.fixed;
          a.unplaced += b.unplaced;
          a.unknown += b.unknown;
          return a;
        });
    rep_.num_components = nc;
    rep_.num_macros = cnt.macros;
    rep_.num_fixed = cnt.fixed;
    rep_.num_unplaced = cnt.unplaced;
    // Masters: intern the used macro names (in library order), then map.
    std::vector<Id> master_of(macro_list.size(), kInvalidId);
    NameTable& masters = DA::master_names(design_);
    std::vector<std::size_t> order;
    for (std::size_t k = 0; k < macro_list.size(); ++k) {
      if (used[k]) order.push_back(k);
    }
    std::sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return macro_list[x]->name < macro_list[y]->name; });
    for (std::size_t k : order) master_of[k] = masters.intern(macro_list[k]->name);
    std::vector<Id>& cell_master = DA::cell_master(design_);
    cell_master.assign(nc, kInvalidId);
    par::parallel_for(0, nc, 16384, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t i = lo; i < hi; ++i) {
        if (macro_idx[i] != ~0u) cell_master[i] = master_of[macro_idx[i]];
      }
    });
    if (cnt.unknown) {
      for (std::size_t i = 0; i < nc; ++i) {
        if (comp_macro_[i]) continue;
        const CompRec& r = comps_[i];
        const std::string msg = "component '" + std::string(r.name) + "' uses unknown macro '" + std::string(r.macro) + "'";
        if (!opts_.allow_unknown_macros) fail_line(r.line, msg);
        HERMES_DEF_WARN_AT("DEF-0002", r.line, msg);
        cell_master[i] = masters.intern(r.macro);
      }
    }

    pt.lap("cells");
    // --- Nets ---
    std::vector<std::uint32_t> kept;  // net record index per design net
    kept.reserve(nets_.size());
    for (std::size_t i = 0; i < nets_.size(); ++i) {
      if (nets_[i].mustjoin) {
        HERMES_DEF_WARN_AT("DEF-0004", nets_[i].line, "MUSTJOIN nets are skipped");
        continue;
      }
      kept.push_back(static_cast<std::uint32_t>(i));
    }
    const std::size_t nn = kept.size();
    if (wires_ && nn < nets_.size())  // numbers without the nets left out, which have no wires
      for (std::size_t i = 0; i < wires_->nets().size(); ++i)
        wires_->set_net(i, static_cast<Id>(std::lower_bound(kept.begin(), kept.end(), static_cast<std::uint32_t>(wires_->nets()[i].net)) - kept.begin()));
    {
      std::vector<std::string_view> names(nn);
      par::parallel_for(0, nn, 16384, [&](std::size_t lo, std::size_t hi) {
        for (std::size_t i = lo; i < hi; ++i) names[i] = nets_[kept[i]].name;
      });
      try {
        DA::net_names(design_).assign(names);
      } catch (const std::invalid_argument&) {
        std::unordered_map<std::string_view, std::size_t> seen;
        for (std::size_t i = 0; i < nn; ++i) {
          if (!seen.emplace(names[i], i).second) {
            fail_line(nets_[kept[i]].line, "net '" + std::string(names[i]) + "' is defined twice");
          }
        }
        throw;
      }
    }
    std::vector<Net>& dnets = DA::nets(design_);
    dnets.resize(nn);
    par::parallel_for(0, nn, 16384, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t i = lo; i < hi; ++i) dnets[i] = Net{nets_[kept[i]].weight, false};
    });
    build_rules();
    for (std::size_t i = 0; i < nn; ++i) {
      const NetRec& r = nets_[kept[i]];
      if (r.rule.empty()) continue;
      const auto it = rule_ids_.find(r.rule);
      if (it == rule_ids_.end()) {
        HERMES_DEF_WARN_AT("DEF-0009", r.line, "net '" + std::string(r.name) + "' uses unknown rule '" + std::string(r.rule) + "'; default widths are used");
        continue;
      }
      dnets[i].rule = it->second;
      ++rep_.num_ndr_nets;
    }
    rep_.num_nets = nn;

    pt.lap("nets");
    // Pin names: every pin name of the macros in use; I/O names come later.
    NameTable& pin_names = DA::pin_names(design_);
    for (std::size_t k : order) {
      for (const LefPin& p : macro_list[k]->pins()) pin_names.intern(p.name);
    }

    pt.lap("pin names");
    // --- Connections, resolved in parallel straight into the pin array
    // (pin k = connection k; dropped connections are squeezed out after).
    const std::size_t nconn = total_conns_;
    std::vector<Pin>& pins = DA::pins(design_);
    std::vector<Id>& name_ids = DA::pin_name_ids(design_);
    std::vector<std::uint8_t> flag(nconn, 0);  // bit0 io, bit1 star, bit2 no lef pin, bit3 dropped
    par::parallel_invoke([&] { pins.resize(nconn); }, [&] { name_ids.resize(nconn); });
    build_pin_shapes(macro_list);
    pt.lap("pin arrays");
    std::atomic<std::size_t> bad_comp{std::numeric_limits<std::size_t>::max()};
    using Special = std::vector<std::uint32_t>;
    Special specials = par::parallel_reduce(0, nn, 2048, Special{}, [&](std::size_t lo, std::size_t hi) {
      Special sp;
      for (std::size_t i = lo; i < hi; ++i) {
        const NetRec& r = nets_[kept[i]];
        for (std::uint32_t k = r.first; k < r.first + r.count; ++k) {
          const ConnRec& c = r.conns[k - r.first];
          Pin& p = pins[k];
          p.net = static_cast<Id>(i);
          if (c.comp == "PIN") {
            flag[k] = 1;
            sp.push_back(k);
            continue;
          }
          if (c.comp == "*") {
            flag[k] = 2 | 8;
            sp.push_back(k);
            continue;
          }
          const Id cid = design_.find_cell(c.comp);
          if (cid == kInvalidId) {
            std::size_t cur = bad_comp.load();
            while (k < cur && !bad_comp.compare_exchange_weak(cur, k)) {}
            continue;
          }
          const LefMacro* m = comp_macro_[static_cast<std::size_t>(cid)];
          const Cell& cell = cells[static_cast<std::size_t>(cid)];
          p.cell = cid;
          p.offset = {cell.width / 2, cell.height / 2};
          p.dir = PinDir::Input;
          Id nid = kInvalidId;
          if (m) {
            if (const LefPin* lp = m->find_pin(c.pin)) {
              p.dir = lp->dir;
              const Point raw = lp->has_shape ? Point{um(lp->x), um(lp->y)}
                                              : Point{um(m->width / 2), um(m->height / 2)};
              p.offset = orient_offset(raw, um(m->width), um(m->height), cell.orient);
              p.shape = shape_of(*m, *lp, cell.orient);
              nid = pin_names.find(c.pin);
            } else {
              flag[k] = 4;
            }
          }
          if (nid == kInvalidId) sp.push_back(k);
          name_ids[k] = nid;
        }
      }
      return sp;
    }, [](Special a, Special b) {
      if (a.empty()) return b;
      a.insert(a.end(), b.begin(), b.end());
      return a;
    });
    if (bad_comp.load() != std::numeric_limits<std::size_t>::max()) {
      const std::size_t k = bad_comp.load();
      const NetRec& r = nets_[kept[static_cast<std::size_t>(pins[k].net)]];
      fail_line(r.line, "net '" + std::string(r.name) + "' references unknown component '" + std::string(r.conns[k - r.first].comp) + "'");
    }
    pt.lap("connections");
    std::size_t dropped = 0;
    if (!specials.empty()) {
      // Serial pass in file order over the special connections: warnings,
      // I/O pins (each connects once), pin names not found in a macro.
      for (const std::uint32_t k : specials) {
        const std::uint8_t f = flag[k];
        Pin& p = pins[k];
        const NetRec& nr = nets_[kept[static_cast<std::size_t>(p.net)]];
        const ConnRec& c = nr.conns[k - nr.first];
        if (f & 2) {
          HERMES_DEF_WARN_AT("DEF-0006", nr.line, "net '" + std::string(nr.name) + "': '( * " + std::string(c.pin) + " )' connections are skipped");
          ++dropped;
        } else if (f & 1) {
          auto it = io_pins_.find(c.pin);
          if (it == io_pins_.end()) {
            HERMES_DEF_WARN_AT("DEF-0005", nr.line, "net '" + std::string(nr.name) + "' references unknown I/O pin '" + std::string(c.pin) + "'");
            IoPin io;
            io.net = std::string(nr.name);
            it = io_pins_.emplace(std::string(c.pin), std::move(io)).first;
          }
          IoPin& io = it->second;
          if (io.connected) {
            flag[k] = 8;
            ++dropped;
            continue;
          }
          io.connected = true;
          p.cell = kInvalidId;
          p.offset = io.loc;
          p.dir = io.dir;
          p.shape = add_io_shape(io);
          name_ids[k] = pin_names.intern(c.pin);
        } else {
          if (f & 4) {
            const LefMacro* m = comp_macro_[static_cast<std::size_t>(p.cell)];
            HERMES_DEF_WARN_AT("DEF-0007", nr.line, "component '" + std::string(c.comp) + "' (" + m->name + ") has no pin '" + std::string(c.pin) + "'");
          }
          if (name_ids[k] == kInvalidId) name_ids[k] = pin_names.intern(c.pin);
        }
      }
    }
    if (dropped) {
      // Squeeze out dropped connections (stable).
      std::size_t w = 0;
      for (std::size_t k = 0; k < nconn; ++k) {
        if (flag[k] & 8) continue;
        if (w != k) {
          pins[w] = pins[k];
          name_ids[w] = name_ids[k];
        }
        ++w;
      }
      pins.resize(w);
      name_ids.resize(w);
    }
    pt.lap("special connections");
    const std::size_t np = pins.size();

    // --- Pools: net lists are the pin ranges; cell lists by counting sort.
    std::vector<std::uint32_t> net_size(nn, 0);
    for (std::size_t p = 0; p < np; ++p) ++net_size[static_cast<std::size_t>(pins[p].net)];
    std::vector<Id> net_data(np);
    par::parallel_for(0, np, 65536, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t p = lo; p < hi; ++p) net_data[p] = static_cast<Id>(p);
    });
    DA::net_pins(design_).assign(std::move(net_data), net_size);
    pt.lap("net lists");
    std::vector<std::uint32_t> cell_count(nc, 0);
    std::vector<Id>& io_list = DA::io_pins(design_);
    for (std::size_t p = 0; p < np; ++p) {
      const Id c = pins[p].cell;
      if (c == kInvalidId) {
        io_list.push_back(static_cast<Id>(p));
      } else {
        ++cell_count[static_cast<std::size_t>(c)];
      }
    }
    {
      std::vector<std::uint32_t> fill(nc + 1, 0);
      for (std::size_t c = 0; c < nc; ++c) fill[c + 1] = fill[c] + cell_count[c];
      std::vector<Id> data(fill[nc]);
      for (std::size_t p = 0; p < np; ++p) {
        const Id c = pins[p].cell;
        if (c != kInvalidId) data[fill[static_cast<std::size_t>(c)]++] = static_cast<Id>(p);
      }
      DA::cell_pins(design_).assign(std::move(data), cell_count);
    }
    pt.lap("cell lists");
    (void)dropped;
    rep_.num_pins = np;
    DA::finish(design_);
  }

  // --- Pin shapes: one entry per macro pin and orientation in use, and per
  // different I/O pin.
  std::int32_t routing_layer(std::string_view name) const {
    for (std::size_t i = 0; i < lib_.routing_layers.size(); ++i)
      if (lib_.routing_layers[i].name == name) return static_cast<std::int32_t>(i);
    return -1;
  }
  std::int32_t add_shape(std::vector<PinShapes::Box>& b) {
    if (b.empty()) return -1;
    std::sort(b.begin(), b.end());
    b.erase(std::unique(b.begin(), b.end()), b.end());
    const auto [it, added] = shape_ids_.try_emplace(b, static_cast<std::int32_t>(shapes_.size()));
    if (added) shapes_.add(b);
    return it->second;
  }
  static PinShapes::Box rel_box(Point a, Point b, Point at, std::int32_t layer) {
    const auto i32 = [](Dbu v) { return static_cast<std::int32_t>(v); };
    return {i32(std::min(a.x, b.x) - at.x), i32(std::min(a.y, b.y) - at.y), i32(std::max(a.x, b.x) - at.x),
            i32(std::max(a.y, b.y) - at.y), layer};
  }
  template <class Macros>
  void build_pin_shapes(const Macros& macros) {
    if (lib_.routing_layers.empty()) return;
    std::unordered_map<const LefMacro*, unsigned> used;  // bit per orientation
    for (const LefMacro* m : macros) used.emplace(m, 0u);
    const std::span<const Cell> cells = design_.cells();
    const LefMacro* last = nullptr;
    unsigned* mask = nullptr;
    for (std::size_t i = 0; i < comp_macro_.size(); ++i) {
      if (!comp_macro_[i]) continue;
      if (comp_macro_[i] != last) mask = &used[last = comp_macro_[i]];
      *mask |= 1u << static_cast<unsigned>(cells[i].orient);
    }
    std::vector<PinShapes::Box> b;
    for (const LefMacro* m : macros) {  // in this order: the ids depend on it
      const auto [it, added] = macro_shapes_.try_emplace(m);
      if (!added) continue;
      const Dbu w = um(m->width), h = um(m->height);
      for (unsigned o = 0; o < 8; ++o) {
        if (!(used[m] >> o & 1)) continue;
        auto& ids = it->second[o];
        for (const LefPin& p : m->pins()) {
          const Orient orient = static_cast<Orient>(o);
          const Point at = orient_offset({um(p.x), um(p.y)}, w, h, orient);
          b.clear();
          for (const LefPin::Box& s : p.boxes)
            if (const std::int32_t l = routing_layer(s.layer); l >= 0)
              b.push_back(rel_box(orient_offset({um(s.xlo), um(s.ylo)}, w, h, orient),
                                  orient_offset({um(s.xhi), um(s.yhi)}, w, h, orient), at, l));
          ids.push_back(add_shape(b));
        }
      }
    }
  }
  std::int32_t shape_of(const LefMacro& m, const LefPin& p, Orient o) const {
    const auto it = macro_shapes_.find(&m);
    if (it == macro_shapes_.end()) return -1;
    const auto& ids = it->second[static_cast<std::size_t>(o)];
    const auto i = static_cast<std::size_t>(&p - m.pins().data());
    return i < ids.size() ? ids[i] : -1;
  }
  /// All ordinary standard cells of the LEF, for engines that change cells.
  /// The names and shapes the design does not use yet come after its own.
  std::shared_ptr<const CellLibrary> build_library() {
    using DA = detail::DesignAccess;
    std::vector<const LefMacro*> cells;
    lib_.for_each_macro([&](const LefMacro& m) {
      if (m.cls == "CORE" && m.width > 0 && m.height > 0) cells.push_back(&m);
    });
    if (cells.empty()) return nullptr;
    std::sort(cells.begin(), cells.end(), [](const LefMacro* a, const LefMacro* b) { return a->name < b->name; });
    CellLibrary out;
    std::vector<PinShapes::Box> b;
    for (const LefMacro* m : cells) {
      const Id id = DA::master_names(design_).intern(m->name);
      if (idx(id) >= out.masters.size()) out.masters.resize(idx(id) + 1);
      CellLibrary::Master& x = out.masters[idx(id)];
      const Dbu w = um(m->width), h = um(m->height);
      x.width = w;
      x.height = h;
      x.begin = static_cast<std::uint32_t>(out.pins.size());
      for (const LefPin& p : m->pins()) {
        if (p.use == PinUse::Power || p.use == PinUse::Ground) continue;
        CellLibrary::MasterPin& q = out.pins.emplace_back();
        q.name = DA::pin_names(design_).intern(p.name);
        q.dir = p.dir;
        const Point raw = p.has_shape ? Point{um(p.x), um(p.y)} : Point{um(m->width / 2), um(m->height / 2)};
        for (std::size_t s = 0; s < 4; ++s) {
          const Orient o = CellLibrary::kOrients[s];
          q.at[s] = orient_offset(raw, w, h, o);
          b.clear();
          for (const LefPin::Box& r : p.boxes)
            if (const std::int32_t l = routing_layer(r.layer); l >= 0)
              b.push_back(rel_box(orient_offset({um(r.xlo), um(r.ylo)}, w, h, o), orient_offset({um(r.xhi), um(r.yhi)}, w, h, o), q.at[s], l));
          q.shape[s] = add_shape(b);
        }
      }
      x.end = static_cast<std::uint32_t>(out.pins.size());
    }
    return std::make_shared<const CellLibrary>(std::move(out));
  }
  static std::size_t idx(Id i) { return static_cast<std::size_t>(i); }
  std::int32_t add_io_shape(const IoPin& io) {
    std::vector<PinShapes::Box> b;
    for (const IoPin::Shape& s : io.shapes)
      if (const std::int32_t l = routing_layer(s.layer); l >= 0)
        b.push_back(rel_box({s.box.xlo, s.box.ylo}, {s.box.xhi, s.box.yhi}, io.loc, l));
    return add_shape(b);
  }

  Id net_id(const std::string& name) {
    const Id id = design_.find_net(name);
    return id != kInvalidId ? id : design_.add_net(name);
  }

  void connect_io(const std::string& pin_name, IoPin& io, Id net) {
    if (io.connected) return;
    const Id pin = design_.connect(kInvalidId, net, pin_name, io.loc, io.dir);
    if (const std::int32_t s = add_io_shape(io); s >= 0) detail::DesignAccess::pins(design_)[static_cast<std::size_t>(pin)].shape = s;
    io.connected = true;
    ++rep_.num_pins;
  }

  Design finish() {
    build_netlist();
    PhaseTimer pt(lg_def, std::string(lx_.source()) + " finish");
    // I/O pins whose net is named in PINS but which NETS did not list.
    for (auto& [name, io] : io_pins_) {
      if (!io.connected && !io.net.empty()) connect_io(name, io, net_id(io.net));
    }

    if (have_die_) {
      design_.set_die(die_);
    } else {
      HERMES_DEF_WARN("DEF-0008", "no DIEAREA; using the bounding box of placed objects");
      Rect r{std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::max(),
             std::numeric_limits<Dbu>::min(), std::numeric_limits<Dbu>::min()};
      for (const Cell& c : design_.cells()) {
        const Rect b = c.bbox();
        r = {std::min(r.xlo, b.xlo), std::min(r.ylo, b.ylo), std::max(r.xhi, b.xhi),
             std::max(r.yhi, b.yhi)};
      }
      if (!design_.cells().empty()) design_.set_die(r);
    }

    if (!site_count_.empty()) {
      const auto best = std::max_element(
          site_count_.begin(), site_count_.end(),
          [](const auto& a, const auto& b) { return a.second < b.second; });
      rep_.site_width = best->first.first;
    }
    for (std::size_t i = 0; i < rows_.size(); ++i) rows_[i].site = design_.intern_site_name(row_sites_[i]);
    if (!rows_.empty()) design_.set_rows(std::move(rows_));  // Also sets row height.
    rep_.dbu_per_micron = dbu_;
    design_.set_dbu_per_micron(dbu_);
    if (!lib_.routing_layers.empty() && dbu_ > 0.0) {
      std::vector<RoutingLayer> layers;
      for (const LefLayer& l : lib_.routing_layers) {
        const auto dbu = [&](double um) { return static_cast<Dbu>(std::llround(um * dbu_)); };
        layers.push_back({l.name, l.horizontal ? LayerDir::Horizontal : LayerDir::Vertical, dbu(l.pitch),
                          dbu(l.width), dbu(l.spacing), l.offset < 0 ? Dbu{-1} : dbu(l.offset), l.res_sq,
                          l.cap_area, l.cap_edge, dbu(l.eol_spacing), l.min_area * dbu_ * dbu_,
                          l.special.empty() ? std::string() : "LEF type " + l.special, l.right_way_only});
        read_metal_rules(l, dbu_, layers.back());
      }
      // One that belongs to a component moves with it: used only while that is fixed.
      for (auto& [layer, q] : wire_blockages_)
        std::erase_if(q, [&](const WireBlockage& b) {
          if (b.component.empty()) return false;
          const Id c = design_.find_cell(b.component);
          if (c != kInvalidId && design_.cells()[static_cast<std::size_t>(c)].fixed) return false;
          ++unhandled_blockages_["LAYER of a component that is not fixed"];
          return true;
        });
      std::vector<RoutingBlockage> blocked;
      for (std::size_t i = 0; i < layers.size(); ++i) {
        RoutingLayer& l = layers[i];
        const auto it = wire_blockages_.find(l.name);
        if (it == wire_blockages_.end()) continue;
        const Rect die = design_.die();
        const std::size_t first = blocked.size();
        for (const WireBlockage& b : it->second)
          for (const Rect& r : b.rects) {
            if (r.xlo <= die.xlo && r.ylo <= die.ylo && r.xhi >= die.xhi && r.yhi >= die.yhi) l.reserved = "DEF blockage over the whole die";
            if (r.xhi > r.xlo && r.yhi > r.ylo)
              blocked.push_back({r, static_cast<std::int32_t>(i), b.rule_width >= 0 ? b.rule_width : lib_.obs_min_spacing ? 0 : -1, b.spacing});
          }
        if (!l.reserved.empty()) blocked.resize(first);
      }
      if (!blocked.empty()) design_.set_routing_blockages(std::move(blocked));
      std::vector<TrackGrid> tracks;
      for (const DefTracks& t : def_tracks_)
        for (std::size_t i = 0; i < layers.size(); ++i)
          if (t.layers.empty() || std::find(t.layers.begin(), t.layers.end(), layers[i].name) != t.layers.end()) {
            tracks.push_back(t.grid);
            tracks.back().layer = static_cast<std::int32_t>(i);
          }
      if (!tracks.empty()) design_.set_tracks(std::move(tracks));
      design_.set_routing_layers(std::move(layers));
      auto library = build_library();
      if (shapes_.size() > 0) design_.set_pin_shapes(std::make_shared<const PinShapes>(std::move(shapes_)));
      design_.set_library(std::move(library));
      pg_.spacing = spacing_tables();
      if (!pg_.empty()) {
        std::string no_eol, no_area;
        for (const LefLayer& l : lib_.routing_layers) {
          if (l.eol_spacing <= 0.0) no_eol += ' ' + l.name;
          if (l.min_area <= 0.0) no_area += ' ' + l.name;
        }
        if (!no_eol.empty())
          HERMES_DEF_WARN("DEF-0013", "the LEF has no end-of-line spacing for" + no_eol + ": gaps between PG shapes are checked with the default spacing there");
        if (!no_area.empty())
          HERMES_DEF_WARN("DEF-0014", "the LEF has no minimum area for" + no_area + ": the shortest wire there is taken to be as long as wide");
      }
      if (wires_ && !wires_->empty()) {
        rep_.num_routed_nets = wires_->nets().size();
        for (const PackedWire& w : wires_->data().wires) rep_.num_wires += w.length != PackedWire::kMaxLength;
        rep_.num_vias = wires_->data().vias.size();
        rep_.num_patches = wires_->data().patches.size();
        *opts_.wires = std::make_shared<StoredWires>(std::move(*wires_));
      }
      via_types();
      rep_.num_via_types = via_types_->size();
      design_.set_via_types(std::move(via_types_));
      rep_.num_pg_wires = pg_.wires.size();
      rep_.num_pg_vias = pg_.vias.size();
      if (!pg_.empty()) design_.set_pg(std::make_shared<const PgNetwork>(std::move(pg_)));
    }
    finish_blockages();
    build_edge_rules();
    build_master_shapes();
    design_.compact();
    pt.lap("floorplan");
    return std::move(design_);
  }

  Lexer lx_;
  const LefLibrary& lib_;
  DefReadReport& rep_;
  const DefReadOptions& opts_;

  Design design_;
  double dbu_ = 0.0;
  Rect die_;
  bool have_die_ = false;
  std::vector<const LefMacro*> comp_macro_;
  PinShapes shapes_;
  std::map<std::vector<PinShapes::Box>, std::int32_t> shape_ids_;
  std::unordered_map<const LefMacro*, std::array<std::vector<std::int32_t>, 8>> macro_shapes_;
  StringMap<IoPin> io_pins_;
  std::map<std::pair<Dbu, Dbu>, std::size_t> site_count_;
  std::vector<Row> rows_;
  std::vector<std::string> row_sites_;
  std::vector<CompRec> comps_;
  std::vector<NetRec> nets_;
  struct DefRule {
    struct Layer {
      std::string name;
      Dbu width = 0, spacing = 0;
    };
    std::string name;
    std::vector<Layer> layers;
  };
  std::vector<DefRule> def_rules_;
  std::vector<LefVia> def_vias_;  // DBU
  StringMap<std::size_t> def_via_index_;
  std::shared_ptr<ViaTypes> via_types_;
  std::map<std::pair<std::int32_t, Orient>, std::int32_t> turned_types_;
  std::optional<StoredWires> wires_;  // net = place in nets_, until build_netlist()
  PgNetwork pg_;
  struct DefTracks {
    TrackGrid grid;  // layer not set yet
    std::vector<std::string> layers;
  };
  std::vector<DefTracks> def_tracks_;
  struct WireBlockage {
    std::string component;
    std::vector<Rect> rects;
    Dbu rule_width = -1, spacing = -1;  // -1: not given
  };
  struct PlacementBlockage {
    std::string component;
    std::vector<Rect> rects;
    bool soft = false;
  };
  std::vector<PlacementBlockage> placement_blockages_;
  std::map<std::string, std::size_t> unhandled_blockages_;  // kind -> statements
  std::map<std::string, std::vector<WireBlockage>> wire_blockages_;  // by layer
  StringMap<Id> rule_ids_;  // rule name -> Design::route_rules() index
};

}  // namespace

Design read_def_string(std::string_view text, const LefLibrary& lib, DefReadReport* report,
                       const DefReadOptions& opts, std::string_view source) {
  DefReadReport local;
  DefReadReport& rep = report ? *report : local;
  rep = {};
  if (opts.wires) opts.wires->reset();
  Design d = DefParser(text, source, lib, rep, opts).parse();
  HLOG_INFO(lg_def, "read DEF {}: {} components ({} macros, {} fixed, {} unplaced), {} I/O pins, "
            "{} nets, {} pins, {} rows, {} PG wires, {} PG vias, {} warnings",
            source, rep.num_components, rep.num_macros, rep.num_fixed, rep.num_unplaced,
            rep.num_io_pins, rep.num_nets, rep.num_pins, rep.num_rows, rep.num_pg_wires, rep.num_pg_vias, rep.num_warnings);
  if (rep.num_routed_nets > 0)
    HLOG_INFO(lg_def, "read the wires of {} nets: {} wires, {} vias, {} patches, {:.1f} MB", rep.num_routed_nets, rep.num_wires, rep.num_vias, rep.num_patches,
              static_cast<double>((*opts.wires)->memory_bytes()) / 1e6);
  return d;
}

Design read_def(const std::string& path, const LefLibrary& lib, DefReadReport* report,
                const DefReadOptions& opts) {
  const InputFile f(path);
  return read_def_string(f.text(), lib, report, opts, path);
}

Design read_lef_def(const std::vector<std::string>& lef_paths, const std::string& def_path,
                    DefReadReport* report, const DefReadOptions& opts) {
  LefLibrary lib;
  for (const std::string& p : lef_paths) read_lef(p, lib);
  return read_def(def_path, lib, report, opts);
}

}  // namespace hermes::io

// ---------------------------------------------------------------------------
// DEF writer
// ---------------------------------------------------------------------------

#include "hermes/par/parallel.hpp"

namespace hermes::io {

namespace {

/// f(text, i) for each of n items, in order: formatted in parallel, a few
/// blocks at a time, so that the file is never in memory as a whole.
template <class F>
void write_items(PartFile& file, std::size_t n, F&& f) {
  constexpr std::size_t kItems = 4096;
  const std::size_t blocks = (n + kItems - 1) / kItems;
  std::vector<std::string> text(std::min<std::size_t>(blocks, 8 * static_cast<std::size_t>(par::num_threads())));
  for (std::size_t first = 0; first < blocks; first += text.size()) {
    const std::size_t k = std::min(text.size(), blocks - first);
    par::parallel_for_each(0, k, [&](std::size_t b) {
      text[b].clear();
      const std::size_t lo = (first + b) * kItems, hi = std::min(n, lo + kItems);
      for (std::size_t i = lo; i < hi; ++i) f(text[b], i);
    });
    for (std::size_t b = 0; b < k; ++b) file.write(text[b]);
  }
}

void put_pt(std::string& out, Point p) {
  out += "( ";
  put_int(out, p.x);
  out += ' ';
  put_int(out, p.y);
  out += " )";
}

/// Names and choices for the wires of a DEF.
class WireWriter {
 public:
  WireWriter(const Design& d, const StoredWires& w, bool global) : d_(d), w_(w), global_(global), used_(d.via_types() ? d.via_types()->size() : 0) {
    // Vias of the global router have no type yet: the default one of each cut
    // layer, or the first there is.
    plain_.assign(d.routing_layers().size(), -1);
    for (std::size_t i = 0; i < used_.size(); ++i) {
      const ViaType& t = types()[static_cast<std::int32_t>(i)];
      const std::int32_t lo = t.lower();
      if (t.orient != Orient::N || lo < 0 || t.upper() != lo + 1) continue;
      std::int32_t& p = plain_[static_cast<std::size_t>(lo)];
      if (p < 0 || (t.is_default && !types()[p].is_default)) p = static_cast<std::int32_t>(i);
    }
    par::parallel_for(0, w.data().vias.size(), 1 << 16, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t k = lo; k < hi; ++k) {
        if (!wanted(w.data().via_status[k])) continue;
        const ViaStack& v = w.data().vias[k];
        if (v.type() >= 0 && static_cast<std::size_t>(v.type()) < used_.size()) used_[static_cast<std::size_t>(v.type())].store(1, std::memory_order_relaxed);
        else
          for (std::size_t l = v.lo; l < v.hi; ++l)
            if (plain_[l] >= 0) used_[static_cast<std::size_t>(plain_[l])].store(1, std::memory_order_relaxed);
      }
    });
  }

  /// The VIAS section: the types in use that the LEF does not have.
  std::string vias() const {
    std::string s;
    std::vector<std::uint8_t> done(used_.size(), 0);
    std::size_t n = 0;
    for (std::size_t i = 0; i < used_.size(); ++i) {
      if (used_[i].load() == 0) continue;
      // Turned ones are the type with this name, turned.
      const std::int32_t k = types().find(types()[static_cast<std::int32_t>(i)].name);
      if (k < 0 || done[static_cast<std::size_t>(k)] || types()[k].source == ViaSource::Lef) continue;
      done[static_cast<std::size_t>(k)] = 1;
      const ViaType& t = types()[k];
      ++n;
      s += "- " + t.name;
      const auto rect = [&](const std::string& layer, const Rect& r) {
        s += "\n  + RECT " + layer + ' ';
        put_pt(s, {r.xlo, r.ylo});
        s += ' ';
        put_pt(s, {r.xhi, r.yhi});
      };
      for (const ViaType::Pad& p : t.pads) rect(layer(static_cast<std::size_t>(p.layer)), p.box);
      if (t.cut_layer >= 0)
        for (const Rect& r : t.cuts) rect(types().cut_layers()[static_cast<std::size_t>(t.cut_layer)].name, r);
      s += " ;\n";
    }
    return n == 0 ? std::string() : "\nVIAS " + std::to_string(n) + " ;\n" + s + "END VIAS\n";
  }

  void net(std::string& out, Id n) const {
    const std::size_t i = w_.find(n);
    if (i == StoredWires::kNone) return;
    group(out, i, false);
    group(out, i, true);
  }

  std::size_t left_out() const { return left_out_; }
  std::size_t untyped() const { return untyped_; }

 private:
  const ViaTypes& types() const { return *d_.via_types(); }
  const std::string& layer(std::size_t l) const { return d_.routing_layers()[l].name; }
  bool wanted(WireStatus s) const { return s != WireStatus::Global || global_; }

  /// The kept or the other wires of a net.
  void group(std::string& out, std::size_t i, bool kept) const {
    bool first = true;
    const Point o = w_.from();
    const auto start = [&](std::size_t l) {
      out += first ? kept ? "\n  + FIXED " : "\n  + ROUTED " : "\n    NEW ";
      out += layer(l);
      out += ' ';
      first = false;
    };
    const auto point = [&](Point p, const Point* prev, std::int32_t beyond) {
      out += "( ";
      if (prev && prev->x == p.x) out += '*';
      else put_int(out, p.x);
      out += ' ';
      if (prev && prev->y == p.y && prev->x != p.x) out += '*';
      else put_int(out, p.y);
      if (beyond != WireForm::kHalfWidth) {
        out += ' ';
        put_int(out, beyond);
      }
      out += " )";
    };
    std::size_t skipped = 0;
    w_.each(
        i,
        [&](const WireShape& w, WireStatus s, const WireForm& f) {
          if (!wanted(s)) return void(++skipped);
          if (wire_kept(s) != kept) return;
          start(w.layer);
          if (f.rule == kInvalidId) {
            out += "TAPER ";
          } else if (f.rule >= 0) {
            out += "TAPERRULE ";
            out += d_.route_rules()[static_cast<std::size_t>(f.rule)].name;
            out += ' ';
          }
          const Point a{o.x + w.x, o.y + w.y}, b{o.x + w.x1(), o.y + w.y1()};
          point(a, nullptr, f.beyond_lo);
          out += ' ';
          point(b, &a, f.beyond_hi);
        },
        [&](const ViaStack& v, WireStatus s) {
          if (!wanted(s)) return void(++skipped);
          if (wire_kept(s) != kept) return;
          const auto put = [&](std::size_t l, std::int32_t type) {
            const ViaType& t = types()[type];
            start(l);
            put_pt(out, {o.x + v.x, o.y + v.y});
            out += ' ';
            out += t.name;
            if (t.orient != Orient::N) {
              out += ' ';
              out += orient_name(t.orient);
            }
          };
          if (v.type() >= 0 && static_cast<std::size_t>(v.type()) < used_.size()) return put(v.lo, v.type());
          for (std::size_t l = v.lo; l < v.hi; ++l) {
            if (plain_[l] >= 0) put(l, plain_[l]);
            else untyped_.fetch_add(1, std::memory_order_relaxed);
          }
        });
    for (const WirePatch& p : w_.patches(i)) {
      if (!wanted(p.status) || wire_kept(p.status) != kept) continue;
      start(p.layer);
      put_pt(out, {o.x + p.x, o.y + p.y});
      out += " RECT (";
      for (const std::int32_t v : {p.xlo, p.ylo, p.xhi, p.yhi}) {
        out += ' ';
        put_int(out, v);
      }
      out += " )";
    }
    if (!kept) left_out_.fetch_add(skipped, std::memory_order_relaxed);
  }

  const Design& d_;
  const StoredWires& w_;
  bool global_;
  std::vector<std::atomic<std::uint8_t>> used_;  // [via type]
  std::vector<std::int32_t> plain_;              // [lower layer]
  mutable std::atomic<std::size_t> left_out_{0}, untyped_{0};
};

}  // namespace

void write_def(const Design& d, const std::string& path, const DefWriteOptions& opts) {
  PartFile file(path);
  std::optional<WireWriter> wires;
  if (opts.wires && opts.nets) {
    if (d.routing_layers().empty()) HLOG_WARN(lg_def, "write_def: no wires written, for the design has no named layers");
    else wires.emplace(d, *opts.wires, opts.global_wires);
  }
  std::string head;
  head += "VERSION 5.8 ;\nDIVIDERCHAR \"/\" ;\nBUSBITCHARS \"[]\" ;\nDESIGN ";
  head += d.name();
  head += " ;\nUNITS DISTANCE MICRONS ";
  put_double(head, d.dbu_per_micron() > 0 ? d.dbu_per_micron() : 1000.0);
  head += " ;\n\nDIEAREA ";
  put_pt(head, {d.die().xlo, d.die().ylo});
  head += ' ';
  put_pt(head, {d.die().xhi, d.die().yhi});
  head += " ;\n\n";
  std::size_t ri = 0;
  for (const Row& r : d.rows()) {
    head += "ROW ROW_";
    put_int(head, static_cast<long long>(ri++));
    head += ' ';
    const std::string_view site = d.site_name(r.site);
    head += site.empty() ? std::string_view("core") : site;
    head += ' ';
    put_int(head, r.origin.x);
    head += ' ';
    put_int(head, r.origin.y);
    head += ' ';
    head += orient_name(r.orient);
    head += " DO ";
    put_int(head, r.num_sites);
    head += " BY 1 STEP ";
    put_int(head, r.site_step);
    head += " 0 ;\n";
  }
  for (const TrackGrid& t : d.tracks()) {
    head += t.dir == LayerDir::Vertical ? "TRACKS X " : "TRACKS Y ";
    put_int(head, t.start);
    head += " DO ";
    put_int(head, t.count);
    head += " STEP ";
    put_int(head, t.step);
    head += " LAYER ";
    head += d.routing_layers()[static_cast<std::size_t>(t.layer)].name;
    head += " ;\n";
  }
  if (const auto own = std::count_if(d.route_rules().begin(), d.route_rules().end(),
                                     [](const RouteRule& r) { return !r.from_lef; })) {
    head += "\nNONDEFAULTRULES ";
    put_int(head, static_cast<long long>(own));
    head += " ;\n";
    for (const RouteRule& r : d.route_rules()) {
      if (r.from_lef) continue;
      head += "- ";
      head += r.name;
      const auto at = [](const std::vector<Dbu>& v, std::size_t i) { return i < v.size() ? v[i] : Dbu{0}; };
      for (std::size_t i = 0; i < d.routing_layers().size(); ++i) {
        const RoutingLayer& l = d.routing_layers()[i];
        const Dbu w = at(r.width, i), s = at(r.spacing, i);
        if (w <= 0 && s <= 0) continue;
        head += "\n  + LAYER ";
        head += l.name;
        head += " WIDTH ";
        put_int(head, w > 0 ? w : l.width);
        if (s > 0) {
          head += " SPACING ";
          put_int(head, s);
        }
      }
      head += " ;\n";
    }
    head += "END NONDEFAULTRULES\n";
  }
  if (wires) head += wires->vias();
  std::size_t live = 0;
  for (const Cell& c : d.cells()) live += !c.removed;
  head += "\nCOMPONENTS ";
  put_int(head, static_cast<long long>(live));
  head += " ;\n";
  file.write(head);

  std::atomic<std::size_t> no_master{0};
  write_items(file, d.num_cells(), [&](std::string& out, std::size_t i) {
    const Cell& c = d.cells()[i];
    if (c.removed) return;
    out += "- ";
    out += d.cell_name(static_cast<Id>(i));
    out += ' ';
    const std::string_view m = d.cell_master(static_cast<Id>(i));
    if (m.empty()) {
      no_master.fetch_add(1, std::memory_order_relaxed);
      const bool rot = swaps_xy(c.orient);
      out += opts.missing_master_prefix;
      put_int(out, rot ? c.height : c.width);
      out += 'x';
      put_int(out, rot ? c.width : c.height);
    } else {
      out += m;
    }
    if (c.fixed) {
      out += " + FIXED ";
    } else if (c.placed) {
      out += " + PLACED ";
    } else {
      out += " + UNPLACED ;\n";
      return;
    }
    put_pt(out, c.loc);
    out += ' ';
    out += orient_name(c.orient);
    out += " ;\n";
  });

  std::string mid = "END COMPONENTS\n\n";
  std::size_t nio = 0;
  for (Id p : d.io_pins()) nio += d.pin(p).net != kInvalidId;
  mid += "PINS ";
  put_int(mid, static_cast<long long>(nio));
  mid += " ;\n";
  for (Id pid : d.io_pins()) {
    const Pin& p = d.pin(pid);
    if (p.net == kInvalidId) continue;
    mid += "- ";
    mid += d.pin_name(pid);
    mid += " + NET ";
    mid += d.net_name(p.net);
    // Stored from the net's side: a chip input drives its net.
    mid += p.dir == PinDir::Output ? " + DIRECTION INPUT" : p.dir == PinDir::Input ? " + DIRECTION OUTPUT" : " + DIRECTION INOUT";
    mid += " + USE SIGNAL";
    if (d.pin_shapes()) {
      // The reader takes the center of the first shape as the location.
      const auto boxes = d.pin_shapes()->of(p.shape);
      std::vector<PinShapes::Box> b(boxes.begin(), boxes.end());
      std::stable_partition(b.begin(), b.end(), [](const PinShapes::Box& q) { return (q.xlo + q.xhi) / 2 == 0 && (q.ylo + q.yhi) / 2 == 0; });
      for (const PinShapes::Box& q : b) {
        mid += " + LAYER " + d.routing_layers()[static_cast<std::size_t>(q.layer)].name + ' ';
        put_pt(mid, {q.xlo, q.ylo});
        mid += ' ';
        put_pt(mid, {q.xhi, q.yhi});
      }
    }
    mid += " + PLACED ";
    put_pt(mid, p.offset);
    mid += " N ;\n";
  }
  mid += "END PINS\n\n";
  file.write(mid);

  if (opts.nets) {
    std::size_t live_nets = 0;
    for (const Net& n : d.nets()) live_nets += !n.removed;
    std::string nh = "NETS ";
    put_int(nh, static_cast<long long>(live_nets));
    nh += " ;\n";
    file.write(nh);
    write_items(file, d.num_nets(), [&](std::string& out, std::size_t n) {
      const Net& net = d.nets()[n];
      if (net.removed) return;
      out += "- ";
      out += d.net_name(static_cast<Id>(n));
      int k = 0;
      for (Id pid : d.net_pins(static_cast<Id>(n))) {
        const Pin& p = d.pin(pid);
        out += (++k % 6 == 0) ? "\n  ( " : " ( ";
        if (p.cell == kInvalidId) {
          out += "PIN";
        } else {
          out += d.cell_name(p.cell);
        }
        out += ' ';
        out += d.pin_name(pid);
        out += " )";
      }
      if (net.weight != 1.0) {
        out += " + WEIGHT ";
        put_int(out, std::llround(net.weight));
      }
      if (net.rule != kInvalidId) {
        out += " + NONDEFAULTRULE ";
        out += d.route_rules()[static_cast<std::size_t>(net.rule)].name;
      }
      if (wires) wires->net(out, static_cast<Id>(n));
      out += " ;\n";
    });
    file.write("END NETS\n\n");
  }
  file.write("END DESIGN\n");
  file.close();
  if (no_master) {
    HLOG_INFO(lg_def, "write_def: {} cells had no master; wrote {}<w>x<h> names", no_master.load(),
              opts.missing_master_prefix);
  }
  if (wires && wires->left_out() > 0)
    HLOG_INFO(lg_def, "write_def: {} wires and vias of the global router are not in the DEF: only detailed and fixed ones are (io.user.def.global_wires writes them, too)", wires->left_out());
  if (wires && wires->untyped() > 0) HLOG_WARN_ID(lg_def, "DEF-0026", "write_def: {} vias left out: the design has no via type for their layers", wires->untyped());
  HLOG_INFO(lg_def, "wrote DEF {} ({} components, {} nets)", path, live, d.num_nets());
}

}  // namespace hermes::io
