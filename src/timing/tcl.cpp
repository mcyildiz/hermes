#include "timing/tcl.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>
#include <stdexcept>

#include "hermes/io/common.hpp"

namespace hermes {

namespace {

bool blank(char c) { return c == ' ' || c == '\t' || c == '\r'; }

/// The text up to the brace or bracket that closes the one at s[p]; p ends behind it.
std::string_view enclosed(std::string_view s, std::size_t& p) {
  const char open = s[p], close = open == '{' ? '}' : ']';
  const std::size_t b = ++p;
  for (int depth = 1; p < s.size(); ++p) {
    if (s[p] == '\\') ++p;
    else if (s[p] == open) ++depth;
    else if (s[p] == close && --depth == 0) return s.substr(b, p++ - b);
  }
  throw std::runtime_error(std::string("no closing '") + close + "'");
}

/// Arithmetic on numbers (and == and != on text).
class Expr {
 public:
  explicit Expr(std::string_view s) : s_(s) {}
  std::string run() {
    const std::string v = choice();
    skip();
    if (p_ < s_.size()) bad();
    return v;
  }

 private:
  [[noreturn]] void bad() const { throw std::runtime_error("cannot evaluate '" + std::string(s_) + "'"); }
  void skip() {
    while (p_ < s_.size() && (blank(s_[p_]) || s_[p_] == '\n')) ++p_;
  }
  bool take(std::string_view t) {
    skip();
    if (s_.substr(p_, t.size()) != t) return false;
    p_ += t.size();
    return true;
  }
  static double num(const std::string& v) {
    double d = 0;
    if (!io::parse_double(v, d)) throw std::runtime_error("expected a number, got '" + v + "'");
    return d;
  }
  static std::string text(double d) { return std::format("{}", d); }

  std::string choice() {
    const std::string c = either();
    if (!take("?")) return c;
    const std::string a = choice();
    if (!take(":")) bad();
    const std::string b = choice();
    return num(c) != 0 ? a : b;
  }
  std::string either() {
    std::string a = both();
    while (take("||")) {
      const std::string b = both();
      a = num(a) != 0 || num(b) != 0 ? "1" : "0";
    }
    return a;
  }
  std::string both() {
    std::string a = compare();
    while (take("&&")) {
      const std::string b = compare();
      a = num(a) != 0 && num(b) != 0 ? "1" : "0";
    }
    return a;
  }
  std::string compare() {
    std::string a = sum();
    for (const std::string_view op : {"==", "!=", "<=", ">=", "<", ">"}) {
      if (!take(op)) continue;
      const std::string b = sum();
      double x = 0, y = 0;
      bool r;
      if (io::parse_double(a, x) && io::parse_double(b, y))
        r = op == "==" ? x == y : op == "!=" ? x != y : op == "<=" ? x <= y : op == ">=" ? x >= y : op == "<" ? x < y : x > y;
      else if (op == "==" || op == "!=") r = (a == b) == (op == "==");
      else bad();
      return r ? "1" : "0";
    }
    return a;
  }
  std::string sum() {
    std::string a = product();
    while (true) {
      if (take("+")) a = text(num(a) + num(product()));
      else if (take("-")) a = text(num(a) - num(product()));
      else return a;
    }
  }
  std::string product() {
    std::string a = unary();
    while (true) {
      if (take("*")) {
        a = text(num(a) * num(unary()));
      } else if (take("/")) {
        const double d = num(unary());
        if (d == 0) throw std::runtime_error("division by zero");
        a = text(num(a) / d);
      } else {
        return a;
      }
    }
  }
  std::string unary() {
    if (take("-")) return text(-num(unary()));
    if (take("+")) return unary();
    if (take("!")) return num(unary()) == 0 ? "1" : "0";
    if (take("(")) {
      std::string v = choice();
      if (!take(")")) bad();
      return v;
    }
    skip();
    if (p_ < s_.size() && (s_[p_] == '"' || s_[p_] == '{')) {
      const char close = s_[p_] == '"' ? '"' : '}';
      const std::size_t e = s_.find(close, p_ + 1);
      if (e == std::string_view::npos) bad();
      std::string v(s_.substr(p_ + 1, e - p_ - 1));
      p_ = e + 1;
      return v;
    }
    const std::size_t b = p_;
    while (p_ < s_.size() && (std::isalnum(static_cast<unsigned char>(s_[p_])) || s_[p_] == '.' || s_[p_] == '_' ||
                              ((s_[p_] == '-' || s_[p_] == '+') && p_ > b && (s_[p_ - 1] == 'e' || s_[p_ - 1] == 'E') &&
                               std::isdigit(static_cast<unsigned char>(s_[b])))))
      ++p_;
    std::string w(s_.substr(b, p_ - b));
    if (w.empty()) bad();
    if (!take("(")) return w;
    std::vector<double> a{num(choice())};
    while (take(",")) a.push_back(num(choice()));
    if (!take(")")) bad();
    if (w == "min") return text(*std::min_element(a.begin(), a.end()));
    if (w == "max") return text(*std::max_element(a.begin(), a.end()));
    if (w == "abs") return text(std::fabs(a[0]));
    if (w == "round") return text(std::round(a[0]));
    if (w == "int") return text(std::trunc(a[0]));
    if (w == "ceil") return text(std::ceil(a[0]));
    if (w == "floor") return text(std::floor(a[0]));
    if (w == "double") return text(a[0]);
    if (w == "sqrt") return text(std::sqrt(a[0]));
    if (w == "pow" && a.size() == 2) return text(std::pow(a[0], a[1]));
    bad();
  }

  std::string_view s_;
  std::size_t p_ = 0;
};

}  // namespace

Tcl::Words Tcl::list(std::string_view s) {
  Words w;
  std::size_t p = 0;
  while (true) {
    while (p < s.size() && (blank(s[p]) || s[p] == '\n')) ++p;
    if (p >= s.size()) return w;
    if (s[p] == '{') {
      w.emplace_back(enclosed(s, p));
      continue;
    }
    std::string x;
    while (p < s.size() && !blank(s[p]) && s[p] != '\n') {
      if (s[p] == '\\' && p + 1 < s.size()) x += s[p++];  // kept: part of a name
      x += s[p++];
    }
    w.push_back(std::move(x));
  }
}

std::string Tcl::quote(const std::string& w) {
  return w.empty() || w.find_first_of(" \t\n;") != std::string::npos ? "{" + w + "}" : w;
}

void Tcl::substitute_one(std::string_view s, std::size_t& p, std::string& out) {
  if (s[p] == '[') {
    out += eval(enclosed(s, p), false);
  } else if (s[p] == '$') {
    std::string name;
    if (++p < s.size() && s[p] == '{') {
      name = std::string(enclosed(s, p));
    } else {
      while (p < s.size() && (std::isalnum(static_cast<unsigned char>(s[p])) || s[p] == '_' || s[p] == ':')) name += s[p++];
      if (p < s.size() && s[p] == '(') {
        const std::size_t e = s.find(')', p);
        if (e == std::string_view::npos) throw std::runtime_error("no closing ')'");
        name += s.substr(p, e + 1 - p);
        p = e + 1;
      }
    }
    if (name.starts_with("::")) name.erase(0, 2);
    if (name.starts_with("env(") && !vars_.count(name)) {
      const char* v = std::getenv(name.substr(4, name.size() - 5).c_str());
      if (!v) throw std::runtime_error("environment variable " + name.substr(4, name.size() - 5) + " is not set");
      out += v;
      return;
    }
    const auto it = vars_.find(name);
    if (it == vars_.end()) throw std::runtime_error("no variable '" + name + "'");
    out += it->second;
  } else if (s[p] == '\\' && p + 1 < s.size()) {
    if (s[p + 1] == '\n') {
      out += ' ';
    } else {
      out += '\\';  // kept: part of a name
      out += s[p + 1];
    }
    p += 2;
  } else {
    out += s[p++];
  }
}

std::string Tcl::substitute(std::string_view s, std::size_t& p, char end) {
  std::string out;
  while (p < s.size() && s[p] != end) substitute_one(s, p, out);
  return out;
}

std::string Tcl::expr(std::string_view text) {
  std::size_t p = 0;
  return Expr(substitute(text, p, '\0')).run();
}

std::string Tcl::eval(std::string_view s, bool top) {
  std::size_t p = 0, counted = 0;
  std::string result;
  while (p < s.size()) {
    while (p < s.size() && (blank(s[p]) || s[p] == '\n' || s[p] == ';')) ++p;
    if (p >= s.size()) break;
    if (top) {
      line_ += static_cast<int>(std::count(s.begin() + static_cast<std::ptrdiff_t>(counted), s.begin() + static_cast<std::ptrdiff_t>(p), '\n'));
      counted = p;
    }
    if (s[p] == '#') {
      while (p < s.size() && s[p] != '\n') p += s[p] == '\\' && p + 1 < s.size() ? 2 : 1;
      continue;
    }
    Words w;
    while (p < s.size() && s[p] != '\n' && s[p] != ';') {
      if (blank(s[p])) {
        ++p;
      } else if (s[p] == '\\' && p + 1 < s.size() && s[p + 1] == '\n') {
        p += 2;
      } else if (s[p] == '{') {
        w.emplace_back(enclosed(s, p));
      } else if (s[p] == '"') {
        w.push_back(substitute(s, ++p, '"'));
        if (p >= s.size()) throw std::runtime_error("no closing '\"'");
        ++p;
      } else {
        std::string x;
        while (p < s.size() && !blank(s[p]) && s[p] != '\n' && s[p] != ';' && !(s[p] == '\\' && p + 1 < s.size() && s[p + 1] == '\n'))
          substitute_one(s, p, x);
        w.push_back(std::move(x));
      }
    }
    result = call(w);
  }
  return result;
}

std::string Tcl::call(const Words& w) {
  const std::string& c = w[0];
  const auto need = [&](std::size_t lo, std::size_t hi) {
    if (w.size() < lo || w.size() > hi) throw std::runtime_error("wrong number of arguments for '" + c + "'");
  };
  if (c == "set") {
    need(2, 3);
    std::string name = w[1].starts_with("::") ? w[1].substr(2) : w[1];
    if (w.size() == 3) return vars_[name] = w[2];
    const auto it = vars_.find(name);
    if (it == vars_.end()) throw std::runtime_error("no variable '" + name + "'");
    return it->second;
  }
  if (c == "expr") {
    std::string t;
    for (std::size_t i = 1; i < w.size(); ++i) t += w[i] + " ";
    return expr(t);
  }
  if (c == "list" || c == "concat") {
    std::string t;
    for (std::size_t i = 1; i < w.size(); ++i) t += (t.empty() ? "" : " ") + (c == "list" ? quote(w[i]) : w[i]);
    return t;
  }
  if (c == "lindex") {
    need(3, 3);
    const Words l = list(w[1]);
    const double i = std::atof(w[2].c_str());
    return i >= 0 && i < static_cast<double>(l.size()) ? l[static_cast<std::size_t>(i)] : "";
  }
  if (c == "llength") {
    need(2, 2);
    return std::to_string(list(w[1]).size());
  }
  if (c == "foreach") {
    need(4, 4);
    for (const std::string& x : list(w[2])) {
      vars_[w[1]] = x;
      eval(w[3], false);
    }
    return {};
  }
  if (c == "if") {
    std::size_t i = 1;
    while (i < w.size()) {
      if (w[i] == "else") return i + 1 < w.size() ? eval(w[i + 1], false) : std::string();
      if (w[i] == "elseif") ++i;
      if (i + 1 >= w.size()) throw std::runtime_error("'if' without a body");
      const std::string v = expr(w[i]);
      if (v != "0" && v != "false") return eval(w[i + 1], false);
      i += 2;
      if (i < w.size() && w[i] != "else" && w[i] != "elseif") return eval(w[i], false);
    }
    return {};
  }
  if (c == "puts") return {};
  return handler_(w);
}

void Tcl::run(std::string_view text) {
  line_ = 1;
  try {
    eval(text, true);
  } catch (const io::ParseError&) {
    throw;
  } catch (const std::exception& e) {
    throw io::ParseError(file_ + ":" + std::to_string(line_) + ": " + e.what());
  }
}

}  // namespace hermes
