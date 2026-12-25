#pragma once

// How a tool defines its options, in its own source file:
//
//   const OptionArea<GlobalRouterOptions> kOptions("gr", "Global router", 20, [](auto& o) {
//     using R = GlobalRouterOptions;
//     o.user("max_iterations", &R::max_iterations, "Most rip-up and reroute iterations", at_least(0));
//     o.debug("local_rrr", &R::local_rrr, "Reroute only the part of a net near overflow");
//     o.priv("bend_cost", &R::bend_cost, "Pattern routing cost per bend", at_least(0));
//   });
//
// That is all: the option file, the command line, the console and the
// generated option file know them, and the tool's struct with the values is
// config.of<GlobalRouterOptions>(). Defaults are the struct's own. The area
// must be in a source file that is always linked with the tool (its .cpp).

#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "hermes/config/config.hpp"

namespace hermes {

/// A value as written: plain or quoted text, or a list (nested lists are flat).
struct OptionValue {
  std::string text;
  bool quoted = false;
  bool list = false;
  std::vector<std::string> items;

  // Each throws ConfigError if the value is something else.
  const std::string& as_text() const;
  bool as_bool() const;
  double as_number() const;
  /// Plain text counts as items with commas between them.
  std::vector<std::string> as_items() const;
  static double number(const std::string& text);
};

struct OptionRange {
  double lo = -std::numeric_limits<double>::infinity(), hi = std::numeric_limits<double>::infinity();
  bool above_lo = false;  ///< lo itself is not allowed.
  std::string text() const;
  void check(double v, const std::string& as_written) const;
};
constexpr OptionRange at_least(double lo) { return {lo}; }
constexpr OptionRange above(double lo) { return {lo, std::numeric_limits<double>::infinity(), true}; }

std::string quote_option(std::string_view text);
std::string list_option(const std::vector<std::string>& texts);

struct OptionDef {
  OptionInfo info;
  int rank = 0;
  std::function<void(Config&, const OptionValue&)> set;  ///< Throws ConfigError without the option's name.
  std::function<std::string(const Config&)> get;

  OptionDef& startup_only() {
    info.startup_only = true;
    return *this;
  }
  OptionDef& shorts(std::vector<std::string> names) {
    info.shorts = std::move(names);
    return *this;
  }
};

namespace detail {
void register_options(std::vector<OptionDef> defs);
}

/// One area of options, kept in the struct T. `rank` orders the listing.
template <class T>
class OptionArea {
 public:
  template <class Fn>
  OptionArea(std::string area, std::string title, int rank, Fn&& define)
      : area_(std::move(area)), title_(std::move(title)), rank_(rank) {
    defs_.reserve(64);
    define(*this);
    detail::register_options(std::move(defs_));
  }

  template <class M, class C>
  OptionDef& user(const char* name, M C::*field, const char* help, OptionRange r = {}) {
    return field_option(OptionLevel::User, name, field, help, r);
  }
  template <class M, class C>
  OptionDef& debug(const char* name, M C::*field, const char* help, OptionRange r = {}) {
    return field_option(OptionLevel::Debug, name, field, help, r);
  }
  template <class M, class C>
  OptionDef& priv(const char* name, M C::*field, const char* help, OptionRange r = {}) {
    return field_option(OptionLevel::Private, name, field, help, r);
  }
  /// Anything else: `set(T&, const OptionValue&)`, `get(const T&) -> std::string`.
  template <class Set, class Get>
  OptionDef& custom(OptionLevel level, const char* name, const char* type, Set set, Get get, const char* help) {
    OptionDef d;
    d.info.type = type;
    d.set = [set](Config& c, const OptionValue& v) {
      T next = c.of<T>();
      set(next, v);  // May throw: then nothing changed.
      c.edit<T>() = std::move(next);
    };
    d.get = [get](const Config& c) { return get(c.of<T>()); };
    d.info.area = area_;
    d.info.title = title_;
    d.info.level = level;
    d.info.name = area_ + (level == OptionLevel::User ? ".user." : level == OptionLevel::Debug ? ".debug." : ".private.") + name;
    d.info.help = help;
    d.rank = rank_;
    defs_.push_back(std::move(d));
    return defs_.back();
  }

 private:
  template <class M, class C>
  OptionDef& field_option(OptionLevel level, const char* name, M C::*f, const char* help, OptionRange r) {
    static_assert(std::is_base_of_v<C, T>);
    if constexpr (std::is_same_v<M, bool>) {
      return custom(
          level, name, "true/false", [f](T& o, const OptionValue& v) { o.*f = v.as_bool(); },
          [f](const T& o) { return std::string(o.*f ? "true" : "false"); }, help);
    } else if constexpr (std::is_same_v<M, std::string>) {
      return custom(
          level, name, "text", [f](T& o, const OptionValue& v) { o.*f = v.as_text(); },
          [f](const T& o) { return quote_option(o.*f); }, help);
    } else if constexpr (std::is_same_v<M, std::vector<std::string>>) {
      return custom(
          level, name, "list", [f](T& o, const OptionValue& v) { o.*f = v.as_items(); },
          [f](const T& o) { return list_option(o.*f); }, help);
    } else {
      static_assert(std::is_arithmetic_v<M>, "use custom()");
      OptionDef& d = custom(
          level, name, std::is_integral_v<M> ? "whole number" : "number",
          [f, r](T& o, const OptionValue& v) {
            const double x = v.as_number();
            r.check(x, v.text);
            if constexpr (std::is_integral_v<M>) {
              if (x != std::floor(x)) throw ConfigError("expected a whole number, got '" + v.text + "'");
              if (x < static_cast<double>(std::numeric_limits<M>::min()) || x > static_cast<double>(std::numeric_limits<M>::max()))
                throw ConfigError(v.text + " is out of range");
            }
            o.*f = static_cast<M>(x);
          },
          [f](const T& o) { return std::format("{}", o.*f); }, help);
      d.info.range = r.text();
      return d;
    }
  }

  std::string area_, title_;
  int rank_;
  std::vector<OptionDef> defs_;
};

}  // namespace hermes
