#pragma once

// As much Tcl as constraint files use: commands, variables, lists, expr,
// foreach and if. Every other command goes to the handler of the reader.

#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace hermes {

class Tcl {
 public:
  using Words = std::vector<std::string>;
  /// Runs a command that is not part of Tcl; words[0] is its name.
  using Handler = std::function<std::string(const Words&)>;

  Tcl(std::string file, Handler h) : file_(std::move(file)), handler_(std::move(h)) {}

  /// Runs a file. Errors become io::ParseError with file and line.
  void run(std::string_view text);
  int line() const { return line_; }

  static Words list(std::string_view text);
  static std::string quote(const std::string& word);

 private:
  std::string eval(std::string_view text, bool top);
  std::string call(const Words& w);
  /// Text with $variables and [commands] replaced, from s[p] up to `end`.
  std::string substitute(std::string_view s, std::size_t& p, char end);
  void substitute_one(std::string_view s, std::size_t& p, std::string& out);
  std::string expr(std::string_view text);

  std::string file_;
  Handler handler_;
  std::map<std::string, std::string> vars_;
  int line_ = 1;
};

}  // namespace hermes
