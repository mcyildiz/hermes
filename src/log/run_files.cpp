#include "hermes/log/run_files.hpp"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <system_error>

#include <sys/stat.h>
#include <unistd.h>

namespace hermes::log {

namespace fs = std::filesystem;

namespace {

std::string stamp(std::time_t t) {
  std::tm tm{};
  localtime_r(&t, &tm);
  char s[32];
  std::strftime(s, sizeof s, "%Y-%m-%d_%H-%M-%S", &tm);
  return s;
}

/// "log/a.b.log" + "X" -> "log/a.b.X.log"
fs::path with_tag(const fs::path& p, const std::string& tag) {
  fs::path out = p;
  out.replace_filename(p.stem().string() + "." + tag + p.extension().string());
  return out;
}

/// A link made by an earlier run: it names a file next to it, "a.b.<...>.log".
bool is_our_link(const fs::path& p) {
  std::error_code ec;
  const fs::path to = fs::read_symlink(p, ec);
  return !ec && !to.has_parent_path() && to.extension() == p.extension() &&
         to.string().starts_with(p.stem().string() + ".");
}

}  // namespace

RunFile run_file(const std::string& configured) {
  // One time for the process, so the text and JSON files of a run match.
  static const std::time_t start = std::time(nullptr);
  RunFile r{configured, false};
  const fs::path p(configured);
  if (!p.has_filename()) return r;  // Opening it reports the error.
  std::error_code ec;
  const fs::file_status st = fs::symlink_status(p, ec);
  // Devices, pipes and links somebody else made (/dev/stdout) are used as they are.
  if (fs::is_symlink(st) ? !is_our_link(p) : fs::exists(st) && !fs::is_regular_file(st)) return r;
  r.path = with_tag(p, stamp(start) + "_p" + std::to_string(getpid())).string();
  r.link = true;
  return r;
}

std::string link_newest(const std::string& configured, const std::string& target) {
  const fs::path p(configured);
  std::error_code ec;
  if (fs::is_regular_file(fs::symlink_status(p, ec))) {
    // A log from before every run had its own file: keep it, dated by its last write.
    struct stat sb{};
    if (::stat(p.c_str(), &sb) != 0) return "cannot read " + configured;
    const fs::path kept = with_tag(p, stamp(sb.st_mtime));
    // A second name for the same file: never overwrites, and safe when several runs start at once.
    fs::create_hard_link(p, kept, ec);
    std::error_code ec2;
    if (ec && fs::is_regular_file(fs::symlink_status(p, ec2)) && !fs::equivalent(p, kept, ec2)) {
      return "cannot keep the older " + configured + " as " + kept.string() + ": " + ec.message();
    }
  }
  // Replaced in one step, so the name never disappears for a reader or another run.
  const fs::path tmp = p.string() + ".p" + std::to_string(getpid()) + ".tmp";
  fs::remove(tmp, ec);
  fs::create_symlink(fs::path(target).filename(), tmp, ec);
  if (!ec) fs::rename(tmp, p, ec);
  if (!ec) return {};
  const std::string why = ec.message();
  fs::remove(tmp, ec);
  return "cannot link " + configured + ": " + why;
}

}  // namespace hermes::log
