// Options: the file format and its errors, names and levels, order of
// sources, the command line, the generated file, and the console commands.

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include <unistd.h>

#include "gui/scene/commands.hpp"
#include "gui/scene/session.hpp"
#include "hermes/config/config.hpp"
#include "hermes/db/synthetic.hpp"
#include "hermes/log/log_options.hpp"
#include "hermes/log/run_files.hpp"
#include "hermes/log/sinks.hpp"
#include "hermes/place/placement_options.hpp"
#include "hermes/track/run_tracker.hpp"

using namespace hermes;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                          \
    }                                                                        \
  } while (0)

bool has(const std::string& s, const std::string& part) {
  if (s.find(part) != std::string::npos) return true;
  std::fprintf(stderr, "  '%s' is not in:\n%s\n", part.c_str(), s.c_str());
  return false;
}

template <class Fn>
std::string error_of(Fn&& fn) {
  try {
    fn();
  } catch (const ConfigError& e) {
    return e.what();
  }
  return "(no error)";
}

std::string file_error(const std::string& text) {
  return error_of([&] { Config().read_text(text, "t.cfg"); });
}

void test_names() {
  std::set<std::string> areas;
  for (const OptionInfo& o : Config::options()) {
    areas.insert(o.area);
    const std::string level = o.level == OptionLevel::User ? ".user." : o.level == OptionLevel::Debug ? ".debug." : ".private.";
    CHECK(o.name.starts_with(o.area + level));
    CHECK(!o.help.empty());
    Config c;
    c.set(o.name, o.default_value, "test");  // Every default is a valid value and reads back.
    CHECK(c.get(o.name) == o.default_value);
    CHECK(c.origin(o.name) == "test");
  }
  CHECK((areas == std::set<std::string>{"pl", "gr", "db.model", "sta", "opt", "flow", "qor", "gui", "log", "track", "io", "run", "via"}));
}

void test_defaults() {
  // No option changes what the engines do by default.
  const Config c;
  const PlacerOptions a = c.of<PlacementOptions>().placer(1000), b;
  CHECK(a.target_density == b.target_density && a.padding_sites == b.padding_sites && a.seed == b.seed);
  CHECK(a.density_regions.empty());
  CHECK(c.of<GlobalRouterOptions>() == GlobalRouterOptions{});
  const FlowOptions f = flow_options(c, 1000), g;
  CHECK(flow_options_json(f) == flow_options_json(g));
  const LegalizeStepOptions l = legalize_options(c), m;
  CHECK(l.macros == m.macros && l.cells == m.cells && l.padding_sites == m.padding_sites && l.hard_blockages == m.hard_blockages &&
        l.detailed_placement == m.detailed_placement && l.detailed.max_density == m.detailed.max_density && l.detailed.passes == m.detailed.passes);
}

void test_file() {
  Config c;
  c.read_text(
      "# comment\n"
      "pl.user.density = 0.7   # trailing\n"
      "pl.user.density_regions = [\n"
      "  [0, 0, 10, 20, 0.5],  # one\n"
      "  [10, 0, 20, 20, 0.25]\n"
      "]\n"
      "track.user.run_name = \"a # b\"\n"
      "track.user.tags = [\"x\", 'y z']\n"
      "log.user.levels = warn,place=info\n"
      "io.user.def.max_warnings = 7\r\n"
      "[gr.user]\n"
      "max_iterations = 40\n"
      "[gui.user]\n"
      "window_size = [800, 600]\n",
      "t.cfg");
  const PlacerOptions p = c.of<PlacementOptions>().placer(100);
  CHECK(p.target_density == 0.7);
  CHECK(p.density_regions.size() == 2 && p.density_regions[1].area.xlo == 1000 && p.density_regions[1].max_density == 0.25);
  CHECK(c.of<track::TrackOptions>().run_name == "a # b");
  CHECK((c.of<track::TrackOptions>().tags == std::vector<std::string>{"x", "y z"}));
  CHECK(c.of<log::LogOptions>().levels == "warn,place=info");
  CHECK(c.of<GlobalRouterOptions>().max_iterations == 40);
  CHECK(c.of<gui::GuiOptions>().width == 800 && c.of<gui::GuiOptions>().height == 600);
  CHECK(c.of<io::Options>().get_int("def.max_warnings", 0) == 7);
  CHECK(c.origin("gr.user.max_iterations") == "t.cfg:12");
  CHECK(c.changed().size() == 8);

  // Power/ground: percent in the file, shares in the struct.
  Config pg;
  pg.read_text("[db.model.user]\npg_mar_factor = 1.5\npg_reserve = [0, 25]\n", "t.cfg");
  CHECK(pg.of<GlobalRouterOptions>().pg_mar_factor == 1.5);
  CHECK((pg.of<GlobalRouterOptions>().pg_reserve == std::vector<double>{0, 0.25}));
  CHECK(pg.get("db.model.user.pg_reserve") == "[0, 25]");
  CHECK(has(file_error("db.model.user.pg_reserve = [10, 120]"), "120 is out of range"));
  CHECK(has(file_error("db.model.user.pg_mar_factor = -1"), "out of range"));

  // What it writes reads back the same.
  Config d;
  d.read_text(c.to_file(true, true), "again");
  CHECK(d.changed() == c.changed());
  for (const auto& n : c.changed()) CHECK(d.get(n) == c.get(n));
  CHECK(d.to_json() == c.to_json());
  // Debug and private options only on request, or when set.
  CHECK(Config().to_file().find(".debug.") == std::string::npos);
  CHECK(Config().to_file().find(".private.") == std::string::npos);
  c.set("gr.private.bend_cost", "0.25", "--set");
  CHECK(has(c.to_file(), "\ngr.private.bend_cost = 0.25\n"));
  CHECK(c.warnings().size() == 1);
  // With every # in front of an option removed, it is still a valid file.
  std::string all = Config().to_file(true, true);
  for (const OptionInfo& o : Config::options()) {
    const auto at = all.find("\n# " + o.name + " = ");
    CHECK(at != std::string::npos);
    if (at != std::string::npos) all.erase(at + 1, 2);
  }
  Config e;
  e.read_text(all, "all");
  CHECK(e.changed().size() == Config::options().size());
}

void test_errors() {
  CHECK(has(file_error("\npl.user.densty = 1\n"), "t.cfg:2: unknown option 'pl.user.densty'; did you mean pl.user.density?"));
  CHECK(has(file_error("pl.density = 1"), "did you mean pl.user.density?"));
  CHECK(has(file_error("gr.user.chunk_nets = 1"), "did you mean gr.private.chunk_nets?"));
  CHECK(has(file_error("density = 1"), "did you mean pl.user.density?"));
  CHECK(has(file_error("pl.user.density = 1.5"), "t.cfg:1: pl.user.density: 1.5 is out of range (0 < x <= 1)"));
  CHECK(has(file_error("pl.user.density = 0"), "out of range"));
  CHECK(has(file_error("pl.user.density = much"), "expected a number, got 'much'"));
  CHECK(has(file_error("pl.user.density ="), "value is missing"));
  CHECK(has(file_error("pl.user.density"), "expected name = value"));
  CHECK(has(file_error("pl.user.padding_sites = 1.5"), "expected a whole number"));
  CHECK(has(file_error("pl.user.legalize = maybe"), "expected true or false"));
  CHECK(has(file_error("pl.user.density_regions = [1, 2, 3]"), "x0,y0,x1,y1,limit"));
  CHECK(has(file_error("track.user.tags = [\"a\" \"b\"]"), "comma is missing"));
  CHECK(has(file_error("track.user.tags = [\"a\", "), "closing ] is missing"));
  CHECK(has(file_error("track.user.run_name = \"a"), "closing quote"));
  CHECK(has(file_error("pl.user.seed = 1\npl.user.seed = 2"), "t.cfg:2: pl.user.seed is set twice (first on line 1)"));
  CHECK(has(file_error("[pl.user]\ngr.user.grid_x = 2"), "inside [pl.user]"));
  CHECK(has(file_error("[place]"), "no options start with 'place.'"));
  CHECK(has(file_error("dr.user.x = 1"), "detailed router has no options"));
  // Every mistake is reported; a secret's value is not repeated.
  const std::string two = file_error("x = 1\npl.user.seed = 3\ny = 2");
  CHECK(has(two, "t.cfg:1:") && has(two, "t.cfg:3:"));
  const std::string secret = file_error("track.user.token = hunter2");
  CHECK(has(secret, "HERMES_TRACK_TOKEN") && secret.find("hunter2") == std::string::npos);
  CHECK(has(file_error("ai.model = x"), "assistant.conf"));
  // A failed read or set changes nothing.
  Config c;
  c.set("pl.user.density", "0.6", "a");
  error_of([&] { c.read_text("pl.user.density = 0.5\nx = 1", "t.cfg"); });
  error_of([&] { c.set("pl.user.density", "7", "b"); });
  CHECK(c.get("pl.user.density") == "0.6" && c.origin("pl.user.density") == "a");
  // reset() touches only its option.
  c.set("pl.user.seed", "5", "a");
  c.reset("pl.user.density");
  CHECK(c.get("pl.user.density") == "0.85" && c.get("pl.user.seed") == "5" && c.changed().size() == 1);
}

CommandLine parse(std::vector<std::string> args) {
  args.insert(args.begin(), "hermes");
  std::vector<char*> v;
  for (auto& a : args) v.push_back(a.data());
  return read_command_line(static_cast<int>(v.size()), v.data());
}

void test_command_line(const std::filesystem::path& dir) {
  std::ofstream(dir / "a.cfg") << "pl.user.density = 0.7\npl.user.seed = 4\n";
  const std::string a = (dir / "a.cfg").string();
  const CommandLine cl = parse({"design", "-config", a, "--set", "pl.user.seed=9", "-c", "-q", "--no-gui"});
  CHECK(cl.config.get("pl.user.density") == "0.7" && cl.config.get("pl.user.seed") == "9");  // --set wins.
  CHECK((cl.rest == std::vector<std::string>{"design", "-c", "-q", "--no-gui"}));  // -q is the value of -c.
  CHECK(!cl.config.of<log::LogOptions>().quiet);
  CHECK(parse({"-q"}).config.of<log::LogOptions>().quiet);
  CHECK(has(error_of([] { parse({"--log-file", "x"}); }), "log.user.file"));
  CHECK(has(error_of([] { parse({"--opt", "x=1"}); }), "io.user."));
  CHECK(has(error_of([] { parse({"--track-token", "hunter2"}); }), "HERMES_TRACK_TOKEN"));
  CHECK(has(error_of([] { parse({"--config", "/nope.cfg"}); }), "cannot read option file /nope.cfg"));
  CHECK(has(error_of([] { parse({"--set", "pl.user.seed"}); }), "NAME=VALUE"));
  CHECK(has(error_of([] { parse({"--threads", "many"}); }), "expected a number"));
  // hermes.cfg in the current directory is found, unless --config names one.
  const auto cwd = std::filesystem::current_path();
  std::ofstream(dir / "hermes.cfg") << "pl.user.seed = 77\n";
  std::filesystem::current_path(dir);
  CHECK(parse({}).config.get("pl.user.seed") == "77" && parse({}).config_file == "hermes.cfg");
  CHECK(parse({"--config", a}).config.get("pl.user.seed") == "4");
  std::filesystem::current_path(cwd);
}

struct NoView final : gui::ViewApi {
  void zoom_fit() override {}
  void zoom_to(const Rect&) override {}
  bool set_layer(std::string_view, int, int, std::string*) override { return true; }
  std::string layer_list() const override { return {}; }
  bool select_cell(std::string_view, bool, std::string*) override { return true; }
  bool select_net(std::string_view, bool, std::string*) override { return true; }
  void clear_selection() override {}
  bool set_heatmap(std::string_view, std::string*) override { return true; }
  std::string heatmap_list() const override { return {}; }
  bool screenshot(const std::string&, std::string*) override { return true; }
  void request_quit() override {}
  bool view_settled() const override { return true; }
  std::string stats() const override { return {}; }
};

void test_console(const std::filesystem::path& dir) {
  gui::Session s;
  NoView v;
  gui::CommandRegistry reg;
  gui::CommandContext ctx{s, v};
  const auto run = [&](const std::string& l) { return reg.run(ctx, l); };
  SyntheticOptions so;
  so.cells = 3000;
  s.adopt(make_synthetic_design(so));

  CHECK(run("set pl.user.density 0.8").ok && s.config().get("pl.user.density") == "0.8");
  CHECK(run("set pl.user.density=0.75 gr.user.max_iterations=5").ok);
  CHECK(has(run("set pl.user.density").text, "pl.user.density = 0.75"));
  CHECK(run("set pl.user.density").text.find("density_regions") == std::string::npos);
  CHECK(has(run("options changed").text, "gr.user.max_iterations = 5"));
  CHECK(run("options").text.find(".private.") == std::string::npos);
  CHECK(has(run("options all").text, "gr.private.chunk_nets = 64"));
  CHECK(!run("set pl.user.density 7").ok && s.config().get("pl.user.density") == "0.75");
  CHECK(has(run("set pl.density 0.5").text, "did you mean pl.user.density?"));
  CHECK(has(run("set log.user.file x").text, "read at startup only"));
  CHECK(!run("set log.user.levels nonsense").ok && s.config().origin("log.user.levels").empty());
  CHECK(has(run("set gr.private.bend_cost 0.5").text, "private option"));
  CHECK(run("reset gr.private.bend_cost").ok && s.config().origin("gr.private.bend_cost").empty());

  // A step keeps what it started with; a change while it runs is for the next.
  CHECK(run("global_place pl.user.max_iterations=100000 overflow=0 seed=3").ok);
  CHECK(s.config().get("pl.user.seed") == "1");  // Step arguments are for the step only.
  CHECK(has(run("set pl.user.max_iterations 12").text, "counts from the next step"));
  CHECK(s.busy());
  run("cancel");
  s.wait();
  CHECK(run("global_place").ok);
  s.wait();
  CHECK(s.last_placement() && s.last_placement()->iterations == 12);
  // Router and timing options given to a step stay set, by either name.
  CHECK(has(run("global_route grid=16").text, "stays set: gr.user.grid_x = 16, gr.user.grid_y = 16"));
  s.wait();
  CHECK(s.config().get("gr.user.grid_y") == "16" && s.usage() && s.usage()->grid.nx() == 16);
  CHECK(run("global_route").ok);
  s.wait();
  CHECK(s.last_route() && s.last_route()->incremental);  // Nothing changed.
  CHECK(run("set gr.user.grid_x 20").ok && run("global_route").ok);
  s.wait();
  CHECK(s.last_route() && !s.last_route()->incremental && s.usage()->grid.nx() == 20);
  CHECK(run("timing clock=500").ok);
  s.wait();
  CHECK(s.last_timing() && s.last_timing()->clock_period_ps == 500 && s.config().get("sta.user.clock_period_ps") == "500");
  CHECK(has(run("timing pl.user.seed=2").text, "does not use pl.user.seed"));
  CHECK(!run("save " + (dir / "x.def").string() + " def.netz=0").ok);

  const std::string f = (dir / "out.cfg").string();
  CHECK(run("write_options " + f).ok && !run("write_options " + f).ok);
  CHECK(run("reset all").ok && s.config().changed().empty());
  CHECK(run("read_options " + f).ok && s.config().get("pl.user.density") == "0.75");
  std::ofstream(dir / "late.cfg") << "gui.debug.hidden = true\npl.user.seed = 8\n";
  CHECK(has(run("read_options " + (dir / "late.cfg").string()).text, "not changed now: gui.debug.hidden"));
  CHECK(s.config().get("gui.debug.hidden") == "false" && s.config().get("pl.user.seed") == "8");
}

void test_log_files(const std::filesystem::path& root) {
  namespace fs = std::filesystem;
  const fs::path dir = root / "logs";
  fs::create_directories(dir);
  const auto text_of = [](const fs::path& p) {
    std::ifstream f(p);
    return std::string(std::istreambuf_iterator<char>(f), {});
  };
  const auto count = [&] { return std::distance(fs::directory_iterator(dir), fs::directory_iterator()); };
  const std::string pid = "_p" + std::to_string(getpid());
  const std::string date = "[0-9]{4}-[0-9]{2}-[0-9]{2}_[0-9]{2}-[0-9]{2}-[0-9]{2}";
  const fs::path txt = dir / "a.b.log", js = dir / "a.b.jsonl";
  std::ofstream(txt) << "older run\n";  // An ordinary file with the configured name.

  Config c;
  c.read_text("log.user.file = \"" + txt.string() + "\"\nlog.user.json_file = \"" + js.string() + "\"\n", "t.cfg");
  log::apply_options(c);
  log::write(log::channel("t.files"), log::Level::Info, "hello");
  CHECK(fs::is_symlink(txt) && fs::is_symlink(js));
  const std::string to = fs::read_symlink(txt).string();
  CHECK(std::regex_match(to, std::regex("a\\.b\\." + date + pid + "\\.log")));
  CHECK(fs::read_symlink(js).stem() == fs::path(to).stem());  // One stamp per run.
  CHECK(has(text_of(txt), "hello") && has(text_of(js), "hello"));
  // The older file is still there under its own date.
  CHECK(count() == 5);
  bool kept = false;
  for (const auto& e : fs::directory_iterator(dir)) {
    kept |= std::regex_match(e.path().filename().string(), std::regex("a\\.b\\." + date + "\\.log")) &&
            text_of(e.path()) == "older run\n";
  }
  CHECK(kept);

  // A later run moves the link and leaves the earlier file alone.
  std::ofstream(dir / "a.b.later.log") << "later\n";
  CHECK(log::link_newest(txt.string(), (dir / "a.b.later.log").string()).empty());
  CHECK(text_of(txt) == "later\n" && has(text_of(dir / to), "hello") && count() == 6);
  CHECK(log::run_file(txt.string()).link);
  // Devices and other people's links are written as they are.
  CHECK(log::run_file("/dev/null").path == "/dev/null" && !log::run_file("/dev/null").link);
  fs::create_symlink(root / "elsewhere", dir / "mine.log");
  CHECK(!log::run_file((dir / "mine.log").string()).link);
  CHECK(log::run_file("noext").path.starts_with("noext.") && log::run_file("noext").path.ends_with(pid));
  Config bad;
  bad.read_text("log.user.file = \"" + (dir / "none" / "x.log").string() + "\"\n", "t.cfg");
  CHECK(has(error_of([&] { log::apply_options(bad); }), "cannot open log file"));
}

}  // namespace

int main() {
  const auto dir = std::filesystem::temp_directory_path() / ("hermes_config_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  test_names();
  test_defaults();
  test_file();
  test_errors();
  test_command_line(dir);
  test_console(dir);
  test_log_files(dir);
  std::filesystem::remove_all(dir);
  std::printf(g_failures ? "%d FAILED\n" : "all option tests passed\n", g_failures);
  return g_failures ? 1 : 0;
}
