#include "gui/app/app.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <format>
#include <map>
#include <fstream>
#include <numeric>
#include <utility>

#include "gui/scene/layer_info.hpp"
#include "gui/scene/layer_usage.hpp"
#include "hermes/par/parallel.hpp"
#include "imgui.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STBI_WRITE_NO_STDIO_OVERRIDE
#include "stb_image_write.h"

namespace hermes::gui {

namespace {

// Process start (static init runs before main): time-to-first-frame base.
const auto g_start = std::chrono::steady_clock::now();

constexpr Color kBackground{0.059f, 0.067f, 0.082f, 1.0f};  // #0f1115
constexpr Color kSelect{1.0f, 0.82f, 0.30f, 1.0f};         // amber
constexpr Color kNetHi{0.22f, 0.90f, 1.0f, 1.0f};          // cyan
constexpr Color kFlyLine{0.95f, 0.95f, 1.0f, 1.0f};        // dashed: where wires are missing
constexpr std::size_t kMaxFlyLines = 50000;  // of one net: a few milliseconds
constexpr std::size_t kDensityMinCells = 100000;  // fewer cells in view are drawn one by one
constexpr Color kRegion{0.55f, 1.0f, 0.25f, 1.0f};         // lime: no layer or selection has it
constexpr Color kHover{1.0f, 1.0f, 1.0f, 0.55f};

double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  const std::size_t k = std::min(v.size() - 1, static_cast<std::size_t>(p * (v.size() - 1) + 0.5));
  return v[k];
}

}  // namespace

// --- Benchmark recorder (bench_frames command) ------------------------------
struct BenchRun {
  std::string label;
  int frames = 0, done = 0;
  std::string motion;  // "", "pan", "zoom"
  std::vector<double> cpu, gpu, wall;
};
static std::vector<BenchRun> g_bench_done;
static BenchRun g_bench;
static bool g_bench_active = false;

App::App() {
  worker_ = std::make_unique<SceneWorker>([this] {
    if (wakeup_) wakeup_();
  });
  sel_worker_ = std::make_unique<SelectionWorker>([this] {
    if (wakeup_) wakeup_();
  });
  last_frame_ = std::chrono::steady_clock::now();
  ai.register_commands(commands);
  // App-only commands.
  commands.add({"chat", "[on|off]", "Show or hide the assistant panel (key A)", false,
                [this](CommandContext&, const std::vector<std::string>& a) {
                  show_chat = a.size() > 1 ? a[1] != "off" : !show_chat;
                  return CommandResult{true, {}, {}};
                }});
  commands.add({"frames", "<n>", "Render n frames before the next script command", false,
                [](CommandContext&, const std::vector<std::string>& a) {
                  CommandResult r;
                  auto left = std::make_shared<int>(a.size() > 1 ? std::max(1, std::atoi(a[1].c_str())) : 1);
                  r.wait_until = [left] { return --*left <= 0; };
                  return r;
                }});
  commands.add({"sleep", "<ms>", "Wait (scripts)", false, [](CommandContext&, const std::vector<std::string>& a) {
                  CommandResult r;
                  const auto until = std::chrono::steady_clock::now() +
                                     std::chrono::milliseconds(a.size() > 1 ? std::atoi(a[1].c_str()) : 100);
                  r.wait_until = [until] { return std::chrono::steady_clock::now() >= until; };
                  return r;
                }});
  commands.add({"panel", "layers|inspector|console|stats on|off", "Show or hide a panel", false,
                [this](CommandContext&, const std::vector<std::string>& a) {
                  CommandResult r;
                  if (a.size() < 3) return CommandResult{false, "usage: panel layers|inspector|console|stats on|off", {}};
                  const bool on = a[2] == "on";
                  if (a[1] == "layers") show_layers = on;
                  else if (a[1] == "inspector") show_inspector = on;
                  else if (a[1] == "console") show_console = on;
                  else if (a[1] == "stats") show_stats = on;
                  else return CommandResult{false, "no panel '" + a[1] + "'", {}};
                  return r;
                }});
  commands.add({"zoomfrac", "<f> [cx cy]", "Zoom to a window f of the die side, centered (or at cx, cy in 0..1)",
                false, [this](CommandContext&, const std::vector<std::string>& a) {
                  if (a.size() < 2 || !scene_) return CommandResult{false, "usage: zoomfrac <f> (needs a design)", {}};
                  const double f = std::atof(a[1].c_str());
                  const double cx = a.size() > 3 ? std::atof(a[2].c_str()) : 0.5;
                  const double cy = a.size() > 3 ? std::atof(a[3].c_str()) : 0.5;
                  const Rect d = scene_->die;
                  const double w = d.width() * f, h = d.height() * f;
                  const double x = d.xlo + d.width() * cx, y = d.ylo + d.height() * cy;
                  zoom_to({static_cast<Dbu>(x - w / 2), static_cast<Dbu>(y - h / 2), static_cast<Dbu>(x + w / 2),
                           static_cast<Dbu>(y + h / 2)});
                  return CommandResult{};
                }});
  commands.add({"select_box", "<x0> <y0> <x1> <y1> [add]", "Select what is shown and can be picked in a box (um), as Option/Alt-drag does: cells, macros "
                "and I/O pins wholly inside, and nets with a wire inside", false,
                [this](CommandContext&, const std::vector<std::string>& a) {
                  if (a.size() < 5 || a.size() > 6 || (a.size() == 6 && a[5] != "add") || !session.has_design())
                    return CommandResult{false, "usage: select_box <x0> <y0> <x1> <y1> [add] (needs a design)", {}, {}};
                  const double u = dbu_per_um() > 0 ? dbu_per_um() : 1.0;
                  Dbu v[4];
                  for (std::size_t i = 0; i < 4; ++i) v[i] = static_cast<Dbu>(std::llround(std::atof(a[i + 1].c_str()) * u));
                  const std::uint64_t t = select_box({std::min(v[0], v[2]), std::min(v[1], v[3]), std::max(v[0], v[2]), std::max(v[1], v[3])}, a.size() == 6);
                  sel_waiting_.insert(t);
                  return selection_result(*this, t);
                }});
  commands.add({"click", "<x> <y> [add]", "Click the design at x, y (um; DBU without units): selects what is there; add: as with Shift, adds it or takes it out", false,
                [this](CommandContext&, const std::vector<std::string>& a) {
                  if (a.size() < 3 || !scene_) return CommandResult{false, "usage: click <x> <y> (needs a design)", {}};
                  const double u = dbu_per_um() > 0 ? dbu_per_um() : 1.0;
                  click({static_cast<Dbu>(std::llround(std::atof(a[1].c_str()) * u)),
                         static_cast<Dbu>(std::llround(std::atof(a[2].c_str()) * u))},
                        a.size() > 3 && a[3] == "add");
                  if (a.size() > 3) return CommandResult{true, {}, [this] { return !selecting(); }, {}, [this] {
                                                           const std::string now = selection_text();
                                                           return CommandResult{true, now.empty() ? "nothing selected" : now, {}, {}};
                                                         }};
                  const std::string t = selection_text();
                  return CommandResult{true, t.empty() ? "nothing there" : t, {}};
                }});
  commands.add({"ndr", "[on|off]", "Show only wires of nets with a non-default routing rule (at any zoom)", false,
                [this](CommandContext&, const std::vector<std::string>& a) {
                  set_ndr_only(a.size() > 1 ? a[1] != "off" : !ndr_only);
                  return CommandResult{true, {}, {}};
                }});
  commands.add({"bench_frames", "<label> <n> [pan|zoom]", "Record frame times over n frames (benchmarks)", false,
                [](CommandContext&, const std::vector<std::string>& a) {
                  CommandResult r;
                  if (a.size() < 3) return CommandResult{false, "usage: bench_frames <label> <n> [pan|zoom]", {}};
                  g_bench = {};
                  g_bench.label = a[1];
                  g_bench.frames = std::max(1, std::atoi(a[2].c_str()));
                  g_bench.motion = a.size() > 3 ? a[3] : "";
                  g_bench_active = true;
                  r.wait_until = [] { return !g_bench_active; };
                  return r;
                }});
  commands.add({"bench_report", "[file.json]", "Print (and save) recorded timings", false,
                [this](CommandContext&, const std::vector<std::string>& a) {
                  std::string t = std::format("time to first frame {:.0f} ms, first scene {:.0f} ms, first detail {:.0f} ms\n",
                                              ttff_ms, t_scene_ms, t_detail_ms);
                  t += std::format("{:<28} {:>7} {:>9} {:>9} {:>9} {:>9} {:>9}\n", "run", "frames", "cpu p50", "cpu p95",
                                   "gpu p50", "gpu p95", "wall p95");
                  std::string json = std::format("{{\"ttff_ms\":{:.1f},\"first_scene_ms\":{:.1f},\"first_detail_ms\":{:.1f},"
                                                 "\"renderer\":\"{}\",\"runs\":[",
                                                 ttff_ms, t_scene_ms, t_detail_ms, renderer_ ? renderer_->describe() : "");
                  bool first = true;
                  for (const BenchRun& b : g_bench_done) {
                    t += std::format("{:<28} {:>7} {:>9.2f} {:>9.2f} {:>9.2f} {:>9.2f} {:>9.2f}\n", b.label, b.done,
                                     pct(b.cpu, 0.5), pct(b.cpu, 0.95), pct(b.gpu, 0.5), pct(b.gpu, 0.95),
                                     pct(b.wall, 0.95));
                    json += std::format("{}{{\"label\":\"{}\",\"frames\":{},\"cpu_p50\":{:.3f},\"cpu_p95\":{:.3f},"
                                        "\"gpu_p50\":{:.3f},\"gpu_p95\":{:.3f},\"wall_p50\":{:.3f},\"wall_p95\":{:.3f},"
                                        "\"wall_max\":{:.3f}}}",
                                        first ? "" : ",", b.label, b.done, pct(b.cpu, 0.5), pct(b.cpu, 0.95),
                                        pct(b.gpu, 0.5), pct(b.gpu, 0.95), pct(b.wall, 0.5), pct(b.wall, 0.95),
                                        pct(b.wall, 1.0));
                    first = false;
                  }
                  json += "]}\n";
                  if (a.size() > 1) {
                    std::ofstream(a[1]) << json;
                    t += "saved " + a[1];
                  }
                  return CommandResult{true, t, {}};
                }});
}

App::~App() {
  session.cancel();
  worker_.reset();
}

double App::now_ms() const {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - g_start).count();
}

bool App::init_renderer(std::string* why) {
  renderer_ = make_gl_renderer();
  return renderer_->init(why);
}

void App::toast(std::string text, int kind) { toasts.push_back({std::move(text), kind, now_ms() + 3500}); }

double App::dbu_per_um() const {
  auto s = scene_ ? scene_->snap : nullptr;
  return s && s->dbu_per_micron() > 0 ? s->dbu_per_micron() : 0.0;
}

std::string App::um(Dbu v) const {
  const double d = dbu_per_um();
  if (d <= 0) return std::format("{}", v);
  return std::format("{:.3f}", static_cast<double>(v) / d);
}

std::string App::width_um(double v) const {
  const double d = dbu_per_um();
  return d <= 0 ? std::format("{:.6g}", std::round(v * 100.0) / 100.0) : std::format("{:.3f}", v / d);
}

// --- Commands / script --------------------------------------------------------

void App::print_terminal(const std::string& text) {
  // Output replaces a waiting prompt; Terminal prints a new one after it.
  std::printf("%s%s\n", std::exchange(terminal_prompt, false) ? "\r\033[K" : "", text.c_str());
}

void App::say(const std::string& text, int kind) {
  console.push_back({text, kind});
  if (terminal_) print_terminal(text);
}

void App::show_result(const std::string& line, const CommandResult& r, bool echo) {
  if (echo) console.push_back({"> " + line, 1});
  if (terminal_ && !std::exchange(typed_in_terminal_, false))
    print_terminal("> " + line.substr(0, line.find_last_not_of(' ') + 1));
  if (!r.text.empty()) {
    std::size_t b = 0;
    while (b <= r.text.size()) {
      std::size_t e = r.text.find('\n', b);
      if (e == std::string::npos) e = r.text.size();
      console.push_back({r.text.substr(b, e - b), r.ok ? 0 : 2});
      b = e + 1;
    }
    if (terminal_) print_terminal((r.ok ? "" : "error: ") + r.text);
    else if (exit_after_script_ && !line.starts_with("screenshot"))
      std::printf("%s%s\n", r.ok ? "" : "error: ", r.text.c_str());
  }
  if (!r.ok) toast(r.text, 2);
  while (console.size() > 4000) console.pop_front();
}

void App::execute(const std::string& line, bool echo) {
  CommandContext ctx{session, *this};
  CommandResult r = commands.run(ctx, line);
  if (r.finish) {
    show_result(line, {}, echo);  // The line now, the outcome when it is there.
    finishing_.push_back({line, std::move(r)});
    return;
  }
  show_result(line, r, echo);
  if (r.ok && !r.insert_lines.empty()) script_.add(r.insert_lines);
}

void App::run_command(const std::string& line, bool echo) {
  const auto w = split_command_line(line);
  if (w.empty()) return;
  const Command* c = commands.find(w[0]);
  if (!c || c->immediate || w[0] == "quit") {
    execute(line, echo);
    if (w[0] == "cancel" && script_.pending()) {
      say(std::format("dropped {} queued command(s)", script_.pending()), 0);
      script_.clear();
    }
    return;
  }
  if (session.busy() || !script_.idle()) {
    if (echo) console.push_back({"> " + line, 1});
    say("queued: runs when " + (session.busy() ? session.job_kind() : std::string("the queue")) +
            " is done ('cancel' drops the queue)",
        0);
    script_.push(line + " ");  // trailing space: already echoed
    return;
  }
  script_.push(line);
  step_script();
}

void App::run_terminal_command(const std::string& line) {
  const auto w = split_command_line(line);
  typed_in_terminal_ = true;
  run_command(!w.empty() && w[0] == "exit" ? "quit" : line);  // 'exit' as in `hermes shell`
  typed_in_terminal_ = false;
}

void App::add_script(const std::vector<std::string>& lines) { script_.add(lines); }

void App::step_script() {
  if (!screenshot_path_.empty()) return;
  if (selecting() || !finishing_.empty()) return;  // The next step may use the selection.
  CommandContext ctx{session, *this};
  script_.step(ctx, commands, [this](const std::string& line, const CommandResult& r) {
    const bool echoed = !line.empty() && line.back() == ' ';
    if (exit_after_script_) std::printf("> %s\n", line.c_str());
    show_result(line, r, !echoed);
  });
  if (script_.failed()) {
    const std::string msg = "commands stopped: " + script_.error();
    say(msg, 2);
    toast(msg, 2);
    if (exit_after_script_) {
      std::fprintf(stderr, "hermes: %s\n", msg.c_str());
      exit_code_ = 1;
      quit_ = true;
    }
    script_ = ScriptRunner{};
    return;
  }
  if (exit_after_script_ && script_.idle() && !session.busy() && screenshot_path_.empty()) quit_ = true;
}

void App::pull_log() {
  if (session.log_count() == log_seen) return;
  const std::uint64_t now = session.log_count();
  const auto lines = session.log_lines(static_cast<std::size_t>(std::min<std::uint64_t>(now - log_seen, 2000)));
  for (const LogLine& l : lines) {
    const int kind = l.level == log::Level::Error ? 5 : l.level == log::Level::Warn ? 4 : 3;
    console.push_back({std::format("[{}] {}", l.channel, l.text), kind});
    if (l.channel == "gui" && kind >= 4) toast(l.text, kind == 5 ? 2 : 1);
    else if (l.channel == "gui" && (l.text.find("finished") != std::string::npos ||
                                     l.text.find("ready") != std::string::npos))
      toast(l.text, 0);
  }
  log_seen = now;
  while (console.size() > 4000) console.pop_front();
}

// --- ViewApi --------------------------------------------------------------------

Rect App::fit_rect() const {
  const Rect d = scene_->die;
  const double m = 0.04;
  return {d.xlo - static_cast<Dbu>(d.width() * m), d.ylo - static_cast<Dbu>(d.height() * m),
          d.xhi + static_cast<Dbu>(d.width() * m), d.yhi + static_cast<Dbu>(d.height() * m)};
}

void App::zoom_fit() {
  if (!scene_) {
    fit_pending_ = true;
    return;
  }
  zoom_to(fit_rect());
}

void App::fit_view(bool animate) {
  if (!scene_) {
    fit_pending_ = true;
    return;
  }
  go_to(fit_cam(fit_rect()), animate, true);
}

App::Cam App::fit_cam(const Rect& r) const {
  const double w = std::max<double>(1.0, static_cast<double>(r.width()));
  const double h = std::max<double>(1.0, static_cast<double>(r.height()));
  Cam c;
  c.cx = 0.5 * (static_cast<double>(r.xlo) + static_cast<double>(r.xhi));
  c.cy = 0.5 * (static_cast<double>(r.ylo) + static_cast<double>(r.yhi));
  // Leave room for the side panels when they are shown.
  const double usable_w = std::max(100.0, view_.fb_w - (show_layers ? 290.0 * ui_scale : 0.0) -
                                              (show_inspector ? 350.0 * ui_scale : 0.0));
  const double usable_h = std::max(100.0, view_.fb_h - 90.0 * ui_scale);
  c.scale = std::min(usable_w / w, usable_h / h);
  c.cx -= ((show_layers ? 290.0 * ui_scale : 0.0) - (show_inspector ? 350.0 * ui_scale : 0.0)) * 0.5 / c.scale;
  return c;
}

void App::zoom_to(const Rect& r) {
  // Script/command path: jumps (no ease), but "zoom back" can return.
  go_to(fit_cam(r), false, have_view_);
}

void App::zoom_by(double f) { go_to({cam_target().cx, cam_target().cy, clamp_scale(cam_target().scale * f)}, false, false); }

bool App::zoom_back() {
  if (back_.empty()) return false;
  const Cam c = back_.back();
  back_.pop_back();
  go_to(c, false, false);
  return true;
}

// --- Camera ----------------------------------------------------------------------
//
// Eased moves interpolate scale in log space over kAnimMs; a frame costs the
// same as a pan, so they stay smooth on 1M-cell designs (LOD per frame).

namespace {
constexpr double kAnimMs = 160.0;
constexpr std::size_t kMaxBack = 64;
}  // namespace

double App::clamp_scale(double s) const {
  if (!scene_) return s;
  const double die = std::max<double>(scene_->die.width(), scene_->die.height());
  return std::clamp(s, 0.02 * view_.fb_w / std::max(1.0, die), 64.0);  // at most 64 px per DBU
}

void App::remember_view() {
  // A burst of wheel/key/drag moves is one step back (B / Backspace).
  if (now_ms() - last_burst_ms_ > 700) push_history();
  last_burst_ms_ = now_ms();
}

void App::push_history() {
  if (!have_view_) return;
  const Cam c = cam_target();
  if (!back_.empty()) {
    const Cam& b = back_.back();
    if (std::abs(b.scale - c.scale) < 1e-9 * c.scale && std::abs(b.cx - c.cx) * c.scale < 2 &&
        std::abs(b.cy - c.cy) * c.scale < 2)
      return;
  }
  back_.push_back(c);
  if (back_.size() > kMaxBack) back_.erase(back_.begin());
}

void App::go_to(const Cam& c, bool animate, bool remember) {
  if (remember) push_history();
  if (animate && have_view_ && !g_bench_active) {
    anim_from_ = cam();
    anim_to_ = c;
    anim_t0_ = now_ms();
    anim_active_ = true;
  } else {
    anim_active_ = false;
    view_.cx = c.cx;
    view_.cy = c.cy;
    view_.scale = c.scale;
  }
  have_view_ = true;
  view_changed_ = true;
  fit_pending_ = false;
}

void App::finish_anim() {
  if (!anim_active_) return;
  anim_active_ = false;
  view_.cx = anim_to_.cx;
  view_.cy = anim_to_.cy;
  view_.scale = anim_to_.scale;
}

void App::step_anim() {
  if (!anim_active_) return;
  const double t = std::clamp((now_ms() - anim_t0_) / kAnimMs, 0.0, 1.0);
  if (t >= 1.0) {
    finish_anim();
    return;
  }
  const double e = 1.0 - (1.0 - t) * (1.0 - t) * (1.0 - t);  // ease-out cubic
  const double ls = std::log(anim_from_.scale) + (std::log(anim_to_.scale) - std::log(anim_from_.scale)) * e;
  view_.scale = std::exp(ls);
  view_.cx = anim_from_.cx + (anim_to_.cx - anim_from_.cx) * e;
  view_.cy = anim_from_.cy + (anim_to_.cy - anim_from_.cy) * e;
}

int App::box_button() const {
  if (left_down_ && (box_zoom_ || region_box_ || select_box_)) return 0;
  if (right_down_ && right_box_) return 1;
  return -1;
}

void App::set_ndr_only(bool on) {
  ndr_only = on;
  // The filter is for seeing those wires: with every layer off, show all.
  if (on) layers[LayerSet::kWires].visible = true;
  if (on && !layers.any_metal_visible()) layers.show_metals(true);
  view_changed_ = true;
}

bool App::set_layer(std::string_view name, int visible, int selectable, std::string* why) {
  view_changed_ = true;
  if (name == "metals") {
    if (visible >= 0) layers.show_metals(visible != 0);
    for (int i = LayerSet::kFirstMetal; selectable >= 0 && i < layers.size(); ++i) layers[i].selectable = selectable != 0;
    return true;
  }
  const int i = layers.find(name);
  if (i < 0) {
    if (why) *why = "no layer '" + std::string(name) + "' (see 'layers')";
    return false;
  }
  if (visible >= 0) layers[i].visible = visible != 0;
  if (selectable >= 0) layers[i].selectable = selectable != 0;
  return true;
}

std::string App::layer_list() const {
  std::string s;
  for (int i = 0; i < layers.size(); ++i)
    s += std::format("{:<12} {:<8} {}{}\n", layers[i].name, layers[i].group, layers[i].visible ? "shown" : "hidden",
                     layers[i].can_select ? (layers[i].selectable ? ", selectable" : ", not selectable") : "");
  if (!s.empty()) s.pop_back();
  return s;
}

bool App::select_cell(std::string_view name, bool zoom, std::string* why) {
  auto snap = session.snapshot();
  if (!snap) {
    if (why) *why = "no design loaded";
    return false;
  }
  const Id id = snap->find_cell(name);
  if (id == kInvalidId) {
    if (why) *why = "no cell named '" + std::string(name) + "'";
    return false;
  }
  select({PickResult::Kind::Cell, id}, zoom);
  return true;
}

bool App::select_net(std::string_view name, bool zoom, std::string* why) {
  auto snap = session.snapshot();
  if (!snap) {
    if (why) *why = "no design loaded";
    return false;
  }
  const Id id = snap->find_net(name);
  if (id == kInvalidId) {
    if (why) *why = "no net named '" + std::string(name) + "'";
    return false;
  }
  select({PickResult::Kind::Net, id}, zoom);
  return true;
}

void App::clear_selection() { select({}); }

std::uint64_t App::change_selection(SelectionRequest r) {
  auto snap = session.snapshot();
  if (!snap) {
    sel_replies_[0] = {false, "no design loaded"};
    return 0;
  }
  const std::uint64_t t = sel_worker_->change(std::move(r), several || selection.empty() ? several : std::make_shared<const SelectionSet>(make_selection_set(selection)),
                                              std::move(snap), session.routes());
  sel_waiting_.insert(t);
  return t;
}

std::optional<ViewApi::SelectionReply> App::selection_reply(std::uint64_t ticket) {
  const auto it = sel_replies_.find(ticket);
  if (it == sel_replies_.end()) return std::nullopt;
  std::optional<SelectionReply> r = std::move(it->second);
  sel_replies_.erase(it);
  return r;
}

std::optional<std::pair<Id, std::uint32_t>> App::clicked() const {
  if (!clicked_wire || clicked_index < 0 || selection.kind != PickResult::Kind::Net) return std::nullopt;
  return std::pair(selection.id, static_cast<std::uint32_t>(clicked_index));
}

std::shared_ptr<const SelectionSet> App::selected() const {
  const auto snap = session.snapshot();
  if (!snap || (selection.empty() && !several)) return nullptr;
  auto set = drop_removed(*snap, several ? several : std::make_shared<const SelectionSet>(make_selection_set(selection)));
  return set->empty() ? nullptr : set;
}

void App::set_selection(const SelectionWorker::Set& set) {
  several = set && set->size() > 1 ? set : nullptr;
  selection = set && set->size() == 1 ? set->at(0) : Selection{};
  hover = {};
  clicked_wire.reset();
  sel_version_ = ~std::uint64_t{0};
}

void App::take_selection_replies() {
  for (SelectionWorker::Reply& a : sel_worker_->take_replies()) {
    if (a.ok) {
      set_selection(a.set);
      several_totals = a.totals;
      if (a.zoom) zoom_to_selection();
      if (a.ticket == box_ticket_ && a.set->empty()) toast("Nothing that can be picked is wholly inside the box", 1);
    }
    if (sel_waiting_.erase(a.ticket)) sel_replies_[a.ticket] = {a.ok, std::move(a.text)};
  }
  while (!finishing_.empty() && (!finishing_.front().result.wait_until || finishing_.front().result.wait_until())) {
    const Finishing f = std::move(finishing_.front());
    finishing_.pop_front();
    const bool typed = std::exchange(typed_in_terminal_, true);  // The line is there already.
    show_result(f.line, f.result.finish(), false);
    typed_in_terminal_ = typed;
  }
}

void App::cancel_selection_changes() {
  if (!sel_worker_->busy() && sel_waiting_.empty()) return;
  sel_worker_->cancel();
  asked_set_.reset();
  for (std::uint64_t t : sel_waiting_) sel_replies_[t] = {false, "not selected: the selection was changed in the meantime"};
  sel_waiting_.clear();
}

std::uint64_t App::select_box(const Rect& r, bool add) {
  auto snap = session.snapshot();
  if (!snap) return 0;
  SelectionRequest q;
  q.op = add ? SelectionRequest::Op::Add : SelectionRequest::Op::Replace;
  q.region = r;
  q.box = SelectionRequest::Box{layers, ndr_only};
  const std::uint64_t t = change_selection(std::move(q));
  sel_waiting_.erase(t);  // No command fetches the answer.
  return t;
}

void App::select(Selection s, bool zoom) {
  cancel_selection_changes();
  several.reset();
  sel_version_ = ~std::uint64_t{0};
  selection = s;
  clicked_wire.reset();
  if (zoom) zoom_to_selection();
}

Selection App::click_target(const PickResult& r) const {
  // A wire selects its whole net: all its wires and pins are highlighted.
  return {r.kind, r.id, r.part};
}

std::optional<MetalShape> App::metal_of(const Selection& s) const {
  const auto t = session.tech();
  const auto snap = session.snapshot();
  return t && snap ? metal_shape(*t, *snap, s.kind, s.id, s.part) : std::nullopt;
}

std::string App::pg_net_text(const Selection& s) const {
  const auto t = session.tech();
  if (!t || !t->pg || s.kind != PickResult::Kind::Pg) return {};
  const PgNetwork& P = *t->pg;
  const auto i = static_cast<std::size_t>(s.id), nw = P.wires.size();
  if (i >= nw + P.vias.size()) return {};
  const PgNetwork::Net& n = P.nets[static_cast<std::size_t>(i < nw ? P.wires[i].net : P.vias[i - nw].net)];
  const char* use = n.use == PgNetwork::Use::Power ? "power" : n.use == PgNetwork::Use::Ground ? "ground" : "special";
  return std::format("{} net {}", use, n.name);
}

void App::toggle(const Selection& s) {
  SelectionRequest q;
  q.op = SelectionRequest::Op::Toggle;
  q.objects = {s};
  sel_waiting_.erase(change_selection(std::move(q)));
}

void App::click(Point p, bool add) {
  if (!scene_) return;
  const Detail* d = detail_wanted_ ? detail_.get() : nullptr;
  const auto tech = session.tech();
  const PickContext ctx{scene_.get(), d, &layers, view_.world_per_px(), 4.0 * std::max(1.0f, ui_scale), tech.get()};
  const PickResult r = pick(ctx, p);
  if (add) {
    if (r.kind == PickResult::Kind::None) return;  // A miss does not lose the selection.
    return toggle(click_target(r));
  }
  select(click_target(r));
  if (d && r.wire >= 0) {
    clicked_wire = d->wires[static_cast<std::size_t>(r.wire)];
    const auto routes = session.routes();
    clicked_index = routes && selection.kind == PickResult::Kind::Net ? wire_index(*routes, selection.id, *scene_, *clicked_wire) : -1;
  }
  sel_version_ = ~std::uint64_t{0};  // the clicked segment may differ on the same net
}

void App::zoom_to_selection(bool animate) {
  auto snap = session.snapshot();
  if (!snap || (selection.empty() && !several)) return;
  Rect r;
  if (several) {
    std::optional<Rect> b = several_totals.box;
    for (const Selection& m : several->metal)
      if (const auto s = metal_of(m))
        b = b ? Rect{std::min(b->xlo, s->box.xlo), std::min(b->ylo, s->box.ylo), std::max(b->xhi, s->box.xhi), std::max(b->yhi, s->box.yhi)} : s->box;
    if (!b) return;
    const Dbu m = std::max<Dbu>({b->width() / 10, b->height() / 10, snap->row_height() * 4});
    r = {b->xlo - m, b->ylo - m, b->xhi + m, b->yhi + m};
  } else if (selection.kind == PickResult::Kind::Cell) {
    r = snap->cell(selection.id).bbox();
    const Dbu m = std::max<Dbu>(r.width(), r.height()) * 6;
    r = {r.xlo - m, r.ylo - m, r.xhi + m, r.yhi + m};
  } else if (selection.kind == PickResult::Kind::Net) {
    r = snap->net_bbox(selection.id);
    const Dbu m = std::max<Dbu>({r.width(), r.height(), snap->row_height() * 4}) / 4;
    r = {r.xlo - m, r.ylo - m, r.xhi + m, r.yhi + m};
  } else if (const auto b = metal_of(selection)) {
    r = b->box;
    const Dbu m = std::max<Dbu>(std::max(r.width(), r.height()) / 4, std::min(r.width(), r.height()) * 4);
    r = {r.xlo - m, r.ylo - m, r.xhi + m, r.yhi + m};
  } else if (selection.kind != PickResult::Kind::Pin) {
    return;
  } else {
    const Point p = snap->pin_location(selection.id);
    const Dbu m = std::max<Dbu>(snap->row_height() * 6, 100);
    r = {p.x - m, p.y - m, p.x + m, p.y + m};
  }
  go_to(fit_cam(r), animate, true);
}

void App::sync_heatmaps() {
  heatmaps.clear();
  heatmaps.push_back({"Cell density (live)", "density", "area ratio", true});
  heatmaps.push_back({"Pin density (live)", "pins", "pins/um^2", true});
  heatmaps.push_back({"Overflow (visible layers)", "overflow", "tracks", false});
  if (auto q = session.qor())
    for (const QorMap& m : q->maps) heatmaps.push_back({m.name, "qor:" + m.name, m.unit, false});
}

bool App::overflow_on() const {
  return heatmap >= 0 && heatmap < static_cast<int>(heatmaps.size()) && heatmaps[static_cast<std::size_t>(heatmap)].key == "overflow";
}

bool App::set_heatmap(std::string_view name, std::string* why) {
  sync_heatmaps();
  if (name == "off" || name == "none") {
    heatmap = -1;
    return true;
  }
  for (std::size_t i = 0; i < heatmaps.size(); ++i) {
    const HeatmapEntry& h = heatmaps[i];
    if (h.key == name || h.name == name || h.key == "qor:" + std::string(name)) {
      heatmap = static_cast<int>(i);
      heat_auto_range = true;
      return true;
    }
  }
  if (why) *why = "no heatmap '" + std::string(name) + "' (see 'heatmaps'; QoR maps appear after 'qor' or a flow)";
  return false;
}

std::string App::heatmap_list() const {
  std::string s;
  for (const HeatmapEntry& h : heatmaps) s += std::format("{:<34} {}{}\n", h.key, h.name, h.key.starts_with("qor:") ? " (QoR)" : "");
  if (!session.qor()) s += "(QoR maps: run 'qor' or a flow)";
  else if (!s.empty()) s.pop_back();
  return s;
}

bool App::screenshot(const std::string& path, std::string* why) {
  if (path.empty()) {
    if (why) *why = "empty path";
    return false;
  }
  screenshot_path_ = path;
  return true;
}

bool App::view_settled() const {
  if (!session.has_design()) return !session.busy();
  if (session.busy() || anim_active_ || view_changed_ || detail_pending_) return false;
  auto snap = session.snapshot();
  if (!scene_ || !snap || scene_->version != snap->version()) return false;
  if (!worker_->idle()) return false;
  if (selecting() || sel_worker_->view_pending()) return false;
  if (several && (asked_set_ != several || asked_version_ != scene_->version || asked_routes_ != session.routes())) return false;
  if (detail_wanted_) {
    if (!detail_ || detail_->version != scene_->version) return false;
    const bool want_routes = (layers.wires_on() && layers.any_metal_visible()) || layers.visible(LayerSet::kVias);
    if ((want_routes || detail_->opts.routes) && detail_->opts.routes != session.routes()) return false;
  }
  return true;
}

std::string App::stats() const {
  std::string s;
  auto snap = session.snapshot();
  if (snap) {
    s += std::format("design {} ({}): {} cells, {} nets, {} pins, version {}\n", snap->name(), session.source(),
                     snap->num_cells(), snap->num_nets(), snap->num_pins(), snap->version());
    s += std::format("loaded in {:.3f} s\n", session.load_seconds());
  } else {
    s += "no design\n";
  }
  if (scene_)
    s += std::format("scene: {} std cells, {} macros, {}x{} tiles, built in {:.1f} ms (density {:.1f} ms)\n",
                     scene_->num_std, scene_->num_macros, scene_->tiles_x, scene_->tiles_y, scene_->build_ms,
                     scene_->density_ms);
  if (detail_)
    s += std::format("detail: {} pins, {} nets, {} wires ({} NDR width), {} vias, {} PG shapes, {} obstructions in {:.1f} ms{}\n", detail_->pins.size(),
                     detail_->nets, detail_->wires.size(), detail_->ndr_wires, detail_->num_vias, detail_->pg.size(), detail_->obs.size(), detail_->build_ms,
                     detail_->truncated ? " (truncated)" : "");
  s += std::format("view: {:.4g} um/px, mode {}, {} cells in view\n", view_.world_per_px() / std::max(1e-12, dbu_per_um() > 0 ? dbu_per_um() : 1.0),
                   density_mode_ ? "density" : detail_wanted_ ? "cells+detail" : "cells", fstats.visible_cells);
  s += std::format("frame: cpu {:.2f} ms, gpu {:.2f} ms, wall {:.1f} ms; time to first frame {:.0f} ms, first scene {:.0f} ms\n",
                   fstats.cpu_ms, fstats.gpu_ms, fstats.frame_ms, ttff_ms, t_scene_ms);
  if (renderer_) s += std::format("renderer: {}, {:.1f} MB on GPU\n", renderer_->describe(), renderer_->gpu_bytes() / 1e6);
  s += std::format("jobs: {} ({} threads of {})", session.busy() ? session.job_kind() : "idle", session.job_threads(),
                   par::hardware_threads());
  return s;
}

std::string App::selection_text() const {
  if (several) {
    const auto snap = session.snapshot();
    return snap ? selection_summary(*snap, *several, several_totals) : std::string();
  }
  const std::string d = describe(selection);
  if (d.empty()) return {};
  return selection.kind == PickResult::Kind::Cell ? "cell " + d : d;
}

void App::pull_assistant() {
  assist::Assistant* a = ai.assistant();
  if (!a) return;
  if (a->transcript_size() < chat_seen) chat_seen = 0;  // reset
  for (const auto& e : a->transcript(chat_seen)) {
    ++chat_seen;
    using K = assist::Assistant::Entry::Kind;
    switch (e.kind) {
      case K::Assistant:
        say("ai> " + e.text, 0);
        break;
      case K::ToolCall:
        say("    ai runs " + e.text, 3);
        break;
      case K::Error:
        say("ai: " + e.text, 2);
        toast("Assistant: " + e.text, 2);
        break;
      case K::Info:
        say("ai: " + e.text, 3);
        break;
      default:
        break;
    }
  }
  if (auto c = a->pending_confirmation(); c && !show_chat) {
    show_chat = true;
    toast("The assistant asks to run " + c->title + ": confirm in the Assistant panel", 1);
  }
}

std::string App::describe(const Selection& sel) const {
  auto snap = session.snapshot();
  if (!snap || sel.empty()) return {};
  switch (sel.kind) {
    case PickResult::Kind::Cell: {
      const Cell& c = snap->cell(sel.id);
      return std::format("{} ({}{})", snap->cell_name(sel.id), c.is_macro ? "macro " : "", snap->cell_master(sel.id));
    }
    case PickResult::Kind::Net: {
      const Id rule = snap->net(sel.id).rule;
      const auto rules = snap->route_rules();
      return std::format("net {} ({} pins{})", snap->net_name(sel.id), snap->net_pins(sel.id).size(),
                         rule >= 0 && static_cast<std::size_t>(rule) < rules.size()
                             ? ", rule " + rules[static_cast<std::size_t>(rule)].name
                             : "");
    }
    case PickResult::Kind::Pin: {
      const Pin& p = snap->pin(sel.id);
      const auto tech = session.tech();
      bool assumed = false;
      std::string on = pin_layer_names(*snap, tech ? &tech->stack : nullptr, sel.id, &assumed);
      if (!on.empty()) on = std::format(" ({}{})", on, assumed ? ", assumed" : "");
      return p.cell == kInvalidId ? std::format("I/O pin {}{}", snap->pin_name(sel.id), on)
                                  : std::format("pin {}/{}{}", snap->cell_name(p.cell), snap->pin_name(sel.id), on);
    }
    case PickResult::Kind::Pg:
    case PickResult::Kind::Obs: {
      const auto b = metal_of(sel);
      const auto tech = session.tech();
      if (!b) return {};
      const char* unit = dbu_per_um() > 0 ? " um" : "";
      const std::string on = std::format("on {}, {} x {}{}", tech->stack.layers[static_cast<std::size_t>(b->layer)].name,
                                         um(b->box.width()), um(b->box.height()), unit);
      if (sel.kind == PickResult::Kind::Obs)
        return std::format("obstruction {}, of {}{} ({})", on, snap->cell(sel.id).is_macro ? "macro " : "cell ",
                           snap->cell_name(sel.id), snap->cell_master(sel.id));
      const PgNetwork& P = *tech->pg;
      const auto i = static_cast<std::size_t>(sel.id), nw = P.wires.size();
      return i < nw ? std::format("{}: wire {}", pg_net_text(sel), on)
                    : std::format("{}: via {} {}", pg_net_text(sel), (*tech->via_types)[P.vias[i - nw].type].name, on);
    }
    default:
      return {};
  }
}

// --- Frame ------------------------------------------------------------------------

Point App::screen_to_world(double sx, double sy) const {
  return {static_cast<Dbu>(std::llround(view_.cx + (sx - view_.fb_w * 0.5) / view_.scale)),
          static_cast<Dbu>(std::llround(view_.cy - (sy - view_.fb_h * 0.5) / view_.scale))};
}

void App::zoom_at(double sx, double sy, double f) {
  finish_anim();
  const double wx = view_.cx + (sx - view_.fb_w * 0.5) / view_.scale;
  const double wy = view_.cy - (sy - view_.fb_h * 0.5) / view_.scale;
  const double s = clamp_scale(view_.scale * f);
  view_.scale = s;
  view_.cx = wx - (sx - view_.fb_w * 0.5) / s;
  view_.cy = wy + (sy - view_.fb_h * 0.5) / s;
}

void App::pan_px(double dx, double dy) {
  finish_anim();
  view_.cx -= dx / view_.scale;
  view_.cy += dy / view_.scale;
}

void App::sync_design() {
  if (session.generation() == generation_) return;
  generation_ = session.generation();
  worker_->reset();
  scene_.reset();
  detail_.reset();
  cancel_selection_changes();
  sel_worker_->cancel();  // A highlight, too.
  asked_set_.reset();
  asked_routes_.reset();
  several.reset();
  selection = hover = {};
  clicked_wire.reset();
  selected_wires.clear();
  selected_vias.clear();
  detail_pending_ = false;
  sel_built_ = {};
  back_.clear();
  anim_active_ = false;
  requested_scene_version_ = ~std::uint64_t{0};
  if (auto t = session.tech()) layers.set_metals(t->stack);
  fit_pending_ = true;
  heatmap = -1;
  heat_src_ = nullptr;
  heat_idx_ = -2;
  if (renderer_)
    for (int b = 0; b < static_cast<int>(BufferId::Count); ++b) renderer_->upload(static_cast<BufferId>(b), {});
  sync_heatmaps();
}

void App::upload_scene() {
  Renderer& r = *renderer_;
  r.upload(BufferId::Cells, scene_->cells);
  r.upload(BufferId::Macros, scene_->macros);
  r.upload(BufferId::IoPins, scene_->io_pins);
  r.upload(BufferId::Rows, scene_->rows);
  r.upload_image(ImageId::Density, scene_->density);
  const float w = static_cast<float>(scene_->die.width()), h = static_cast<float>(scene_->die.height());
  const std::uint32_t st = style::make(LayerSet::kDie);
  const Instance die[] = {{0, 0, w, 0, st}, {w, 0, w, h, st}, {w, h, 0, h, st}, {0, h, 0, 0, st}};
  r.upload(BufferId::Die, die);
  // GCell grid lines.
  if (auto t = session.tech()) {
    const BinGrid& g = t->grid;
    std::vector<Instance> lines;
    const std::uint32_t gs = style::make(LayerSet::kGcellGrid);
    const float gx0 = scene_->fx(g.region().xlo), gy0 = scene_->fy(g.region().ylo);
    const float gx1 = scene_->fx(g.region().xhi), gy1 = scene_->fy(g.region().yhi);
    for (int ix = 0; ix <= g.nx(); ++ix) {
      const float x = ix == g.nx() ? gx1 : scene_->fx(g.bin_rect(ix, 0).xlo);
      lines.push_back({x, gy0, x, gy1, gs});
    }
    for (int iy = 0; iy <= g.ny(); ++iy) {
      const float y = iy == g.ny() ? gy1 : scene_->fy(g.bin_rect(0, iy).ylo);
      lines.push_back({gx0, y, gx1, y, gs});
    }
    r.upload(BufferId::Grid, lines);
  }
  sel_version_ = 0;     // selection geometry follows the scene
}

void App::upload_detail() {
  renderer_->upload(BufferId::Pins, detail_->pins);
  renderer_->upload(BufferId::Wires, detail_->wires);
  renderer_->upload(BufferId::Vias, detail_->vias);
  renderer_->upload(BufferId::Pg, detail_->pg);
  renderer_->upload(BufferId::Obs, detail_->obs);
}

void App::request_detail_if_needed() {
  detail_wanted_ = false;
  if (!scene_) return;
  // Pins once cells are clearly visible. Wires and vias at any zoom: their
  // layers are off until someone turns them on to see them.
  const double cell_h_px = scene_->avg_cell_h * view_.scale;
  const bool close = !density_mode_ && cell_h_px >= 10.0 && fstats.visible_cells <= 300000;
  const bool pins = close && layers.visible(LayerSet::kPins);
  const auto routes = session.routes();
  const bool wires = routes && layers.wires_on() && layers.any_metal_visible();
  const auto tech = session.tech();
  const auto pg = tech && layers.visible(LayerSet::kPg) && layers.any_metal_visible() ? tech->pg : nullptr;
  const bool vias = (routes || pg) && layers.visible(LayerSet::kVias);
  const LayerMask via_shapes = vias && tech ? visible_cuts(*tech, view_.scale) : LayerMask();
  // Obstructions of macros at any zoom, of the std cells once their pins show.
  const auto obs = tech && layers.visible(LayerSet::kObs) && layers.any_metal_visible() ? tech->obs : nullptr;
  if (!pins && !wires && !vias && !pg && !obs) return;
  detail_wanted_ = true;
  const double hw = view_.fb_w * 0.5 / view_.scale, hh = view_.fb_h * 0.5 / view_.scale;
  const Rect vis{static_cast<Dbu>(view_.cx - hw), static_cast<Dbu>(view_.cy - hh), static_cast<Dbu>(view_.cx + hw),
                 static_cast<Dbu>(view_.cy + hh)};
  const std::tuple key((pins ? 1u : 0) | (wires ? 2 : 0) | (vias ? 4 : 0) | (ndr_only ? 8 : 0) | (pg ? 16 : 0) |
                            (obs ? 32 : 0) | (obs && close ? 64 : 0),
                      wires || vias || pg || obs ? layers.visible_mask() : LayerSet::Mask(), via_shapes, vias ? tech ? tech->via_types.get() : nullptr : nullptr);
  const auto want_routes = wires || vias ? routes : nullptr;
  auto covers = [&](const Rect& w) {
    return w.xlo <= vis.xlo && w.ylo <= vis.ylo && w.xhi >= vis.xhi && w.yhi >= vis.yhi;
  };
  const bool have = detail_ && detail_->version == scene_->version && covers(detail_->window) &&
                    detail_->opts.routes == want_routes && detail_layers_key_ == key && !detail_pending_;
  const bool asked = detail_pending_ && covers(pending_detail_.window) && detail_layers_key_ == key &&
                     pending_detail_.routes == want_routes && pending_detail_version_ == scene_->version;
  if (have || asked) return;
  // While a job publishes, keep a stale detail a little longer (saves work).
  if (detail_ && session.busy() && covers(detail_->window) && now_ms() - last_detail_request_ms_ < 500) return;
  DetailOptions o;
  o.window = {vis.xlo - static_cast<Dbu>(hw), vis.ylo - static_cast<Dbu>(hh), vis.xhi + static_cast<Dbu>(hw),
              vis.yhi + static_cast<Dbu>(hh)};
  o.pins = pins;
  o.wires = wires;
  o.vias = vias;
  o.only_ndr = ndr_only;
  o.layer_mask = layers.visible_mask();
  o.routes = want_routes;
  o.pg = pg;
  o.via_types = tech ? tech->via_types : nullptr;
  o.via_shapes = via_shapes;
  o.obs = obs;
  o.cell_obs = close;
  pending_detail_ = o;
  pending_detail_version_ = scene_->version;
  detail_pending_ = true;
  detail_layers_key_ = key;
  last_detail_request_ms_ = now_ms();
  worker_->request_detail(scene_, o);
}

void App::update_selection_geometry() {
  auto snap = scene_ ? scene_->snap : nullptr;
  if (!snap) return;
  // Gone from the design since.
  if (!selection.empty() && drop_removed(*snap, std::make_shared<const SelectionSet>(make_selection_set(selection)))->empty()) {
    selection = {};
    clicked_wire.reset();
  }
  if (several) return update_several_geometry();
  const auto routes = session.routes();
  if (sel_built_ == selection && sel_version_ == snap->version() && sel_routes_ == routes) return;
  // New routes may not have the clicked segment (the net stays selected).
  if (sel_routes_ != routes) clicked_wire.reset();
  sel_routes_ = routes;
  sel_built_ = selection;
  sel_version_ = snap->version();
  selected_wires.clear();
  selected_vias.clear();
  fly_lines = fly_lines_left_out = 0;
  std::vector<Instance> rects, wires, guides, marks;
  const std::uint32_t rs = style::make(LayerSet::kStdCells);
  auto add_cell = [&](Id c) {
    const Rect b = snap->cell(c).bbox();
    rects.push_back({scene_->fx(b.xlo), scene_->fy(b.ylo), scene_->fx(b.xhi), scene_->fy(b.yhi), rs});
  };
  auto add_pin = [&](Id p) {
    const Point q = snap->pin_location(p);
    marks.push_back({scene_->fx(q.x), scene_->fy(q.y), 3.0f, 0, style::make(LayerSet::kPins, style::kMarker)});
  };
  auto add_net = [&](Id n) {
    if (routes) net_wires(*routes, n, *scene_, wires);
    fly_lines_left_out += net_guides(routes.get(), n, *scene_, guides, kMaxFlyLines);
  };
  if (selection.kind == PickResult::Kind::Cell && static_cast<std::size_t>(selection.id) < snap->num_cells()) {
    add_cell(selection.id);
    int nets = 0;
    for (Id p : snap->cell_pins(selection.id)) {
      add_pin(p);
      const Id n = snap->pin(p).net;
      // Huge nets (clocks) would hide the cell's other nets.
      if (n != kInvalidId && snap->net_pins(n).size() <= 5000 && nets++ < 200) add_net(n);
    }
  } else if (selection.kind == PickResult::Kind::Net && static_cast<std::size_t>(selection.id) < snap->num_nets()) {
    add_net(selection.id);
    std::array<LayerWires, LayerSet::kMaxLayers> per{};
    for (const Instance& w : wires) {
      LayerWires& l = per[static_cast<std::size_t>(style::layer_of(w.style))];
      ++l.count;
      l.length += std::abs(static_cast<double>(w.x1) - w.x0) + std::abs(static_cast<double>(w.y1) - w.y0);
      l.width = style::width_of(w.style);
      l.ndr = style::is_ndr(w.style);
    }
    for (int i = 0; i < LayerSet::kMaxLayers; ++i)
      if (per[static_cast<std::size_t>(i)].count) {
        per[static_cast<std::size_t>(i)].layer = i;
        selected_wires.push_back(per[static_cast<std::size_t>(i)]);
      }
    std::map<std::int32_t, std::size_t> types;
    if (routes)
      for (const RouteShapes::Via& v : routes->vias(selection.id))
        for (std::size_t l = v.lo; l < v.hi; l = v.type() >= 0 ? v.hi : l + 1)
          if (const std::int32_t t = routes->via_type(v, l); t >= 0) ++types[t];
    selected_vias.assign(types.begin(), types.end());
    if (wires.empty()) fly_lines = guides.size();
    if (clicked_wire) wires.push_back(*clicked_wire);  // last: drawn in the selection color
    for (Id p : snap->net_pins(selection.id)) add_pin(p);
  } else if (selection.kind == PickResult::Kind::Pin && static_cast<std::size_t>(selection.id) < snap->num_pins()) {
    add_pin(selection.id);
    if (snap->pin(selection.id).net != kInvalidId) add_net(snap->pin(selection.id).net);
  } else if (const auto m = metal_of(selection)) {
    const Rect& b = m->box;
    rects.push_back({scene_->fx(b.xlo), scene_->fy(b.ylo), scene_->fx(b.xhi), scene_->fy(b.yhi), rs});
  }
  renderer_->upload(BufferId::SelRects, rects);
  renderer_->upload(BufferId::SelWires, wires);
  renderer_->upload(BufferId::SelGuides, guides);
  renderer_->upload(BufferId::SelMarkers, marks);
}

void App::update_several_geometry() {
  const double hw = view_.fb_w * 0.5 / view_.scale, hh = view_.fb_h * 0.5 / view_.scale;
  const auto rect = [&](double k) {
    return Rect{static_cast<Dbu>(view_.cx - k * hw), static_cast<Dbu>(view_.cy - k * hh), static_cast<Dbu>(view_.cx + k * hw),
                static_cast<Dbu>(view_.cy + k * hh)};
  };
  const Rect vis = rect(1.0);
  const auto routes = session.routes();
  if (const auto v = sel_worker_->take_view(); v && v->set == several) {
    const SelectionHighlight& h = v->highlight;
    if (v->alive != v->set) {
      if (asked_set_ == several) asked_set_ = v->alive;
      set_selection(v->alive);
    }
    several_totals = v->totals;
    selected_wires.clear();
    selected_vias.clear();
    fly_lines = fly_lines_left_out = 0;
    nets_without_wires = h.nets_without_wires;
    nets_without_lines = h.nets_without_lines;
    cells_in_window_ = h.cells_in_window;
    rects_complete_ = h.rects_complete;
    rects_window_ = h.window;
    renderer_->upload(BufferId::SelRects, h.rects);
    renderer_->upload(BufferId::SelWires, h.wires);
    renderer_->upload(BufferId::SelGuides, h.lines);
    renderer_->upload(BufferId::SelMarkers, h.markers);
    if (h.image && selected_image_.lock() != h.image) renderer_->upload_image(ImageId::Selected, *h.image);
    selected_image_ = h.image;
    if (!several) return;  // At most one is left: the next frame draws it.
  }
  // With very many cells, those near the view have rectangles: ask again
  // when it leaves their window, or came much closer and there were too many.
  const bool left = asked_window_.xlo > vis.xlo || asked_window_.ylo > vis.ylo || asked_window_.xhi < vis.xhi || asked_window_.yhi < vis.yhi;
  const bool closer = !rects_complete_ && asked_window_.width() > 3 * vis.width();
  const bool same = asked_set_ == several && asked_version_ == scene_->version && asked_routes_ == routes;
  if (same && !(cells_in_window_ && !sel_worker_->view_pending() && (left || closer))) return;
  asked_set_ = several;
  asked_version_ = scene_->version;
  asked_routes_ = routes;
  asked_window_ = rect(2.0);
  sel_worker_->request_view(several, scene_, routes, session.tech(), asked_window_);
}

void App::update(int fb_w, int fb_h, float fb_scale) {
  const auto t0 = std::chrono::steady_clock::now();
  view_.fb_w = std::max(1, fb_w);
  view_.fb_h = std::max(1, fb_h);
  ui_scale = fb_scale;
  session.poll();
  pull_log();
  ai.pump(session, *this);
  pull_assistant();
  sync_design();
  take_selection_replies();
  if (session.qor() && heatmaps.size() <= kLiveMaps) sync_heatmaps();
  if (!session.qor() && heatmaps.size() > kLiveMaps) sync_heatmaps();

  // Scene: rebuild whenever a newer snapshot is out (latest wins).
  if (auto snap = session.snapshot()) {
    const bool want_pd = heatmap == 1;
    const bool pd_missing = want_pd && scene_ && scene_->pin_density.empty();
    if (snap->version() != requested_scene_version_ || (pd_missing && !pin_density_wanted_)) {
      pin_density_wanted_ = want_pd;
      SceneOptions o;
      o.pin_density = want_pd;
      worker_->request_scene(snap, o);
      requested_scene_version_ = snap->version();
      last_scene_request_ms_ = now_ms();
    }
    if (!want_pd) pin_density_wanted_ = false;
  }
  if (auto sc = worker_->scene(); sc && sc != scene_) {
    scene_ = sc;
    view_.origin = scene_->origin;
    upload_scene();
    if (t_scene_ms < 0) t_scene_ms = now_ms();
  }
  if (scene_ && (fit_pending_ || !have_view_)) zoom_fit();
  step_anim();
  view_.origin = scene_ ? scene_->origin : Point{};

  // Level of detail.
  fstats.visible_cells = 0;
  if (scene_) {
    const double hw = view_.fb_w * 0.5 / view_.scale, hh = view_.fb_h * 0.5 / view_.scale;
    int ix0, iy0, ix1, iy1;
    scene_->tiles_for({static_cast<Dbu>(view_.cx - hw), static_cast<Dbu>(view_.cy - hh), static_cast<Dbu>(view_.cx + hw),
                       static_cast<Dbu>(view_.cy + hh)},
                      ix0, iy0, ix1, iy1);
    for (int iy = iy0; iy <= iy1; ++iy) {
      const auto [b, e] = scene_->tile_row_range(iy, ix0, ix1);
      fstats.visible_cells += e - b;
    }
    // The density image is for views with more cells than pixels to show
    // them; fewer cells are always drawn one by one, however small.
    density_mode_ = scene_->avg_cell_h * view_.scale < 2.5 && fstats.visible_cells > kDensityMinCells;
  }
  request_detail_if_needed();
  view_changed_ = false;
  if (auto d = worker_->detail(); d && d != detail_) {
    detail_ = d;
    detail_pending_ = false;
    upload_detail();
    if (t_detail_ms < 0) t_detail_ms = now_ms();
  }
  update_selection_geometry();

  // Heatmap image: upload when the selection or its source changes.
  if (heatmap >= 0 && heatmap < static_cast<int>(heatmaps.size()) && scene_) {
    const HeatmapEntry& h = heatmaps[static_cast<std::size_t>(heatmap)];
    const ScalarImage* img = nullptr;
    const void* src = nullptr;
    ScalarImage tmp;
    std::shared_ptr<const QorReport> q;
    LayerMask metals;
    if (h.key == "density") {
      img = &scene_->density;
      src = scene_.get();
    } else if (h.key == "pins") {
      if (!scene_->pin_density.empty()) {
        img = &scene_->pin_density;
        src = scene_.get();
      }
    } else if (h.key == "overflow") {
      // Sums a few layers over the GCells: a millisecond or so, and only
      // when the layers or the routes change.
      const auto u = session.usage();
      metals = visible_metals();
      src = u.get();
      if (!u || metals.none()) heat_idx_ = -2;  // Nothing to show.
      else if (src != heat_src_ || heatmap != heat_idx_ || metals != heat_metals_) {
        tmp = overflow_image(*u, metals);
        img = &tmp;
      }
    } else if ((q = session.qor())) {
      src = q.get();
      if (src != heat_src_ || heatmap != heat_idx_) {
        if (const QorMap* m = q->map(h.key.substr(4))) {
          tmp.w = m->nx;
          tmp.h = m->ny;
          tmp.region = m->region;
          tmp.values = m->values;
          tmp.vmin = tmp.values.empty() ? 0 : *std::min_element(tmp.values.begin(), tmp.values.end());
          tmp.vmax = tmp.values.empty() ? 1 : *std::max_element(tmp.values.begin(), tmp.values.end());
          img = &tmp;
        }
      }
    }
    if (img && (src != heat_src_ || heatmap != heat_idx_ || metals != heat_metals_)) {
      renderer_->upload_image(ImageId::Heatmap, *img);
      if (heat_auto_range || heatmap != heat_idx_) {
        heat_vmin = std::min(0.0f, img->vmin);
        heat_vmax = img->vmax > heat_vmin ? img->vmax : heat_vmin + 1.0f;
      }
      heat_src_ = src;
      heat_metals_ = metals;
      heat_idx_ = heatmap;
    }
  }

  // Hover tooltip target (after the mouse rests).
  if (!hover_done_ && now_ms() - last_move_ms_ > 250 && scene_ && !mouse_over_ui && !script_running()) {
    const auto tech = session.tech();
    PickContext ctx{scene_.get(), detail_wanted_ ? detail_.get() : nullptr, &layers, view_.world_per_px(), 4.0 * std::max(1.0f, ui_scale), tech.get()};
    const PickResult r = pick(ctx, screen_to_world(mouse_x, mouse_y));
    hover = {r.kind, r.id, r.part};
    hover_done_ = true;
  }

  // Benchmark motion.
  if (g_bench_active) {
    if (g_bench.motion == "pan") pan_px(view_.fb_w * 0.004, 0);
    if (g_bench.motion == "zoom") zoom_at(view_.fb_w * 0.5, view_.fb_h * 0.5, (g_bench.done / 30) % 2 ? 1.03 : 1 / 1.03);
  }
  update_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void App::render() {
  const auto t0 = std::chrono::steady_clock::now();
  Renderer& r = *renderer_;
  r.begin_frame(view_, kBackground);
  if (scene_) {
    DrawStyle st;
    for (int i = 0; i < layers.size() && i < LayerSet::kMaxLayers; ++i) st.palette[static_cast<std::size_t>(i)] = layers[i].color;
    st.layers = std::min(layers.size(), LayerSet::kMaxLayers);
    st.visible_mask = layers.visible_mask();
    const double row_px = scene_->snap->row_height() * view_.scale;
    const double cell_w_px = scene_->avg_cell_w * view_.scale;

    // Rows (faint, only when they are a few pixels apart).
    if (layers.visible(LayerSet::kRows) && row_px > 5) {
      DrawStyle s = st;
      s.line_px = 1.0f;
      s.alpha = static_cast<float>(std::clamp((row_px - 5) / 10, 0.0, 1.0));
      r.draw_segments(BufferId::Rows, 0, r.size(BufferId::Rows), s);
    }
    // With the NDR filter on, cells and macros step back behind the wires.
    const float back = ndr_only ? 0.35f : 1.0f;
    // Std cells: density image when cells are below ~2 px, else rectangles of the tiles in view.
    std::size_t drawn = 0;
    if (density_mode_) {
      if (layers.visible(LayerSet::kStdCells)) {
        ImageStyle is;
        is.mono = true;
        is.color = layers[LayerSet::kStdCells].color;
        is.vmin = 0;
        // Full color = bin full of cells. Not the image's maximum: one spot
        // where cells pile up would fade all the others.
        is.vmax = 1.0f;
        is.alpha = 0.95f * back;
        // Bins smaller than a pixel: crisp sampling would skip some.
        is.linear = scene_->die.width() * view_.scale < scene_->density.w;
        r.draw_image(ImageId::Density, is);
      }
    } else {
      DrawStyle s = st;
      s.fill_alpha = cell_w_px > 8 ? 0.42f : 0.8f;
      s.alpha = back;
      s.border_px = cell_w_px > 8 ? 1.0f : 0.0f;
      s.min_px = fstats.visible_cells <= 4000 ? 3.0f : 1.0f;
      const double hw = view_.fb_w * 0.5 / view_.scale + scene_->max_cell_w;
      const double hh = view_.fb_h * 0.5 / view_.scale + scene_->max_cell_h;
      int ix0, iy0, ix1, iy1;
      scene_->tiles_for({static_cast<Dbu>(view_.cx - hw), static_cast<Dbu>(view_.cy - hh),
                         static_cast<Dbu>(view_.cx + hw), static_cast<Dbu>(view_.cy + hh)},
                        ix0, iy0, ix1, iy1);
      for (int iy = iy0; iy <= iy1; ++iy) {
        const auto [b, e] = scene_->tile_row_range(iy, ix0, ix1);
        r.draw_rects(BufferId::Cells, b, e - b, s);
        drawn += e - b;
      }
    }
    // Macros.
    {
      DrawStyle s = st;
      s.fill_alpha = 0.28f;
      s.alpha = back;
      s.border_px = 1.5f;
      s.min_px = 2.0f;
      r.draw_rects(BufferId::Macros, 0, r.size(BufferId::Macros), s);
    }
    // Heatmap overlay.
    const auto draw_heatmap = [&] {
      if (heatmap < 0 || heatmap != heat_idx_ || !r.has_image(ImageId::Heatmap)) return;
      ImageStyle is;
      is.diverging = overflow_on();
      is.vmin = heat_vmin;
      is.vmax = heat_vmax;
      is.alpha = heat_alpha;
      r.draw_image(ImageId::Heatmap, is);
    };
    if (!overflow_on()) draw_heatmap();
    // Obstructions and power/ground metal of the visible routing layers, in
    // patterns, under everything else that is on them.
    const auto draw_metal = [&](int layer, BufferId buf, const std::vector<std::uint32_t>& begin) {
      if (!detail_wanted_ || !detail_ || !layers.visible(layer)) return;
      DrawStyle s = st;
      s.alpha = overflow_on() ? 0.25f : 0.8f;
      s.min_px = 1.0f;
      s.pattern_px = std::max(1.0f, ui_scale);
      s.border_px = std::max(1.0f, ui_scale * 0.75f);
      for (std::size_t l = 0; l + 1 < begin.size(); ++l)
        if (begin[l + 1] > begin[l] && layers.visible(static_cast<int>(l))) r.draw_rects(buf, begin[l], begin[l + 1] - begin[l], s);
    };
    if (detail_) {
      draw_metal(LayerSet::kObs, BufferId::Obs, detail_->obs_begin);
      draw_metal(LayerSet::kPg, BufferId::Pg, detail_->pg_begin);
    }
    // Tracks of the visible routing layers, under the wires. Only those in
    // view are built, and none closer than a few pixels: at most a few
    // hundred lines per layer, cheap enough for every frame.
    tracks_too_dense_ = false;
    if (const auto t = session.tech(); t && layers.visible(LayerSet::kTracks)) {
      const double hw = view_.fb_w * 0.5 / view_.scale, hh = view_.fb_h * 0.5 / view_.scale;
      const Rect in_view{static_cast<Dbu>(std::floor(view_.cx - hw)), static_cast<Dbu>(std::floor(view_.cy - hh)),
                         static_cast<Dbu>(std::ceil(view_.cx + hw)), static_cast<Dbu>(std::ceil(view_.cy + hh))};
      track_lines_.clear();
      for (int l = 0; l < layers.num_metals(); ++l)
        if (layers.visible(layers.metal_layer(l)) &&
            !visible_tracks(*t, l, in_view, scene_->origin, view_.scale, 5.0 * std::max(1.0f, ui_scale), track_lines_))
          tracks_too_dense_ = true;
      if (!track_lines_.empty()) {
        r.upload(BufferId::Tracks, track_lines_);
        DrawStyle s = st;
        s.line_px = 1.0f;
        s.alpha = 0.45f;
        r.draw_segments(BufferId::Tracks, 0, track_lines_.size(), s);
      }
    }
    // Detail: wires bottom-up, vias, pins.
    if (detail_wanted_ && detail_) {
      DrawStyle s = st;
      s.line_px = static_cast<float>(std::clamp(row_px / 40.0, 1.0, 2.5) * std::max(1.0f, ui_scale * 0.75f));
      s.alpha = overflow_on() ? 0.2f : 0.85f;  // Faint, or they would tint the overflow colors.
      const auto& lb = detail_->layer_begin;
      for (std::size_t l = 0; layers.wires_on() && l + 1 < lb.size(); ++l)
        if (lb[l + 1] > lb[l] && layers.visible(static_cast<int>(l)))
          r.draw_segments(BufferId::Wires, lb[l], lb[l + 1] - lb[l], s);
      DrawStyle m = st;
      m.alpha = 0.9f;
      if (layers.visible(LayerSet::kVias)) {
        // With the metal of layers that are off, too: a via is shown whole.
        DrawStyle v = m;
        v.visible_mask.set();
        v.fill_alpha = 0.7f;
        v.border_px = std::max(1.0f, ui_scale * 0.75f);
        v.alpha = overflow_on() ? 0.3f : 0.9f;
        r.draw_rects(BufferId::Vias, 0, r.size(BufferId::Vias), v);
      }
      if (row_px >= 10) r.draw_rects(BufferId::Pins, 0, r.size(BufferId::Pins), m);
    }
    // The overflow view needs its layers on, so it goes over their wires.
    if (overflow_on()) draw_heatmap();
    // I/O pins, die outline, GCell grid.
    {
      DrawStyle m = st;
      r.draw_rects(BufferId::IoPins, 0, r.size(BufferId::IoPins), m);
      DrawStyle s = st;
      s.line_px = 1.5f * std::max(1.0f, ui_scale * 0.75f);
      r.draw_segments(BufferId::Die, 0, 4, s);
      s.line_px = 1.0f;
      s.alpha = 0.8f;
      r.draw_segments(BufferId::Grid, 0, r.size(BufferId::Grid), s);
    }
    // The region steps work in.
    if (const auto& reg = session.region()) {
      const Instance box[] = {{scene_->fx(reg->xlo), scene_->fy(reg->ylo), scene_->fx(reg->xhi), scene_->fy(reg->yhi),
                               style::make(LayerSet::kStdCells)}};
      r.upload(BufferId::Region, box);
      DrawStyle s = st;
      s.visible_mask.set();
      s.override_color = true;
      s.color = kRegion;
      s.outline_only = true;
      s.border_px = 3.0f * std::max(1.0f, ui_scale * 0.75f);
      s.min_px = 6.0f;
      r.draw_rects(BufferId::Region, 0, 1, s);
    }
    // Selection on top.
    if (!selection.empty() || several) {
      // Too many cells for rectangles: where they are.
      const Rect& w = rects_window_;
      const double hw = view_.fb_w * 0.5 / view_.scale, hh = view_.fb_h * 0.5 / view_.scale;
      if (several && cells_in_window_ && r.has_image(ImageId::Selected) &&
          (!rects_complete_ || static_cast<double>(w.xlo) > view_.cx - hw || static_cast<double>(w.xhi) < view_.cx + hw ||
           static_cast<double>(w.ylo) > view_.cy - hh || static_cast<double>(w.yhi) < view_.cy + hh)) {
        ImageStyle is;
        is.mono = true;
        is.color = kSelect;
        is.vmin = 0;
        is.vmax = 1.0f;
        is.alpha = 0.85f;
        is.linear = scene_->die.width() * view_.scale < 1024;
        r.draw_image(ImageId::Selected, is);
      }
      DrawStyle s = st;
      s.visible_mask.set();
      s.override_color = true;
      s.line_px = 2.0f * std::max(1.0f, ui_scale * 0.75f);
      const std::size_t nw = r.size(BufferId::SelWires);
      s.line_px = 1.5f * std::max(1.0f, ui_scale * 0.75f);
      s.color = kBackground;  // solid casing: the dashes show over cells, too
      s.grow_px = 2.0f;
      r.draw_segments(BufferId::SelGuides, 0, r.size(BufferId::SelGuides), s);
      s.color = kFlyLine;
      s.grow_px = 0.0f;
      s.dash_px = 6.0f * std::max(1.0f, ui_scale);
      r.draw_segments(BufferId::SelGuides, 0, r.size(BufferId::SelGuides), s);
      s.dash_px = 0.0f;
      s.line_px = 2.0f * std::max(1.0f, ui_scale * 0.75f);
      s.color = kBackground;  // dark casing for contrast over busy areas
      s.grow_px = 2.0f;
      r.draw_segments(BufferId::SelWires, 0, nw, s);
      s.color = kNetHi;
      s.grow_px = 0.0f;
      r.draw_segments(BufferId::SelWires, 0, nw, s);
      s.color = kSelect;
      if (clicked_wire && nw) r.draw_segments(BufferId::SelWires, nw - 1, 1, s);
      // The cuts again, where the highlight went over them.
      if (nw && detail_wanted_ && detail_ && layers.visible(LayerSet::kVias) && r.size(BufferId::Vias) <= 200000) {
        DrawStyle v = st;
        v.visible_mask.reset();
        v.visible_mask.set(LayerSet::kVias);
        v.border_px = std::max(1.0f, ui_scale * 0.75f);
        r.draw_rects(BufferId::Vias, 0, r.size(BufferId::Vias), v);
      }
      s.outline_only = true;
      s.border_px = 2.0f;
      s.grow_px = 2.0f;
      // Many small ones at this size would cover all that is between them.
      s.min_px = r.size(BufferId::SelRects) <= 1000 ? 6.0f : 2.0f;
      if (r.size(BufferId::SelRects) > 1000) s.grow_px = 0.0f;
      r.draw_rects(BufferId::SelRects, 0, r.size(BufferId::SelRects), s);
      s.outline_only = false;
      s.grow_px = 0.5f;
      r.draw_rects(BufferId::SelMarkers, 0, r.size(BufferId::SelMarkers), s);
    }
    // Hover outline / drag ghost.
    {
      std::vector<Instance> ghost;
      auto snap = scene_->snap;
      if (drag_cell_ != kInvalidId) {
        const Cell& c = snap->cell(drag_cell_);
        const Point at = screen_to_world(mouse_x, mouse_y) - drag_offset_;
        ghost.push_back({scene_->fx(at.x), scene_->fy(at.y), scene_->fx(at.x + c.width), scene_->fy(at.y + c.height),
                         style::make(LayerSet::kStdCells)});
      } else if (hover.kind == PickResult::Kind::Cell && !(hover == selection)) {
        const Rect b = snap->cell(hover.id).bbox();
        ghost.push_back({scene_->fx(b.xlo), scene_->fy(b.ylo), scene_->fx(b.xhi), scene_->fy(b.yhi),
                         style::make(LayerSet::kStdCells)});
      }
      if (!ghost.empty()) {
        r.upload(BufferId::Ghost, ghost);
        DrawStyle s = st;
        s.visible_mask.set();
        s.override_color = true;
        s.color = kHover;
        s.outline_only = true;
        s.border_px = 1.5f;
        s.grow_px = 1.0f;
        s.min_px = 4.0f;
        r.draw_rects(BufferId::Ghost, 0, ghost.size(), s);
      }
    }
    fstats.drawn = drawn;
  }
  r.end_frame();
  fstats.cpu_ms = update_ms_ + std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void App::after_frame() {
  const auto now = std::chrono::steady_clock::now();
  fstats.frame_ms = std::chrono::duration<double, std::milli>(now - last_frame_).count();
  last_frame_ = now;
  fstats.gpu_ms = renderer_->gpu_ms();
  if (ttff_ms < 0) ttff_ms = now_ms();
  if (!screenshot_path_.empty()) {
    std::vector<std::uint8_t> px;
    renderer_->read_pixels(view_.fb_w, view_.fb_h, px);
    const bool ok = stbi_write_png(screenshot_path_.c_str(), view_.fb_w, view_.fb_h, 4, px.data(), view_.fb_w * 4) != 0;
    const std::string msg = ok ? "saved " + screenshot_path_ : "could not write " + screenshot_path_;
    say(msg, ok ? 0 : 2);
    if (exit_after_script_) std::printf("%s\n", msg.c_str());
    screenshot_path_.clear();
  }
  if (g_bench_active) {
    if (g_bench.done > 0) {  // the first frame of a run absorbs the switch
      g_bench.cpu.push_back(fstats.cpu_ms);
      g_bench.gpu.push_back(fstats.gpu_ms);
      g_bench.wall.push_back(fstats.frame_ms);
    }
    if (++g_bench.done > g_bench.frames) {
      g_bench.done = g_bench.frames;
      g_bench_done.push_back(std::move(g_bench));
      g_bench = {};
      g_bench_active = false;
    }
  }
  step_script();
  toasts.erase(std::remove_if(toasts.begin(), toasts.end(), [&](const Toast& t) { return t.until < now_ms(); }),
               toasts.end());
}

bool App::animating() const {
  return session.busy() || !worker_->idle() || selecting() || sel_worker_->view_pending() || !finishing_.empty() || script_running() || g_bench_active || !screenshot_path_.empty() ||
         !toasts.empty() || left_down_ || right_down_ || anim_active_ || !hover_done_ || detail_pending_ || session.has_design() != (scene_ != nullptr);
}

// --- Input -----------------------------------------------------------------------

void App::on_mouse_move(double x, double y) {
  if (right_down_ && !right_box_ && std::hypot(x - rdown_x_, y - rdown_y_) > 6) right_box_ = true;
  if (left_down_ && !box_zoom_ && !region_box_ && !select_box_ && drag_cell_ == kInvalidId) {
    if (!panning_ && std::hypot(x - down_x_, y - down_y_) > 4) {
      panning_ = true;
      remember_view();
    }
    if (panning_) pan_px(x - last_x_, y - last_y_);
  }
  last_x_ = x;
  last_y_ = y;
  mouse_x = x;
  mouse_y = y;
  last_move_ms_ = now_ms();
  hover_done_ = false;
  if (!left_down_ && !right_down_) hover = {};
}

void App::on_mouse_button(int button, bool down, double x, double y, int mods) {
  const bool shift = mods & ImGuiMod_Shift, ctrl = (mods & ImGuiMod_Ctrl) || (mods & ImGuiMod_Super);
  const bool alt = mods & ImGuiMod_Alt;
  // Right button: drag a box to zoom into it (KLayout/Virtuoso style).
  if (button == 1) {
    if (down) {
      right_down_ = true;
      right_box_ = false;
      rdown_x_ = x;
      rdown_y_ = y;
    } else if (right_down_) {
      if (right_box_ && std::hypot(x - rdown_x_, y - rdown_y_) > 6) {
        const Point a = screen_to_world(rdown_x_, rdown_y_), b = screen_to_world(x, y);
        go_to(fit_cam({std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)}), true, true);
      }
      right_down_ = right_box_ = false;
    }
    return;
  }
  if (button == 0 && down) {
    left_down_ = true;
    panning_ = false;
    region_box_ = draw_region;
    select_box_ = alt && !region_box_ && scene_;
    box_zoom_ = shift && !region_box_ && !select_box_;
    shift_down_ = shift;
    down_x_ = last_x_ = x;
    down_y_ = last_y_ = y;
    if (region_box_) return;
    // Ctrl/Cmd + drag on the selected cell moves it (when no job runs).
    if (ctrl && selection.kind == PickResult::Kind::Cell && scene_) {
      auto snap = scene_->snap;
      const Cell& c = snap->cell(selection.id);
      const Point w = screen_to_world(x, y);
      if (c.bbox().contains(w)) {
        std::string why;
        if (!session.can_edit()) {
          toast(session.busy() ? "Editing is off while " + session.job_kind() + " runs" : "Nothing to edit", 1);
        } else if (c.fixed) {
          toast("Cell is fixed", 1);
        } else {
          drag_cell_ = selection.id;
          drag_offset_ = w - c.loc;
        }
      }
    }
  } else if (button == 0 && !down && left_down_) {
    left_down_ = false;
    if (region_box_) {
      region_box_ = false;
      if (std::hypot(x - down_x_, y - down_y_) <= 6) return;  // A click: keep waiting for the drag.
      draw_region = false;
      const Point a = screen_to_world(down_x_, down_y_), b = screen_to_world(x, y);
      // Set here, not through run_command(): that would wait for a running job.
      std::string why;
      if (!session.set_region({std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)}, &why)) {
        toast(why, 2);
        return;
      }
      const double s = dbu_per_um();
      say("region set " + region_text(*session.region(), s > 0 ? s : 1.0), 1);
      toast("Region set: place, legalize and global_route work inside it");
      return;
    }
    if (drag_cell_ != kInvalidId) {
      Point at = screen_to_world(x, y) - drag_offset_;
      auto snap = scene_->snap;
      // Snap to the row grid and site step.
      const auto rows = snap->rows();
      if (!rows.empty()) {
        const Row& r0 = rows.front();
        const Dbu rh = std::max<Dbu>(1, snap->row_height());
        at.y = r0.origin.y + (at.y - r0.origin.y + rh / 2) / rh * rh;
        const Dbu step = std::max<Dbu>(1, r0.site_step);
        at.x = r0.origin.x + (at.x - r0.origin.x + step / 2) / step * step;
      }
      std::string why;
      if (!session.move_cell(drag_cell_, at, &why)) toast(why, 2);
      drag_cell_ = kInvalidId;
    } else if (select_box_) {
      if (std::hypot(x - down_x_, y - down_y_) > 6) {
        const Point a = screen_to_world(down_x_, down_y_), b = screen_to_world(x, y);
        box_ticket_ = select_box({std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)}, shift_down_);
      } else {
        click(screen_to_world(x, y), shift_down_);
      }
    } else if (box_zoom_) {
      if (std::hypot(x - down_x_, y - down_y_) > 6) {
        const Point a = screen_to_world(down_x_, down_y_), b = screen_to_world(x, y);
        go_to(fit_cam({std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)}), true, true);
      } else {
        click(screen_to_world(x, y), true);
      }
    } else if (!panning_) {
      click(screen_to_world(x, y));
    }
    panning_ = box_zoom_ = select_box_ = false;
  }
}

void App::on_scroll(double dx, double dy, double x, double y, int mods, bool precise) {
  if (dx == 0 && dy == 0) return;
  const bool ctrl = (mods & ImGuiMod_Ctrl) || (mods & ImGuiMod_Super);
  const bool shift = mods & ImGuiMod_Shift;
  remember_view();
  if (precise && !ctrl) {
    // Trackpad two-finger scroll pans; content follows the fingers.
    // (GLFW scales precise deltas by 0.1, so x10 = points.)
    pan_px(dx * 10.0 * ui_scale, dy * 10.0 * ui_scale);
    return;
  }
  if (shift || (dy == 0 && dx != 0)) {
    // Shift+wheel or a tilt wheel pans sideways, 10% of the window a notch.
    const double h = dx != 0 ? dx : dy;
    pan_px(h * view_.fb_w * 0.1, 0);
    return;
  }
  // Mouse wheel (or Ctrl/Cmd + trackpad scroll) zooms about the cursor.
  zoom_at(x, y, std::pow(1.0015, dy * (precise ? 30.0 : 120.0)));
}

void App::on_pinch(double m, double x, double y) {
  if (m == 0) return;
  remember_view();
  zoom_at(x, y, std::exp(m));
}

void App::delete_selected() {
  const auto set = selected();
  if (!set || (set->nets.empty() && set->cells.empty())) return toast("Nothing to delete: select cells or nets", 1);
  // Later the selection may be another one.
  if (session.busy() || !script_.idle()) return toast("Not while " + (session.busy() ? session.job_kind() : std::string("commands")) + " runs", 1);
  // Of nets the wires; the nets themselves only by command.
  if (!set->nets.empty()) run_command("delete routes selected");
  if (!set->cells.empty()) run_command("delete insts selected");
  toast("Deleting " + selection_counts({set->cells, {}, {}, {}}) + (set->cells.empty() || set->nets.empty() ? "" : " and ") +
        (set->nets.empty() ? "" : std::format("the wires of {} net{}", set->nets.size(), set->nets.size() == 1 ? "" : "s")) + (set->cells.empty() ? "" : ", fixed cells stay") + " (Cmd/Ctrl-Z: undo)");
}

void App::on_key(int key, int mods) {
  const bool ctrl = (mods & ImGuiMod_Ctrl) || (mods & ImGuiMod_Super);
  const bool shift = mods & ImGuiMod_Shift;
  // Keyboard moves ease and stack: holding a key keeps going from the target.
  const auto zoom_step = [&](double f) {
    remember_view();
    const Cam t = cam_target();
    go_to({t.cx, t.cy, clamp_scale(t.scale * f)}, true, false);
  };
  const auto pan_step = [&](double fx, double fy) {
    remember_view();
    const Cam t = cam_target();
    const double k = shift ? 0.5 : 0.15;  // fraction of the window
    go_to({t.cx + fx * k * view_.fb_w / t.scale, t.cy + fy * k * view_.fb_h / t.scale, t.scale}, true, false);
  };
  switch (key) {
    case ImGuiKey_F:
    case ImGuiKey_Home:
      fit_view(true);
      break;
    case ImGuiKey_0:
    case ImGuiKey_Keypad0:
      if (ctrl) fit_view(true);
      break;
    case ImGuiKey_Delete:
      delete_selected();
      break;
    case ImGuiKey_B:
    case ImGuiKey_Backspace:
      if (key == ImGuiKey_Backspace && ctrl) {  // Mac keyboards without a Delete key
        delete_selected();
        break;
      }
      if (back_.empty()) {
        toast("No previous view", 1);
      } else {
        const Cam c = back_.back();
        back_.pop_back();
        go_to(c, true, false);
      }
      break;
    case ImGuiKey_R:
      draw_region = !draw_region && session.has_design();
      if (draw_region) toast("Drag a box to set the region (Esc: never mind)");
      break;
    case ImGuiKey_Escape:
      if (draw_region) {
        draw_region = region_box_ = false;
        break;
      }
      clear_selection();
      break;
    case ImGuiKey_GraveAccent:
      show_console = !show_console;
      break;
    case ImGuiKey_L:
      show_layers = !show_layers;
      break;
    case ImGuiKey_W: {
      bool& on = layers[LayerSet::kWires].visible;
      on = !on;
      view_changed_ = true;
      toast(on ? "Wires shown" : "Wires hidden (W shows them)");
      break;
    }
    case ImGuiKey_I:
      show_inspector = !show_inspector;
      break;
    case ImGuiKey_A:
      show_chat = !show_chat;
      break;
    case ImGuiKey_Z:
      if (ctrl) {
        std::string why;
        if (!session.undo(&why)) toast(why, 1);
      } else {
        zoom_to_selection(true);
      }
      break;
    case ImGuiKey_Equal:
    case ImGuiKey_KeypadAdd:
    case ImGuiKey_PageUp:
      zoom_step(1.5);
      break;
    case ImGuiKey_Minus:
    case ImGuiKey_KeypadSubtract:
    case ImGuiKey_PageDown:
      zoom_step(1.0 / 1.5);
      break;
    case ImGuiKey_LeftArrow:
      pan_step(-1, 0);
      break;
    case ImGuiKey_RightArrow:
      pan_step(1, 0);
      break;
    case ImGuiKey_UpArrow:
      pan_step(0, 1);
      break;
    case ImGuiKey_DownArrow:
      pan_step(0, -1);
      break;
    default:
      break;
  }
}

}  // namespace hermes::gui
