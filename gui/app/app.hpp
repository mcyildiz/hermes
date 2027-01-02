#pragma once

// hermes_gui application state: camera, layers, selection, heatmaps, the
// scene worker and the session. Platform code (GLFW, ImGui backends) lives
// in main.cpp; panels in ui.cpp. The App implements ViewApi so console
// commands and scripts drive the same code paths as the mouse.

#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "assist/ai_host.hpp"
#include "gui/app/renderer.hpp"
#include "gui/scene/commands.hpp"
#include "gui/scene/layers.hpp"
#include "gui/scene/scene.hpp"
#include "gui/scene/selection.hpp"
#include "gui/scene/session.hpp"
#include "gui/scene/worker.hpp"

struct ImFont;

namespace hermes::gui {

struct HeatmapEntry {
  std::string name;   ///< Shown in the UI ("Cell density (live)", "congestion.M3.util", ...).
  std::string key;    ///< Command name ("density", "pins", "qor:congestion.M3.util").
  std::string unit;
  bool live = false;  ///< Follows the design while engines run.
};

/// Heatmaps that exist without a QoR report: cell density, pin density, overflow.
inline constexpr std::size_t kLiveMaps = 3;

struct FrameStats {
  double cpu_ms = 0;       ///< App update + draw submission (no vsync wait).
  double frame_ms = 0;     ///< Wall time between frames.
  double gpu_ms = -1;
  std::size_t visible_cells = 0;
  std::size_t drawn = 0;
};

class App final : public ViewApi {
 public:
  App();
  ~App() override;

  // Platform hooks.
  void set_wakeup(std::function<void()> fn) {
    wakeup_ = std::move(fn);
    ai.set_on_update(wakeup_);
  }
  bool init_renderer(std::string* why);
  /// Per frame, before ImGui: picks up results, uploads, handles input.
  void update(int fb_w, int fb_h, float fb_scale);
  /// Draws the design (call after update, before ImGui renders).
  void render();
  /// After ImGui rendered: screenshot capture, script step, stats.
  void after_frame();
  bool wants_quit() const { return quit_; }
  /// True while something changes on screen (keep rendering).
  bool animating() const;

  // ViewApi
  void zoom_fit() override;
  void zoom_to(const Rect& world) override;
  void zoom_by(double factor) override;
  bool zoom_back() override;
  bool set_layer(std::string_view name, int visible, int selectable, std::string* why) override;
  std::string layer_list() const override;
  bool select_cell(std::string_view name, bool zoom, std::string* why) override;
  bool select_net(std::string_view name, bool zoom, std::string* why) override;
  void clear_selection() override;
  std::uint64_t change_selection(SelectionRequest r) override;
  std::optional<SelectionReply> selection_reply(std::uint64_t ticket) override;
  std::shared_ptr<const SelectionSet> selected() const override;
  std::optional<std::pair<Id, std::uint32_t>> clicked() const override;
  bool set_heatmap(std::string_view name, std::string* why) override;
  std::string heatmap_list() const override;
  bool screenshot(const std::string& path, std::string* why) override;
  void request_quit() override { quit_ = true; }
  bool view_settled() const override;
  std::string stats() const override;
  std::string selection_text() const override;

  // Commands / scripts.
  /// Console input, buttons, drops: view commands (and cancel) run at once;
  /// a step that needs the design waits behind the running job (queued).
  void run_command(const std::string& line, bool echo = true);
  /// A line typed in the terminal hermes was started from: the same as
  /// console input, with the results also printed there.
  void run_terminal_command(const std::string& line);
  /// Copy commands and their results to stdout (a terminal reads commands).
  void set_terminal(bool on) { terminal_ = on; }
  bool terminal_prompt = false;    ///< A prompt waits on the terminal's current line.
  void add_script(const std::vector<std::string>& lines);
  bool script_running() const { return !script_.idle(); }
  std::size_t queued_commands() const { return script_.pending(); }
  /// With exit: quit once the startup commands are done and no job runs
  /// (on a failed command: exit code 1).
  void set_exit_after_script(bool on) { exit_after_script_ = on; }
  int exit_code() const { return exit_code_; }
  bool screenshot_pending() const override { return !screenshot_path_.empty(); }

  // --- state the UI reads/writes (ui.cpp) --------------------------------
  Session session;
  CommandRegistry commands;
  /// Optional AI assistant (off unless configured; see assist/config.hpp).
  assist::AiHost ai;
  bool show_chat = false;
  std::size_t chat_seen = 0;       ///< Transcript entries mirrored to the console.
  LayerSet layers;
  /// The selected object, if it is one. Several are in `several`, and then
  /// `selection` is empty.
  Selection selection, hover;
  std::shared_ptr<const SelectionSet> several;
  SelectionTotals several_totals;
  /// Of the highlight of `several`: nets over its limits.
  std::size_t nets_without_wires = 0, nets_without_lines = 0;
  bool selecting() const { return sel_worker_->busy(); }
  /// Show only wires of nets with a non-default routing rule, at any zoom.
  bool ndr_only = false;
  void set_ndr_only(bool on);
  /// Wire segment the current net was selected by (style carries layer and
  /// width); empty when it was selected otherwise.
  std::optional<Instance> clicked_wire;
  int clicked_index = -1;  ///< Its place among the wires of the selected net; -1 if not known.
  /// Wires of the selected net per metal layer (net selections only).
  struct LayerWires {
    int layer = 0;              ///< Display layer.
    std::size_t count = 0;
    double length = 0;          ///< DBU
    double width = 0;           ///< DBU
    bool ndr = false;
  };
  std::vector<LayerWires> selected_wires;
  /// Vias of the selected net: type (TechInfo::via_types), how many.
  std::vector<std::pair<std::int32_t, std::size_t>> selected_vias;
  /// Fly lines of the selected net (it is not routed), and those over the limit.
  std::size_t fly_lines = 0, fly_lines_left_out = 0;
  std::vector<HeatmapEntry> heatmaps;
  int heatmap = -1;               ///< Index into heatmaps, -1 = off.
  float heat_alpha = 0.65f;
  float heat_vmin = 0, heat_vmax = 1;
  bool heat_auto_range = true;
  bool show_layers = true, show_inspector = true, show_console = false, show_stats = false;
  std::string console_input;
  bool console_typing = false;    ///< The console's input line has the keyboard.
  // Keyboard focus follows the mouse (follow_mouse() in launch.cpp).
  int text_focus_frame = -100;    ///< Last frame a text field asked for the keyboard (it gets it 1-2 frames later).
  bool canvas_waits = false;      ///< The mouse went to the canvas while a field held unfinished text.
  bool focus_console = false;     ///< The mouse entered the console / the chat: put the cursor in its input line.
  bool focus_chat = false;
  std::vector<std::string> history;
  struct ConsoleLine {
    std::string text;
    int kind = 0;  // 0 output, 1 command, 2 error, 3 log info, 4 log warn, 5 log error
  };
  std::deque<ConsoleLine> console;
  std::uint64_t log_seen = 0;
  struct Toast {
    std::string text;
    int kind = 0;
    double until = 0;
  };
  std::vector<Toast> toasts;
  FrameStats fstats;
  double ttff_ms = -1, t_scene_ms = -1, t_detail_ms = -1;  ///< From process start.
  ImFont* font_ui = nullptr;
  ImFont* font_mono = nullptr;
  ImFont* font_big = nullptr;
  float ui_scale = 1.0f;          ///< Framebuffer pixels per UI point.
  bool mouse_over_ui = false;
  bool draw_region = false;       ///< The next left drag draws the region (R).

  std::shared_ptr<const Scene> scene() const { return scene_; }
  std::shared_ptr<const Detail> detail() const { return detail_; }
  const ViewXform& view() const { return view_; }
  bool density_mode() const { return density_mode_; }
  bool detail_wanted() const { return detail_wanted_; }
  /// The overflow view (it follows the visible routing layers) is on.
  bool overflow_on() const;
  /// Visible routing layers, bit l = stack layer l.
  LayerMask visible_metals() const { return layers.visible_metals(); }
  /// Tracks of a visible layer are too close together to draw at this zoom.
  bool tracks_too_dense() const { return tracks_too_dense_; }
  Point screen_to_world(double sx, double sy) const;  ///< Framebuffer pixels.
  void zoom_at(double sx, double sy, double factor);
  void pan_px(double dx, double dy);
  /// Marks the start of a continuous move for B / Backspace (back).
  void remember_view();
  void select(Selection s, bool zoom = false);
  /// A click at world point p: picks the object there and selects it, or
  /// (add: a Shift-click) adds it to the selection or takes it out.
  void click(Point p, bool add = false);
  /// Adds an object to the selection or takes it out.
  void toggle(const Selection& s);
  /// Selects what is shown and can be picked in a box.
  std::uint64_t select_box(const Rect& r, bool add);
  /// animate: a short ease (mouse/keys); scripts and commands jump.
  void zoom_to_selection(bool animate = false);
  /// Delete key: the selected cells, and the wires of the selected nets.
  void delete_selected();
  void fit_view(bool animate);
  /// Rubber band being dragged: 0 = left (Shift, Option/Alt, or drawing the region), 1 = right, -1 = none.
  int box_button() const;
  std::string describe(const Selection& s) const;
  /// The rectangle of a selected power/ground shape or obstruction.
  std::optional<MetalShape> metal_of(const Selection& s) const;
  /// "power net VDD", "ground net VSS", ... of a selected power/ground shape.
  std::string pg_net_text(const Selection& s) const;
  double now_ms() const;
  void toast(std::string text, int kind = 0);
  double dbu_per_um() const;
  std::string um(Dbu v) const;  ///< "12.345 um" (or DBU without units).
  std::string width_um(double v) const;  ///< The same for a wire width, which need not be whole.
  Renderer* renderer() { return renderer_.get(); }

  // Mouse/keyboard (from main.cpp, in framebuffer pixels).
  void on_mouse_button(int button, bool down, double x, double y, int mods);
  void on_mouse_move(double x, double y);
  /// Wheel/trackpad scroll in ImGui units. precise = trackpad (pans);
  /// otherwise a mouse wheel (zooms at the cursor).
  void on_scroll(double dx, double dy, double x, double y, int mods, bool precise);
  /// Trackpad pinch: magnification (+0.1 = 10% closer) around (x, y).
  void on_pinch(double magnification, double x, double y);
  void on_key(int key, int mods);
  double mouse_x = 0, mouse_y = 0;
  bool dragging_cell() const { return drag_cell_ != kInvalidId; }

 private:
  void sync_design();
  void sync_heatmaps();
  void upload_scene();
  void upload_detail();
  void update_selection_geometry();
  void update_several_geometry();
  /// Changes of the selection that the worker finished.
  void take_selection_replies();
  void set_selection(const SelectionWorker::Set& set);
  /// Drops changes that did not finish: something else was selected.
  void cancel_selection_changes();
  void request_detail_if_needed();
  /// What clicking on a picked object selects. The one place to change when
  /// a click on a wire should select something other than the whole net.
  Selection click_target(const PickResult& r) const;
  void step_script();
  void pull_log();
  void pull_assistant();
  void draw_heatmap_image();

  std::unique_ptr<Renderer> renderer_;
  std::unique_ptr<SceneWorker> worker_;
  std::unique_ptr<SelectionWorker> sel_worker_;
  std::function<void()> wakeup_;
  ViewXform view_;
  /// Camera (center + scale) for view history and eased moves.
  struct Cam {
    double cx = 0, cy = 0, scale = 1;
  };
  Cam cam() const { return {view_.cx, view_.cy, view_.scale}; }
  Cam cam_target() const { return anim_active_ ? anim_to_ : cam(); }
  Cam fit_cam(const Rect& r) const;
  Rect fit_rect() const;
  double clamp_scale(double s) const;
  /// Moves the camera; remember = push the current view on the back stack.
  void go_to(const Cam& c, bool animate, bool remember);
  void finish_anim();
  void step_anim();
  void push_history();
  bool anim_active_ = false;
  Cam anim_from_, anim_to_;
  double anim_t0_ = 0;
  std::vector<Cam> back_;
  double last_burst_ms_ = -1e9;
  bool have_view_ = false;
  bool fit_pending_ = true;
  std::uint64_t generation_ = 0;
  std::shared_ptr<const Scene> scene_;
  std::shared_ptr<const Detail> detail_;
  const void* heat_src_ = nullptr;  // source of the uploaded heatmap image
  int heat_idx_ = -2;
  LayerMask heat_metals_;   // layers in the uploaded overflow image
  std::uint64_t requested_scene_version_ = ~std::uint64_t{0};
  double last_scene_request_ms_ = 0, last_detail_request_ms_ = 0;
  bool density_mode_ = false, detail_wanted_ = false, tracks_too_dense_ = false;
  std::vector<Instance> track_lines_;  ///< Reused every frame.
  Rect detail_window_;
  DetailOptions pending_detail_;
  std::uint64_t pending_detail_version_ = 0;
  bool detail_pending_ = false;
  bool view_changed_ = false;     ///< Camera or filter moved; update() has not seen it yet.
  std::tuple<unsigned, LayerSet::Mask, LayerMask, const ViaTypes*> detail_layers_key_;
  bool pin_density_wanted_ = false;
  // Selection geometry.
  Selection sel_built_;
  std::uint64_t sel_version_ = 0;
  std::shared_ptr<const RouteShapes> sel_routes_;
  // Selection of several objects: what the highlight was asked for, and what
  // is known of the one that is drawn.
  SelectionWorker::Set asked_set_;
  std::uint64_t asked_version_ = 0;
  std::shared_ptr<const RouteShapes> asked_routes_;
  Rect asked_window_;
  bool cells_in_window_ = false, rects_complete_ = true;
  Rect rects_window_;
  std::weak_ptr<const ScalarImage> selected_image_;
  // Tickets of commands: without an answer yet, and answers not fetched yet.
  std::set<std::uint64_t> sel_waiting_;
  std::map<std::uint64_t, SelectionReply> sel_replies_;
  std::uint64_t box_ticket_ = 0;  ///< Of the last box drawn with the mouse.
  struct Finishing {
    std::string line;
    CommandResult result;
  };
  std::deque<Finishing> finishing_;  ///< Commands run at once whose outcome comes later.
  // Interaction.
  bool left_down_ = false, panning_ = false, box_zoom_ = false, region_box_ = false, select_box_ = false;
  bool shift_down_ = false;       ///< Shift was down when the left button went down.
  bool right_down_ = false, right_box_ = false;
  double rdown_x_ = 0, rdown_y_ = 0;
  double down_x_ = 0, down_y_ = 0, last_x_ = 0, last_y_ = 0;
  double last_move_ms_ = 0;
  bool hover_done_ = true;
  Id drag_cell_ = kInvalidId;
  Point drag_offset_;
  // Screenshot / script.
  std::string screenshot_path_;
  void execute(const std::string& line, bool echo);
  void show_result(const std::string& line, const CommandResult& r, bool echo);
  /// A console line that also goes to the terminal, if one reads commands.
  void say(const std::string& text, int kind);
  void print_terminal(const std::string& text);
  bool terminal_ = false;
  bool typed_in_terminal_ = false;  ///< The next command is on the terminal already.
  ScriptRunner script_;
  bool exit_after_script_ = false;
  int exit_code_ = 0;
  bool quit_ = false;
  std::chrono::steady_clock::time_point last_frame_;
  double update_ms_ = 0;
};

/// ImGui panels (ui.cpp).
void draw_ui(App& app);
void apply_theme(float scale);

}  // namespace hermes::gui
