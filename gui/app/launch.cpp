// The GUI window: GLFW + OpenGL 3.3 + Dear ImGui around App (app.hpp).
//
// The window opens before anything is loaded; loading, scene building and
// engines run in the background, so the UI stays responsive.

#include "gui/app/launch.hpp"

#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <vector>

#include <unistd.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include "gui/app/app.hpp"
#include "gui/app/platform_input.hpp"
#include "gui/scene/line_reader.hpp"
#include "hermes/track/run_tracker.hpp"
#include "imgui.h"
#include "imgui_internal.h"  // HoveredWindow, FocusWindow, InputTextState
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#include "font_mono.inc"
#include "font_ui.inc"

namespace hermes::gui {

namespace {

App* g_app = nullptr;

std::string quote(const std::string& s) { return "\"" + s + "\""; }

bool popup_open() {
  return ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel);
}

/// The keyboard goes to what the mouse is over, without a click: the canvas,
/// or the panel (arrows and Page keys there; the console and the chat put the
/// cursor in their input line). A text field keeps the keyboard
///  - while it holds text, until Enter, Esc or a click elsewhere;
///  - when it was opened by a key: only a move onto the canvas from a panel
///    takes the keys away, not a mouse that rests or jitters on the canvas.
void follow_mouse(App& app, bool moved) {
  ImGuiContext& g = *ImGui::GetCurrentContext();
  static ImGuiWindow* over = nullptr;  // The window under the mouse, null = canvas.
  if (g.FrameCount - app.text_focus_frame <= 3) {
    glfwPostEmptyEvent();  // Draw the frames the field needs to get the cursor now.
    return;
  }
  if (popup_open() || !ImGui::IsMousePosValid() || ImGui::IsAnyMouseDown()) return;
  ImGuiWindow* const now = g.HoveredWindow;
  const auto root = [](ImGuiWindow* w) { return w ? w->RootWindow : nullptr; };
  const bool entered = root(now) != root(over);
  const bool typing = g.ActiveId != 0 && g.InputTextState.ID == g.ActiveId;
  const bool unfinished = typing && g.InputTextState.TextLen > 0;
  const bool other = now != over;
  over = now;

  if (!now) {
    if (entered && moved && unfinished) app.canvas_waits = true;
    if (typing ? entered && moved && !unfinished : g.ActiveId == 0) {
      app.canvas_waits = false;
      if (g.NavWindow) ImGui::SetWindowFocus(nullptr);
    }
    return;
  }
  app.canvas_waits = false;
  if (!moved || !other || unfinished || (typing && !entered) || (g.ActiveId != 0 && !typing)) return;
  const std::string_view name = root(now)->Name;
  if (name == "##top" || name == "##status") {
    ImGui::SetWindowFocus(nullptr);  // Nothing to do with keys there: they stay with the canvas.
  } else {
    ImGui::FocusWindow(now);
    if (entered) (name == "##console" ? app.focus_console : app.focus_chat) = name == "##console" || name == "##chat";
  }
}

void handle_input(App& app, float sc) {
  ImGuiIO& io = ImGui::GetIO();
  app.mouse_over_ui = io.WantCaptureMouse;
  const double mx = io.MousePos.x * sc, my = io.MousePos.y * sc;
  static double px = -1, py = -1;
  const bool moved = ImGui::IsMousePosValid() && (mx != px || my != py);
  if (moved) {
    app.on_mouse_move(mx, my);
    px = mx;
    py = my;
  }
  follow_mouse(app, moved);
  const int mods = io.KeyMods;
  // Pinch is read every frame so a gesture over a panel does not pile up.
  const double pinch = platform_take_magnify();
  if (!io.WantCaptureMouse) {
    if (ImGui::IsMouseClicked(0)) app.on_mouse_button(0, true, mx, my, mods);
    if (ImGui::IsMouseClicked(1)) app.on_mouse_button(1, true, mx, my, mods);
    if (ImGui::IsMouseDoubleClicked(0) && !io.KeyShift && !io.KeyAlt) app.zoom_to_selection(true);
    if (io.MouseWheel != 0 || io.MouseWheelH != 0)
      app.on_scroll(io.MouseWheelH, io.MouseWheel, mx, my, mods, platform_last_scroll_precise());
    if (pinch != 0) app.on_pinch(pinch, mx, my);
    // Middle-button drag pans (right-button drag is the zoom box).
    if (ImGui::IsMouseClicked(2)) app.remember_view();
    if (ImGui::IsMouseDragging(2, 0.0f)) {
      const ImVec2 d = io.MouseDelta;
      app.pan_px(d.x * sc, d.y * sc);
    }
  }
  if (ImGui::IsMouseReleased(0)) app.on_mouse_button(0, false, mx, my, mods);
  if (ImGui::IsMouseReleased(1)) app.on_mouse_button(1, false, mx, my, mods);
  // The console key and Esc work wherever the focus is, except while another
  // text field or a popup has the keyboard. Esc closes the console first; the
  // next one clears the selection.
  static bool popup_before = false;  // ImGui has already closed a popup on Esc by now.
  const bool popup = popup_open();
  const bool elsewhere = popup || popup_before || (io.WantTextInput && !app.console_typing);
  popup_before = popup;
  bool esc = ImGui::IsKeyPressed(ImGuiKey_Escape, false);
  if (!elsewhere) {
    const bool tilde = app.console_typing && io.KeyShift;  // "open ~/designs"
    const bool toggle = ImGui::IsKeyPressed(ImGuiKey_GraveAccent, false) && !tilde;
    if (app.show_console && (esc || toggle)) {
      app.show_console = false;
      ImGui::SetWindowFocus(nullptr);  // Give the keys back to the canvas.
      esc = false;
    } else if (toggle) {
      app.on_key(ImGuiKey_GraveAccent, mods);
    }
  }
  const auto press = [&](std::initializer_list<ImGuiKey> keys) {
    for (ImGuiKey k : keys)
      if (ImGui::IsKeyPressed(k)) app.on_key(k, mods);
  };
  // Panels have no use for these: they work wherever the mouse is, unless a
  // text field has the keyboard or is about to get it.
  if (!io.WantTextInput && !popup && !ImGui::IsAnyItemActive() &&
      ImGui::GetFrameCount() - app.text_focus_frame > 3) {
    if (esc) app.on_key(ImGuiKey_Escape, mods);
    press({ImGuiKey_F, ImGuiKey_W, ImGuiKey_L, ImGuiKey_I, ImGuiKey_A, ImGuiKey_Z, ImGuiKey_Equal, ImGuiKey_KeypadAdd, ImGuiKey_Minus,
           ImGuiKey_KeypadSubtract, ImGuiKey_B, ImGuiKey_Backspace, ImGuiKey_Delete, ImGuiKey_0, ImGuiKey_Keypad0});
  }
  // These scroll or step through a panel that has the keyboard.
  if (!ImGui::GetCurrentContext()->NavWindow && !io.WantTextInput && !popup)
    press({ImGuiKey_LeftArrow, ImGuiKey_RightArrow, ImGuiKey_UpArrow, ImGuiKey_DownArrow, ImGuiKey_Home, ImGuiKey_PageUp,
           ImGuiKey_PageDown});
}

/// Commands typed in the terminal hermes was started from. A thread waits for
/// the input; the UI thread only picks up finished lines, once per frame.
class Terminal {
 public:
  explicit Terminal(App& app) : app_(app), in_(STDIN_FILENO, [] { glfwPostEmptyEvent(); }) {
    app_.set_terminal(true);
    std::puts("Commands work here and in the window's console (`). 'help' lists them, 'quit' closes hermes.");
  }
  ~Terminal() { app_.set_terminal(false); }

  void frame() {
    if (closed_) return;
    const bool ended = in_.ended();  // Before take(): no line is lost.
    for (const std::string& line : in_.take()) {
      app_.terminal_prompt = false;
      app_.run_terminal_command(line);
    }
    if (ended) {
      closed_ = true;
      std::puts("\nend of terminal input; the window stays open (use its console)");
      app_.set_terminal(false);
      return;
    }
    // Prompt when a command would start right away. Typing while a job runs
    // works too (steps are queued).
    if (app_.session.busy() || app_.script_running()) {
      app_.terminal_prompt = false;
    } else if (!app_.terminal_prompt && !app_.wants_quit() && in_.foreground()) {
      std::printf("hermes> ");
      app_.terminal_prompt = true;
    }
    std::fflush(stdout);
  }

 private:
  App& app_;
  LineReader in_;
  bool closed_ = false;
};

void load_fonts(App& app, float scale) {
  ImGuiIO& io = ImGui::GetIO();
  ImFontConfig cfg;
  cfg.FontDataOwnedByAtlas = false;
  cfg.OversampleH = 2;
  cfg.PixelSnapH = false;
  app.font_ui = io.Fonts->AddFontFromMemoryTTF(const_cast<unsigned char*>(kFontUi), static_cast<int>(kFontUi_size),
                                               15.0f * scale, &cfg);
  app.font_big = io.Fonts->AddFontFromMemoryTTF(const_cast<unsigned char*>(kFontUi), static_cast<int>(kFontUi_size),
                                                19.0f * scale, &cfg);
  app.font_mono = io.Fonts->AddFontFromMemoryTTF(const_cast<unsigned char*>(kFontMono),
                                                 static_cast<int>(kFontMono_size), 14.0f * scale, &cfg);
  io.FontGlobalScale = 1.0f / scale;
  io.FontDefault = app.font_ui;
}

}  // namespace

bool display_available() {
#if defined(__APPLE__) || defined(_WIN32)
  return true;
#else
  const char* x = std::getenv("DISPLAY");
  const char* w = std::getenv("WAYLAND_DISPLAY");
  return (x && *x) || (w && *w);
#endif
}

int run_gui(const GuiLaunch& L) {
  const std::string& input = L.input;
  const std::string& screenshot = L.screenshot;
  const std::vector<std::string>& commands = L.commands;
  bool exit_after = L.exit_after;
  const GuiOptions& o = L.config.of<GuiOptions>();
  const bool hidden = o.hidden, vsync = o.vsync, bench = L.bench;
  const int bench_cells = L.bench_cells, win_w = o.width, win_h = o.height;
  glfwSetErrorCallback([](int code, const char* msg) { std::fprintf(stderr, "glfw error %d: %s\n", code, msg); });
  if (!glfwInit()) {
    std::fprintf(stderr, "hermes: cannot initialize GLFW (no display?)\n");
    return kGuiUnavailable;
  }
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
  glfwWindowHint(GLFW_COCOA_RETINA_FRAMEBUFFER, GLFW_TRUE);
#endif
  if (hidden) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  GLFWwindow* win = glfwCreateWindow(win_w, win_h, "hermes", nullptr, nullptr);
  if (!win) {
    std::fprintf(stderr, "hermes: cannot create an OpenGL 3.3 window\n");
    glfwTerminate();
    return kGuiUnavailable;
  }
  platform_set_app_icon();
  glfwMakeContextCurrent(win);
  glfwSwapInterval(vsync && !bench ? 1 : 0);

  int ret = 0;
  {
    App app;
    g_app = &app;
    app.set_wakeup([] { glfwPostEmptyEvent(); });
    app.session.set_config(L.config);
    app.show_layers = o.show_layers;
    app.show_inspector = o.show_inspector;
    app.show_console = o.show_console;
    app.show_chat = o.show_assistant;
    app.show_stats = o.show_stats;
    app.heat_alpha = static_cast<float>(o.heatmap_opacity);
    if (const auto& db = L.config.of<track::TrackOptions>().db; !db.empty()) app.ai.config().runs_db = db;
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    int fbw, fbh, ww, wh;
    glfwGetFramebufferSize(win, &fbw, &fbh);
    glfwGetWindowSize(win, &ww, &wh);
    const float fb_scale = ww > 0 ? static_cast<float>(fbw) / ww : 1.0f;
    load_fonts(app, fb_scale);
    apply_theme(fb_scale);
    ImGui_ImplGlfw_InitForOpenGL(win, true);
    platform_input_install();
    ImGui_ImplOpenGL3_Init("#version 330 core");
    std::string why;
    if (!app.init_renderer(&why)) {
      std::fprintf(stderr, "hermes: %s\n", why.c_str());
      return 1;
    }
    glfwSetDropCallback(win, [](GLFWwindow*, int n, const char** paths) {
      if (g_app && n > 0) g_app->run_command(std::string("open \"") + paths[0] + "\"");
    });

    // Startup commands: open the input, then -c / --script, then shortcuts.
    // The script runner waits for each job (the load too) before the next step.
    std::vector<std::string> script;
    if (!input.empty()) script.push_back("open " + quote(input));
    if (bench) {
      if (input.empty()) script.push_back("synth " + std::to_string(bench_cells));
      script.insert(script.end(), {"wait", "settle", "bench_frames open_fit 120", "bench_frames fit_pan 120 pan",
                                   "bench_frames fit_zoom 120 zoom", "zoomfrac 0.1", "settle",
                                   "bench_frames detail_1pct 120", "bench_frames detail_1pct_pan 120 pan",
                                   "zoomfrac 0.01", "settle", "bench_frames closeup 120", "zoom fit", "settle",
                                   "global_place iters=60", "sleep 1500", "bench_frames during_placement_fit 120",
                                   "bench_frames during_placement_pan 120 pan", "cancel", "wait", "settle",
                                   "bench_report hermes_gui_bench.json", "info"});
      exit_after = true;
    }
    // Commands given on the command line start once the design is shown.
    if (!input.empty() && !commands.empty()) script.push_back("settle");
    script.insert(script.end(), commands.begin(), commands.end());
    if (!screenshot.empty()) {
      script.insert(script.end(), {"wait", "settle", "frames 3", "screenshot " + quote(screenshot)});
      exit_after = true;
    }
    app.add_script(script);
    app.set_exit_after_script(exit_after);

    // Not with --exit (scripts, benchmarks): stdin may belong to the caller.
    std::optional<Terminal> terminal;
    if (!exit_after && isatty(STDIN_FILENO)) terminal.emplace(app);

    bool first = true;
    while (!glfwWindowShouldClose(win) && !app.wants_quit()) {
      if (first || !vsync || bench || app.animating())
        glfwPollEvents();
      else
        glfwWaitEventsTimeout(0.25);
      ImGui_ImplOpenGL3_NewFrame();
      ImGui_ImplGlfw_NewFrame();
      ImGui::NewFrame();
      glfwGetFramebufferSize(win, &fbw, &fbh);
      glfwGetWindowSize(win, &ww, &wh);
      const float sc = ww > 0 ? static_cast<float>(fbw) / ww : 1.0f;
      handle_input(app, sc);
      app.update(fbw, fbh, sc);
      draw_ui(app);
      ImGui::Render();
      app.render();
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      app.after_frame();
      if (terminal) terminal->frame();
      glfwSwapBuffers(win);
      if (first) {
        app.ttff_ms = app.now_ms();
        if (exit_after) std::printf("time to first frame: %.0f ms\n", app.ttff_ms);
        first = false;
      }
      const std::string title = app.session.snapshot() ? "hermes - " + app.session.snapshot()->name() : "hermes";
      static std::string last_title;
      if (title != last_title) {
        glfwSetWindowTitle(win, title.c_str());
        last_title = title;
      }
    }
    terminal.reset();
    app.session.cancel();
    app.session.wait();
    ret = app.exit_code();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    g_app = nullptr;
  }
  glfwDestroyWindow(win);
  glfwTerminate();
  return ret;
}

}  // namespace hermes::gui
