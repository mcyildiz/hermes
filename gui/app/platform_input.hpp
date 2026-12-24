// Platform input that GLFW does not report: trackpad pinch (magnify) and
// whether a scroll came from a trackpad (precise deltas) or a mouse wheel.
// Implemented for macOS in platform_input.mm; elsewhere these are no-ops,
// so every scroll counts as a mouse wheel and there is no pinch.
// Also the icon macOS shows in the Dock and the app switcher.
#pragma once

namespace hermes::gui {

#ifdef __APPLE__
/// Installs an AppKit local event monitor (main thread, once).
void platform_input_install();
/// Pinch magnification since the last call (0 = none; +0.1 = 10% bigger).
double platform_take_magnify();
/// True when the latest scroll event had precise (trackpad) deltas.
bool platform_last_scroll_precise();
/// Gives the running app the hermes icon (main thread, after glfwInit).
/// hermes is a plain executable, not an app bundle, so without this macOS
/// shows its generic icon with the word "exec".
void platform_set_app_icon();
#else
inline void platform_input_install() {}
inline double platform_take_magnify() { return 0.0; }
inline bool platform_last_scroll_precise() { return false; }
inline void platform_set_app_icon() {}
#endif

}  // namespace hermes::gui
