// Platform input that GLFW does not report: trackpad pinch (magnify) and
// whether a scroll came from a trackpad (precise deltas) or a mouse wheel.
// Implemented for macOS in platform_input.mm; elsewhere these are no-ops,
// so every scroll counts as a mouse wheel and there is no pinch.
#pragma once

namespace hermes::gui {

#ifdef __APPLE__
/// Installs an AppKit local event monitor (main thread, once).
void platform_input_install();
/// Pinch magnification since the last call (0 = none; +0.1 = 10% bigger).
double platform_take_magnify();
/// True when the latest scroll event had precise (trackpad) deltas.
bool platform_last_scroll_precise();
#else
inline void platform_input_install() {}
inline double platform_take_magnify() { return 0.0; }
inline bool platform_last_scroll_precise() { return false; }
#endif

}  // namespace hermes::gui
