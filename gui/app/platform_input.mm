// macOS trackpad input for hermes_gui (see platform_input.hpp).
//
// A local NSEvent monitor sees each event before GLFW dispatches it, so the
// "precise" flag is set before GLFW's scroll callback reaches ImGui. The
// monitor only reads events; it never consumes them.

#include "gui/app/platform_input.hpp"

#import <AppKit/AppKit.h>

namespace {
double g_magnify = 0.0;
bool g_precise = false;
id g_monitor = nil;
}  // namespace

namespace hermes::gui {

void platform_input_install() {
  if (g_monitor) return;
  g_monitor = [NSEvent addLocalMonitorForEventsMatchingMask:(NSEventMaskMagnify | NSEventMaskScrollWheel)
                                                    handler:^NSEvent*(NSEvent* e) {
                                                      if (e.type == NSEventTypeMagnify)
                                                        g_magnify += e.magnification;
                                                      else if (e.type == NSEventTypeScrollWheel)
                                                        g_precise = e.hasPreciseScrollingDeltas;
                                                      return e;
                                                    }];
}

double platform_take_magnify() {
  const double m = g_magnify;
  g_magnify = 0.0;
  return m;
}

bool platform_last_scroll_precise() { return g_precise; }

}  // namespace hermes::gui
