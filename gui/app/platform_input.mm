// macOS trackpad input and app icon for the GUI (see platform_input.hpp).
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

void platform_set_app_icon() {
  // An "H" of two cell columns joined by a wire with vias, on a dark tile.
  // Drawn on demand at whatever size macOS asks for, so there is no file.
  NSImage* icon = [NSImage imageWithSize:NSMakeSize(512, 512)
                                 flipped:NO
                          drawingHandler:^BOOL(NSRect r) {
    const CGFloat u = r.size.width / 512.0;
    const auto box = [&](CGFloat x, CGFloat y, CGFloat w, CGFloat h, CGFloat radius) {
      return [NSBezierPath bezierPathWithRoundedRect:NSMakeRect(r.origin.x + x * u, r.origin.y + y * u, w * u, h * u)
                                             xRadius:radius * u
                                             yRadius:radius * u];
    };
    const auto rgb = [](int v) {
      return [NSColor colorWithSRGBRed:((v >> 16) & 255) / 255.0
                                 green:((v >> 8) & 255) / 255.0
                                  blue:(v & 255) / 255.0
                                 alpha:1.0];
    };
    [rgb(0x18202c) setFill];
    [box(50, 50, 412, 412, 92) fill];
    [rgb(0x5b9cf0) setFill];
    for (int i = 0; i < 3; ++i) {
      [box(138, 132 + 86 * i, 76, 76, 10) fill];
      [box(298, 132 + 86 * i, 76, 76, 10) fill];
    }
    [rgb(0xf5b942) setFill];
    [box(166, 246, 180, 20, 0) fill];
    [box(156, 236, 40, 40, 4) fill];
    [box(316, 236, 40, 40, 4) fill];
    return YES;
  }];
  NSApp.applicationIconImage = icon;
}

}  // namespace hermes::gui
