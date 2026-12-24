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
  // Rows of placed cells with one routed net stepping up through them. It has
  // no letter, wing or staff: other Hermes and "H" logos use those.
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
    [rgb(0x2b1638) setFill];
    [box(50, 50, 412, 412, 92) fill];
    // Cells, in four rows from the bottom, leaving channels for the wire.
    struct Bar { int row, x, w, color; };
    static constexpr Bar kCells[] = {
        {0, 108, 88, 0xf2e6d8}, {0, 246, 60, 0xe8687a},  {0, 320, 84, 0x8d5a9e},
        {1, 108, 88, 0x8d5a9e}, {1, 246, 98, 0xf2e6d8},  {1, 358, 46, 0xe8687a},
        {2, 108, 88, 0xe8687a},
        {3, 108, 60, 0xf2e6d8}, {3, 182, 120, 0x8d5a9e}, {3, 316, 88, 0xe8687a},
    };
    for (const Bar& c : kCells) {
      [rgb(c.color) setFill];
      [box(c.x, 112 + 76 * c.row, c.w, 60, 8) fill];
    }
    // The net from a pin of the lower left cell to one of the upper right.
    // `g` widens it: first a dark outline, then the wire.
    const auto net = [&](CGFloat g) {
      const auto bar = [&](CGFloat x0, CGFloat y0, CGFloat x1, CGFloat y1, CGFloat h) {
        [box(x0 - h - g, y0 - h - g, x1 - x0 + 2 * (h + g), y1 - y0 + 2 * (h + g), 4) fill];
      };
      bar(152, 142, 221, 142, 11);
      bar(221, 142, 221, 294, 11);
      bar(221, 294, 360, 294, 11);
      bar(360, 294, 360, 370, 11);
      bar(152, 142, 152, 142, 19);
      bar(360, 370, 360, 370, 19);
    };
    [rgb(0x2b1638) setFill];
    net(7);
    [rgb(0x35e0b0) setFill];
    net(0);
    return YES;
  }];
  NSApp.applicationIconImage = icon;
}

}  // namespace hermes::gui
