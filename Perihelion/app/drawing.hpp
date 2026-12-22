#pragma once

#import <AppKit/AppKit.h>
#include "spheres.hpp"

namespace viewer::drawing {
using Color = unsigned;
constexpr Color sky = 0x05080e, white = 0xf1f6fc, dim = 0x96a7bf, cyan = 0x79dffb;
NSColor* ink(Color c, double a = 1);
CGContextRef context();
void line(double x, double y, double u, double v, Color c, double a, double width = 1);
void box(NSRect r, double radius, Color c, double opacity, double border = 0);
void dotAt(double x, double y, double r, Color c, double alpha);
void text(NSString* s, double x, double y, double size, Color color,
          double align = 0, bool mono = false, double spacing = 0, bool bold = false);
void symbol(NSString* name, double x, double y, double size, Color c);
void glow(double x, double y, double radius, Color c, double alpha);
void drawBody(const View& view, const Globe& b, Vec3 point, NSSize size);
void skyDome(const View& view, NSSize size);
} // namespace viewer::drawing
