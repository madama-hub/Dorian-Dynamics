#pragma once

#include "display.hpp"

namespace viewer::spacecraft {
void fit(Atlas& a);
void slide(Atlas& a, Action field, double x);
void begin(Atlas& a);
void drawEarth(const Atlas& a, const View& view, NSSize size);
void focus(Atlas& a);
void edit(Atlas& a, Action action);
void draw(const Atlas& a, const View& view, NSSize size, Action hovered);
Action pick(const Atlas& a, NSPoint p, NSSize size);
NSString* description(const Atlas& a);
} // namespace viewer::spacecraft
