#pragma once

#include "display.hpp"

namespace viewer::maneuver {
void begin(Atlas& a);
void fit(Atlas& a);
void edit(Atlas& a, Action action);
void slide(Atlas& a, Action field, double x);
void draw(const Atlas& a, const View& view, NSSize size, Action hovered);
Action pick(const Atlas& a, NSPoint p, NSSize size);
NSString* description(const Atlas& a);
} // namespace viewer::maneuver
