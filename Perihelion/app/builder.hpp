#pragma once

#include "display.hpp"

namespace viewer::builder {
void begin(Atlas& a);
void perform(Atlas& a, Action action);
void draw(const Atlas& a, NSSize size, Action hovered);
Action pick(const Atlas& a, NSPoint p, NSSize size);
NSString* description(const Atlas& a);
} // namespace viewer::builder
