#pragma once

#include "display.hpp"

namespace viewer::landscape {
bool accelerated();
void draw(const Atlas& a, NSSize size);
void drawExplorer(const Atlas& a, NSSize size, Action hovered);
Action pick(NSPoint point, NSSize size);
} // namespace viewer::landscape
