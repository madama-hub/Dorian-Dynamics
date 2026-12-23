#pragma once

#include "display.hpp"
#include "raster.hpp"

namespace viewer::landscape {
bool accelerated();
three::Lens hangarCamera(const Atlas&,NSSize);
void draw(const Atlas& a, NSSize size);
void drawExplorer(const Atlas& a, NSSize size, Action hovered);
Action pick(NSPoint point, NSSize size);
} // namespace viewer::landscape
