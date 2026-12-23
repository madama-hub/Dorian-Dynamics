#pragma once

#include "display.hpp"

namespace viewer::flightMap {
void draw(const Atlas&,NSSize,Action hovered);
Action pick(const Atlas&,NSPoint,NSSize);
} // namespace viewer::flightMap
