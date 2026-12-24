#pragma once
#include "display.hpp"

namespace viewer::missionControl {
void draw(const Atlas&,NSSize,Action hover);
Action pick(const Atlas&,NSPoint,NSSize);
}
