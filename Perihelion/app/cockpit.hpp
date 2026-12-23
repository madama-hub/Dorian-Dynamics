#pragma once
#include "display.hpp"
namespace viewer::cockpit {
void draw(const Atlas&, NSSize, Action);
Action pick(const Atlas&, NSPoint, NSSize);
}
