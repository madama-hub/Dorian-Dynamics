#pragma once
#include "display.hpp"
namespace viewer::placement {
void draw(const Atlas&,NSSize,Action);
Action pick(const Atlas&,NSPoint,NSSize);
bool perform(Atlas&,Action);
bool down(Atlas&,Action,NSPoint,NSSize);
bool hover(Atlas&,NSPoint,NSSize);
void drag(Atlas&,NSPoint,NSSize);
void up(Atlas&,NSPoint,NSSize);
Vec3 balance(const Atlas&);
}
