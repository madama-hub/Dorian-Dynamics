#pragma once
#include "display.hpp"

namespace viewer::orbitalFlight {
bool insert(Atlas&);
void resume(Atlas&);
void beginEntry(Atlas&);
void perform(Atlas&,Action);
void advance(Atlas&,std::chrono::nanoseconds);
void draw(const Atlas&,NSSize,Action);
Action pick(const Atlas&,NSPoint,NSSize);
NSString* description(const Atlas&);
} // namespace viewer::orbitalFlight
