#pragma once

#include "display.hpp"

namespace viewer::missionView {
void practiceRecovery(Atlas&);
void advance(Atlas& a, std::chrono::nanoseconds elapsed);
void integrate(Atlas& a, std::chrono::nanoseconds elapsed);
void draw(const Atlas& a, NSSize size, Action hovered);
void perform(Atlas& a, Action action);
Action pick(const Atlas& a, NSPoint point, NSSize size);
NSString* description(const Atlas& a);
} // namespace viewer::missionView
