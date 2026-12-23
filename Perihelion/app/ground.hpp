#pragma once

#import <AppKit/AppKit.h>
#include <chrono>

namespace viewer {
struct Atlas;
enum class Action;

namespace groundView {
void begin(Atlas& a);
void perform(Atlas& a, Action action);
void draw(const Atlas& a, NSSize size, Action hovered);
Action pick(const Atlas& a, NSPoint point, NSSize size);
NSString* description(const Atlas& a);
void advance(Atlas& a, std::chrono::nanoseconds elapsed);
} // namespace groundView
} // namespace viewer
