#pragma once

#import <AppKit/AppKit.h>
#include <chrono>

namespace viewer {
struct Atlas;
enum class Action;

namespace groundView {
void drawPad(double x, double y, double rocketHeight, double seconds);
void drawRocket(double x, double y, double height, double tiltDegrees, double power, double seconds);
void begin(Atlas& a);
void perform(Atlas& a, Action action);
void draw(const Atlas& a, NSSize size, Action hovered);
Action pick(const Atlas& a, NSPoint point, NSSize size);
NSString* description(const Atlas& a);
void advance(Atlas& a, std::chrono::nanoseconds elapsed);
} // namespace groundView
} // namespace viewer
