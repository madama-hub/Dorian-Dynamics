#pragma once
#include "display.hpp"

namespace viewer::lab {
bool perform(Atlas&,Action);
void draw(const Atlas&,NSSize,Action hovered);
Action pick(const Atlas&,NSPoint,NSSize);
inline bool isSlider(Action action) { return action>=Action::testSpeed && action<=Action::testGraph; }
void slide(Atlas&,Action,double x,NSSize);
NSString* member(const solar::Stress&);
void stressGauge(const solar::Stress&,double x,double y,double width);
} // namespace viewer::lab
