#pragma once

#include "display.hpp"

namespace viewer::tracking {
constexpr int stationId=13;
constexpr unsigned stationColor=0xd4afff;
bool focus(Atlas&,Action body);
bool control(Atlas&,Action);
void zoom(Atlas&,double logarithmicChange);
void interrupt(Atlas&);
bool advance(Atlas&,std::chrono::nanoseconds);
Vec3 origin(const Atlas&);
void draw(const Atlas&,const View&,NSSize);
Action pick(const Atlas&,const View&,NSSize,NSPoint);
} // namespace viewer::tracking
