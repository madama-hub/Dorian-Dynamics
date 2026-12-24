#pragma once

#include "display.hpp"

namespace viewer::flightMap {
const solar::Timeline& clock(const Atlas&);
double earthTime(const Atlas&);
const Bodies& bodies(const Atlas&);
perihelion::Tracer vehicle(const Atlas&);
perihelion::Tracer booster(const Atlas&);
void paths(const Atlas&,const View&,NSSize,std::vector<NSRect> occupied);
void draw(const Atlas&,NSSize,Action hovered);
Action pick(const Atlas&,NSPoint,NSSize);
} // namespace viewer::flightMap
