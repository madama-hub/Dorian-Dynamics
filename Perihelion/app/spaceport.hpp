#pragma once
#include "display.hpp"
#include "raster.hpp"

namespace viewer::spaceport {
void draw(NSSize,Action);
Action pick(NSPoint,NSSize);
three::Lens camera(double width,double height);
void campus(three::Mesh&);
void hangar(three::Mesh&,three::Mesh& lights,bool aircraft);
void field(three::Mesh&);
}
