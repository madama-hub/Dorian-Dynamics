#pragma once
#include "display.hpp"
#include "raster.hpp"

namespace viewer::spaceport {
void draw(NSSize,Action,const Atlas* a=nullptr);
Action pick(NSPoint,NSSize,const Atlas* a=nullptr);
three::Lens camera(double width,double height);
void campus(three::Mesh&);
void hangar(three::Mesh&,three::Mesh& lights,bool aircraft);
void field(three::Mesh&);
}
