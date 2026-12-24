#pragma once
#include "display.hpp"
#include "raster.hpp"

namespace viewer::spaceport {
void draw(NSSize,Action,const Atlas* a=nullptr);
Action pick(NSPoint,NSSize,const Atlas* a=nullptr);
three::Lens camera(double width,double height,const Atlas::CampusCamera& view={});
void drag(Atlas::CampusCamera&,NSSize,double dx,double dy,bool pan);
void zoom(Atlas::CampusCamera&,NSSize,NSPoint,double change);
void drawFacilities(NSSize,const three::Lens&,Action hover=Action::none,bool map=false);
Action pickFacility(NSPoint,NSSize,const three::Lens&,bool labels);
const three::Mesh& campus();
const three::Mesh& sculpture();
three::Transform exhibit(double seconds);
const three::Mesh& shuttle();
three::Transform route(double seconds);
void hangar(three::Mesh&,three::Mesh& lights,bool aircraft);
void field(three::Mesh&);
}
