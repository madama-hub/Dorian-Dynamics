#pragma once

#include "aircraft.hpp"
#include "controls.hpp"
#include "mesh.hpp"

#ifdef __OBJC__
#import <AppKit/AppKit.h>
#endif

namespace viewer {
struct Atlas;
enum class Action;

namespace aviation {
void airplane(three::Mesh&,const solar::Aircraft&,solar::Deflection={},solar::Stress={},bool withGear=true);
void landingGear(three::Mesh&,const solar::PlaneFlight&);
void airfield(three::Mesh&);
void perform(Atlas&,Action);
#ifdef __OBJC__
void draw(const Atlas&,NSSize,Action);
Action pick(const Atlas&,NSPoint,NSSize);
NSString* description(const Atlas&);
#endif
}
} // namespace viewer
