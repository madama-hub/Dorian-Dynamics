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
void lights(three::Mesh&,const solar::PlaneFlight&);
void practiceLanding(Atlas&);
inline bool canCapture(const solar::PlaneFlight& f) {
    // Limit automatic capture to straight-in finals or a short hop along
    // the pavement. An individual design can still run out of runway.
    if (f.phase!=solar::PlaneFlight::Phase::flying || f.onWheels() || !f.gearDown ||
        f.vx<=0 || std::abs(f.heading)>8 || std::abs(f.bank)>8 || std::abs(f.z)>8) return false;
    if (f.x>=solar::runway::first)
        return f.x<solar::runway::last-715. && f.height()<12;
    const double glide=(solar::runway::aimPoint-f.x)*solar::runway::slope;
    return f.x>=solar::runway::first-3000. && std::abs(f.y-glide)<std::max(8.,.25*glide);
}
void perform(Atlas&,Action);
#ifdef __OBJC__
void draw(const Atlas&,NSSize,Action);
Action pick(const Atlas&,NSPoint,NSSize);
NSString* description(const Atlas&);
#endif
}
} // namespace viewer
