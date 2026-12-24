#pragma once

#include "display.hpp"

namespace viewer::tracking {
constexpr int vehicleId=11,stationId=13,siteId=14,fleetBase=15;
constexpr unsigned parkedColor=0x8dd3ff;
struct MapButton { Action action; NSRect rect; NSString* title; };
std::array<MapButton,5> tools(NSSize);
NSString* title(const Atlas&,int id);
Camera earthPose(const Atlas&);
Camera solarPose(bool inner);
Camera lunarPose();
// A compact camera handoff, independent of which timeline owns the ship.
struct Bookmark {
    Camera camera;
    int target,shipId;
    bool labels,guides;
    Atlas::CampusCamera ground;
    void restore(Atlas&) const;
};
std::optional<Bookmark> bookmark(const Atlas&);
constexpr unsigned stationColor=0xd4afff;
bool focus(Atlas&,Action body);
bool control(Atlas&,Action);
void zoom(Atlas&,double logarithmicChange);
void zoomAt(Atlas&,NSSize,NSPoint,double change);
bool dragSite(Atlas&,NSSize,double dx,double dy,bool pan);
Vec3 sitePosition(const Atlas&);
double diskRadius(int id,const View&,double depth);
void interrupt(Atlas&);
bool advance(Atlas&,std::chrono::nanoseconds);
Vec3 origin(const Atlas&);
void draw(const Atlas&,const View&,NSSize);
Action pick(const Atlas&,const View&,NSSize,NSPoint);
} // namespace viewer::tracking
