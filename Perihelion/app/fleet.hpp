#pragma once
#include "display.hpp"

namespace viewer::fleet {
struct Row {
    int id;
    NSString* name;
    NSString* status;
    double altitude;
    double fuel;
    bool active;
    bool flyable;
    bool station;
    perihelion::Tracer state{};
};
std::vector<Row> roster(const Atlas&);
bool canLeave(const Atlas&);
bool handle(Atlas&,Action);
void prepareLaunch(Atlas&);
void practice(Atlas&);
solar::Timeline::Ticks epoch(const Atlas&);
const Atlas::Ship* docked(const Atlas&);
std::optional<perihelion::Tracer> sample(const Atlas&,const Atlas::Ship&);
void markers(const Atlas&,const View&,NSSize,std::vector<NSRect>& occupied);
NSString* activeName(const Atlas&);
} // namespace viewer::fleet
