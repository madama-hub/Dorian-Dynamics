#pragma once
#include "display.hpp"

namespace viewer::orbitalFlight {
solar::OrbitControl legacyPilot(const solar::Timeline&,const solar::Rocket&,int active);
bool insert(Atlas&);
void practiceDocking(Atlas&);
void resume(Atlas&);
void beginEntry(Atlas&);
void perform(Atlas&,Action);
void advance(Atlas&,std::chrono::nanoseconds,bool replaying=false);
NSString* description(const Atlas&);
} // namespace viewer::orbitalFlight
