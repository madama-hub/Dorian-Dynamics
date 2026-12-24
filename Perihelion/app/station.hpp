#pragma once
#include "display.hpp"

namespace viewer::stationOps {
bool handle(Atlas&,Action);
void arrive(Atlas&,bool replaying);
void release(Atlas::OrbitalView&);
void parkVisitor(Atlas&,const Atlas::OrbitalView&);
void resumeVisitor(Atlas&);
void selectFree(Atlas&);
void service(Atlas&,int priority);
void practiceOutpost(Atlas&);
void practice(Atlas&,bool close);
void practiceAssembly(Atlas&);
} // namespace viewer::stationOps
