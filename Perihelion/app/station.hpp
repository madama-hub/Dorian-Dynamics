#pragma once
#include "display.hpp"

namespace viewer::stationOps {
bool handle(Atlas&,Action);
void arrive(Atlas&,bool replaying);
void release(Atlas::OrbitalView&);
void practice(Atlas&,bool close);
void practiceAssembly(Atlas&);
} // namespace viewer::stationOps
