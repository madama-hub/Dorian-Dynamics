#pragma once
#include "raster.hpp"
#include "world.hpp"

namespace viewer::three {
Sky atmosphere(const world::Location& location,V sunDirection);
} // namespace viewer::three
