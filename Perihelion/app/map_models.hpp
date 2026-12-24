#pragma once

#include "display.hpp"

namespace viewer::mapModels {
// The same vehicle ids are used for following, label placement and picking.
double span(const Atlas&,int id);
void draw(const Atlas&,const View&,NSSize size);
} // namespace viewer::mapModels
