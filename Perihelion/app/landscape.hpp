#pragma once

#include "display.hpp"
#include "raster.hpp"

namespace viewer::landscape {
bool accelerated();
three::Lens hangarCamera(const Atlas&,NSSize);
void stationPreview(const Atlas&,int socket,NSRect viewport);
void drawStation(three::Raster&,const Atlas&,const three::Transform& hub,int highlighted);
void draw(const Atlas& a, NSSize size);
void drawTerrain(const Atlas&,const View&,NSSize);
void drawExplorer(const Atlas& a, NSSize size, Action hovered);
Action pick(NSPoint point, NSSize size);
} // namespace viewer::landscape
