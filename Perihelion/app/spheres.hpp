#pragma once

#include "scene.hpp"
#include <cstdint>

namespace viewer {
struct Globe {
    Pixel center;
    double radius; // visual radius, meters
    double size;   // projected radius, screen points
    int index;
};

Globe globe(const View& view, Vec3 point, int index, double height);
// Render RGBA, bottom row last. Alpha is premultiplied for Core Graphics.
void shade(const View& view, const Globe& body, Vec3 point, double halfWidth,
           std::uint8_t* pixels, int side);
} // namespace viewer
