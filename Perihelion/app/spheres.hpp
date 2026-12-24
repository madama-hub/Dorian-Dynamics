#pragma once

#include "scene.hpp"
#include <cstdint>

namespace viewer {
inline constexpr std::array<unsigned,maxBodies> tint{
    0xffb875,0x79dffb,0xbe9bff,0x67e3ba,0xff8087,0xf5df79,0x87a5ff,0xf89dca,0xa5df73
};

enum class Surface { sandbox, earth, moon };
struct Globe {
    Pixel center;
    double radius; // visual radius, meters
    double size;   // projected radius, screen points
    int index;
    Surface surface = Surface::sandbox;
    Vec3 sunlight{};
};

Globe globe(const View& view, Vec3 point, int index, double height);
// Axis-aligned crop of a perspective map. Pixel data is tightly packed,
// premultiplied RGBA. Callers clear it before drawing.
struct MapTile {
    double left,top,width,height;
    std::uint8_t* pixels;
    int w,h;
};
void shadeMap(const View&,int id,Vec3 center,Vec3 sun,double radius,const MapTile&);

// Render RGBA, bottom row last. Alpha is premultiplied for Core Graphics.
void shade(const View& view, const Globe& body, Vec3 point, double halfWidth,
           std::uint8_t* pixels, int side);
} // namespace viewer
