#pragma once

#include "perihelion/binary.hpp"
#include <array>

namespace viewer::three {
using V=perihelion::Vec3;
using Color=unsigned;
struct Face { V a,b,c; Color color; };
struct Mesh {
    std::vector<Face> faces;
    // Optional albedo at a,b,c for smooth terrain. Flat materials can share
    // the same batch. The CPU rasterizer always uses the fallback face color.
    std::vector<std::array<Color,3>> colors;
    void tri(V a,V b,V c,Color color) {
        faces.push_back({a,b,c,color});
        if (!colors.empty()) colors.push_back({color,color,color});
    }
    void quad(V a,V b,V c,V d,Color color) {
        tri(a,b,c,color);
        tri(a,c,d,color);
    }
    void box(V center,V dimensions,Color color);
    void cylinder(V a,V b,double radiusA,double radiusB,Color color,int sides=12);
    void beam(V a,V b,double radius,Color color,int sides=6) {
        cylinder(a,b,radius,radius,color,sides);
    }
};
} // namespace viewer::three
