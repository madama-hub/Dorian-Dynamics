#pragma once

#include "perihelion/binary.hpp"
#include <array>

namespace viewer::three {
using V=perihelion::Vec3;
using Color=unsigned;
struct Face { V a,b,c; Color color; };
// Ten bits per component. Zero indicates an intentionally flat face.
inline unsigned packNormal(V n) {
    const double length=norm(n);
    if (length<1e-14) return 0;
    auto encode=[&](double v){return unsigned(512.+v*(511./length));};
    return encode(n.x)|(encode(n.y)<<10)|(encode(n.z)<<20);
}
struct Mesh {
    std::vector<Face> faces;
    // Optional albedo at a,b,c for smooth terrain. Flat materials can share
    // the same batch. The CPU rasterizer always uses the fallback face color.
    std::vector<std::array<Color,3>> colors;
    std::vector<std::array<unsigned,3>> normals;
    // Terrain meshes append trees and stones after the ground. Zero means
    // there is no such range. Only the appended range casts local shadows.
    std::size_t firstFoliage=0;
    void smoothTri(V a,V b,V c,Color color,unsigned na,unsigned nb,unsigned nc) {
        if (normals.size()<faces.size()) normals.resize(faces.size());
        normals.push_back({na,nb,nc});
        tri(a,b,c,color);
    }
    void clear() { faces.clear(); colors.clear(); normals.clear(); firstFoliage=0; }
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
