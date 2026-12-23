#pragma once

#include "attached.hpp"

namespace viewer::clearance {
// A nonnegative ID indexes design.parts. Equal IDs mean copies from the
// same group. Negative numbers identify fixed fixtures or stock controls.
inline constexpr int wing=-1, jet=-2, gear=-3, tank=-4, tail=-5,
                     noseGear=-6, cockpit=-7, runway=-8;
struct Conflict {
    int first,second;
    three::V point; // metres in the complete vehicle's local frame
    int firstCopy,secondCopy; // zero based, +Z side first for stock parts
};

std::vector<Conflict> check(const solar::Rocket&);
std::vector<Conflict> check(const solar::Aircraft&);

// The model builders export the vertices of each solid, in assembly axes.
// Only individual rigid bodies become convex hulls. Connecting members and
// decorations such as identification stripes intentionally cross the skin.
namespace detail {
struct Solid {
    int id,copy;
    std::vector<three::V> vertices;
};
using Solids=std::vector<Solid>;
inline void capture(Solids& all,int id,int copy,const three::Mesh& mesh,std::size_t first=0) {
    auto& points=all.emplace_back(Solid{id,copy,{}}).vertices;
    points.reserve(3*(mesh.faces.size()-first));
    for (auto k=first;k<mesh.faces.size();++k) {
        const auto& face=mesh.faces[k];
        points.push_back(face.a);
        points.push_back(face.b);
        points.push_back(face.c);
    }
}
void mounted(Solids&,const solar::Rocket&);
void mounted(Solids&,const solar::Aircraft&);
void stock(Solids&,const solar::Aircraft&);
} // namespace detail
} // namespace viewer::clearance
