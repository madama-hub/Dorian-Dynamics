#pragma once

#include "mesh.hpp"
#include "booster.hpp"

namespace viewer::three { struct Transform; }

namespace viewer::world {
using three::Color;
using three::Mesh;
using three::V;

// Material IDs occupy the unused high byte of terrain corner colors on
// Metal. Face colors remain plain 24-bit RGB for the software renderer.
enum class Cover : unsigned {
    ground=0, broadleaf=1, needles=2, shrub=3, stone=4, bark=5
};

// Body-fixed unit axes. At the launch site +Y is east and +Z points north.
// The local frame is right-handed (east, up, south). All distances are metres
// above the same spherical datum, including altitude, ocean and contact height.
struct Location {
    int body=3;
    V up{1,0,0},east{0,1,0},south{0,0,-1};
    double altitude=0;
    bool operator==(const Location&) const = default;
};

double radius(int body);
// Surveyed on the +Y equatorial departure from Sage Flats. This site is
// fixed in world coordinates irrespective of the selected rocket or pilot.
inline constexpr double downrangeMetres=solar::Booster::padRange, apronHeight=337., apronRadius=12.;
V downrangeUp();
double padDistance(V earthRelative);
Color surfaceColor(int body,V unitNormal);
Color mapColor(int body,V unitNormal); // includes the high-altitude cloud tint
double height(int body,V unitNormal);
// The result is valid until the next terrain call on this thread.
const Mesh& terrain(const Location&);
// Return the same surface in a fixed local frame. Apply the returned pose
// when drawing, so a moving camera need not rewrite each vertex.
const Mesh& terrain(const Location&,three::Transform& pose);
const Mesh& campusGround();
} // namespace viewer::world
