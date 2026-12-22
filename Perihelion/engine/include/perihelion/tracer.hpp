#pragma once

#include "perihelion/binary.hpp"

namespace perihelion {
// A one-way test particle in nonrotating axes translating with the primary.
// Position and velocity are relative to that primary, in m and m/s.
struct Tracer {
    Vec3 position, velocity;
    bool operator==(const Tracer&) const = default;
};

Tracer circularOrbit(double mu, double radius, double inclinationRadians);
Vec3 relativeGravity(const Bodies& sources, std::size_t primary, Vec3 relativePosition,
                     double secondsFromSample = 0);
Tracer coast(Tracer state, const Bodies& sources, std::size_t primary, double seconds,
             unsigned subdivisions, double surfaceRadius = 0);
} // namespace perihelion
