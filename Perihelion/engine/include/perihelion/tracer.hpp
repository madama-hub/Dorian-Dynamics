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
// Unnormalized second zonal harmonic. Symmetry axis is inertial +Z.
// Zero J2 reduces exactly to the point-mass field.
struct ZonalGravity {
    double radius=0,j2=0;
    Vec3 correction(double mu,Vec3 relativePosition) const;
};
Vec3 relativeGravity(const Bodies& sources, std::size_t primary, Vec3 relativePosition,
                     double secondsFromSample = 0, ZonalGravity figure = {});
Tracer coast(Tracer state, const Bodies& sources, std::size_t primary, double seconds,
             unsigned subdivisions, double surfaceRadius = 0, ZonalGravity figure = {});
} // namespace perihelion
