#pragma once

#include "catalogue.hpp"
#include "perihelion/tracer.hpp"

namespace solar {
inline constexpr std::size_t earthIndex=3; // ID 399 in the resolved catalogue
inline constexpr double earthRadius=6378137.; // spherical WGS 84 equatorial radius, m
inline constexpr unsigned flightSubsteps=4;

struct Orbit {
    int altitudeKm=400, inclinationTenths=516;
    double radius() const { return earthRadius+altitudeKm*1000.; }
    bool valid() const;
    perihelion::Tracer insert() const;
    double period() const;
};

struct Flight {
    Orbit orbit;
    std::uint64_t insertion=0; // whole world step
    // Index zero is insertion. Thereafter one checkpoint at every day boundary.
    std::vector<perihelion::Tracer> checkpoints;
    perihelion::Tracer state{};
    bool landed() const { return norm(state.position)<=earthRadius; }
};
} // namespace solar
