#pragma once

#include "catalogue.hpp"
#include <optional>
#include "perihelion/tracer.hpp"

namespace solar {
inline constexpr std::size_t earthIndex=3; // ID 399 in the resolved catalogue
inline constexpr double earthRadius=6378137.; // spherical WGS 84 equatorial radius, m
inline constexpr unsigned flightSubsteps=4;
inline constexpr std::size_t maxBurns=4096;

// Inclination is a rigid rotation about the launch pad radius (+X).
perihelion::Vec3 launchFrame(perihelion::Vec3 v,double degrees);

struct Orbit {
    int altitudeKm=400, inclinationTenths=516;
    double radius() const { return earthRadius+altitudeKm*1000.; }
    bool valid() const;
    perihelion::Tracer insert() const;
    double period() const;
};

// Components in the moving probe's local frame at the chosen epoch.
// Prograde means transverse (perpendicular to the radius), even on an ellipse.
struct Maneuver {
    int delaySteps=0;
    double prograde=100, radial=0, normal=0; // m/s
};

// Unpowered forward sample. The first point is the displayed state. All
// later points are world-step boundaries so they match future playback.
struct CoastArc {
    std::vector<perihelion::Vec3> path;
    std::optional<perihelion::Vec3> ap,pe;
    bool impact=false;
};
CoastArc coastArc(perihelion::Tracer state,const perihelion::Bodies& bodies);

struct Prediction {
    perihelion::Tracer before{}, after{};
    double perigeeKm{}, apogeeKm{}, periodSeconds{}; // osculating altitudes and period
    bool valid=false, impact=false, escape=false;
    std::vector<perihelion::Vec3> approach, path; // Earth-relative, m
    perihelion::Vec3 deltaV{}; // Earth-relative ICRF axes, m/s
};

// Resolve an immediate impulse at the exact displayed state, including
// a fractional world step. Used at the switch to continuous reentry.
std::optional<perihelion::Tracer> burnNow(perihelion::Tracer before, Maneuver burn);

// Store the resolved impulse so replay doesn't have to reconstruct the frame.
struct Burn {
    std::uint64_t step{};     // absolute whole world step at or before the impulse
    perihelion::Vec3 deltaV{};
    std::uint64_t fraction{}; // elapsed ticks in that step, zero at a boundary
    // Change of tracked reference (bus CM to assembly CM, or back).
    perihelion::Vec3 shift{};
    std::uint64_t ticks() const;
    bool operator==(const Burn&) const = default;
};

struct Flight {
    Orbit orbit;
    std::uint64_t insertion=0; // whole world step
    // Index zero is insertion. Daily checkpoints and insertion are PRE-burn.
    std::vector<perihelion::Tracer> checkpoints;
    perihelion::Tracer state{}; // whole-step sample, including burns at that boundary
    std::vector<Burn> burns{};  // ordered by ticks, then by execution order
    bool launched=false; // checkpoint zero came from a powered ascent
    bool zonal=true; // old saves explicitly retain their point-mass coast
    bool landed() const { return norm(state.position)<=earthRadius; }
    void applyBurns(std::uint64_t step);
    // Sample within one world step. A proposed branch can ignore events
    // after a cutoff while coasting all the way to the next boundary.
    perihelion::Tracer sample(const perihelion::Simulation&,std::uint64_t through,
                              std::uint64_t cutoff) const;
};
} // namespace solar
