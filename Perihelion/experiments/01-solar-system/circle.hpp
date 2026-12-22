#pragma once

#include "perihelion/binary.hpp"
#include <numbers>

namespace circle {
inline constexpr double G = 6.67430e-11; // m^3 kg^-1 s^-2, for reporting mass
inline constexpr double mu1 = 8e13, mu2 = 2e13; // m^3/s^2
inline constexpr double separation = 1e8; // m
inline constexpr double mu = mu1 + mu2;
inline const double speed = std::sqrt(mu / separation);
inline const double period = 2 * std::numbers::pi * separation / speed; // s

inline perihelion::Bodies initial_state() {
    const perihelion::Vec3 q{separation, 0, 0}, u{0, speed, 0};
    const double f1 = -mu2 / mu, f2 = mu1 / mu;
    return {perihelion::Body{mu1, f1*q, f1*u}, perihelion::Body{mu2, f2*q, f2*u}};
}
} // namespace circle
