#pragma once

#include "perihelion/binary.hpp"
#include <array>
#include <span>

namespace solar {
// One immutable epoch. Keep the requested mass ID distinct from the number on
// the Horizons response. The SSB is the origin and is never a massive object.
struct Entry {
    int id, horizonsId;
    const char* name;
    perihelion::Body state; // SI, relative to 0, geometric ICRF
};

inline constexpr double jdTDB = 2451545.0;
inline constexpr double auMeters = 149597870700.;
enum class Model { resolved, baseline };
extern const std::array<Entry,10> initial;
std::span<const Entry> catalogue(Model model);
perihelion::Bodies initialState(Model model = Model::resolved);
} // namespace solar
