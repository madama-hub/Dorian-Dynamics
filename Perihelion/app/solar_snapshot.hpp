#pragma once

#include "snapshot.hpp"
#include "solar.hpp"

namespace viewer {
// The portable part of the solar map. No native window, image or timer state.
struct SolarSnapshot {
    Camera camera;
    solar::Timeline time;
    int selected = 3;
    bool craftView = false;
    bool lunar = false, relativeToEarth = false, sunFacing = false;
    bool inner = true, relativeToSun = false, details = false, guides = true;

    static constexpr std::string_view header =
        "Perihelion 4 | solar | SSB ICRF SI | JD TDB | velocity Verlet | LE64\n";
    static constexpr std::string_view flightHeader =
        "Perihelion 5 | solar + Earth tracer | SSB ICRF SI | JD TDB | velocity Verlet + RK4 | LE64\n";
    static constexpr std::string_view maneuverHeader =
        "Perihelion 6 | solar + Earth tracer + impulses | SSB ICRF SI | JD TDB | velocity Verlet + RK4 | LE64\n";
    static constexpr std::string_view launchHeader =
        "Perihelion 7 | solar + ascent state + impulses | SSB ICRF SI | JD TDB | velocity Verlet + RK4 | LE64\n";
    static constexpr std::string_view pulseHeader =
        "Perihelion 8 | solar + timed impulses | SSB ICRF SI | JD TDB | velocity Verlet + RK4 | LE64\n";
    std::string encode() const;
    std::string encodeTimeline(const solar::Timeline& clock) const;
    static SolarSnapshot decode(std::string_view data);
};
} // namespace viewer
