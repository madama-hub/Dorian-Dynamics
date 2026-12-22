#pragma once

#include "perihelion/binary.hpp"

#include <algorithm>
#include <chrono>
#include <vector>

namespace viewer {
using perihelion::Pair;
using perihelion::Vec3;
using Points = std::array<Vec3, 2>;

// Elapsed wall time is accounted for in integer quarter-nanoseconds. A
// fractional step is for rendering only. Neither screen nor camera lives here.
class Playback {
public:
    static constexpr int stepsPerOrbit = 4000;
    static constexpr int guideStride = 5;
    static constexpr std::array rates{1, 2, 4, 8, 16, 32}; // quarter-speeds

    Playback();
    void advance(std::chrono::nanoseconds elapsed);
    void singleStep();
    void toggle() { paused_ = !paused_; }
    void changeSpeed(int delta) { speed_ = std::clamp(speed_ + delta, 0, int(rates.size())-1); }
    bool paused() const { return paused_; }
    double speed() const { return rates[speed_] / 4.0; }
    double displayedStep() const { return double(sim_.steps()) + double(remainder_)/tick; }
    double seconds() const { return displayedStep()*sim_.step_seconds(); }
    const perihelion::Simulation& simulation() const { return sim_; }
    const std::vector<Points>& guide() const { return guide_; }
    Points positions() const;

private:
    static constexpr std::int64_t tick = 32'000'000; // 8 ms at 1x
    perihelion::Simulation sim_;
    std::vector<Points> guide_;
    std::int64_t remainder_ = 0;
    bool paused_ = false;
    int speed_ = 2;
    void predictOrbit();
    void integrate();
};

inline double dot(Vec3 u, Vec3 v) { return u.x*v.x + u.y*v.y + u.z*v.z; }
struct Pixel {
    double x, y, depth;
};

// +y on screen points up, as in an unflipped NSView. World units are meters.
struct View {
    Vec3 eye, right, up, forward;
    double cx, cy, focal;
    Pixel project(Vec3 point) const;
    Vec3 ray(double x, double y) const;
};

struct Camera {
    double azimuth = -0.46, elevation = 0.57, roll = 0.17; // radians
    double distance = 2.55e8;
    Vec3 offset{};
    int target = 0; // 0 center of mass, 1 primary, 2 secondary
    void orbit(double dx, double dy);
    void pan(double dx, double dy, const View& view);
    void zoom(double logarithmicChange);
    void focus(int body);
    View view(double width, double height, const Points& bodies) const;
};
} // namespace viewer
