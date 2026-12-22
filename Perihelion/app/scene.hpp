#pragma once

#include "ellipse.hpp"

#include <algorithm>
#include <chrono>
#include <vector>

namespace viewer {
using binary_orbit::Elements;
using perihelion::Pair;
using perihelion::Vec3;
using Points = std::array<Vec3, 2>;

// One unit of the playhead is a quarter nanosecond of 1x playback time.
// Each history entry is a complete solver state, at the start of an orbit.
class Playback {
public:
    using Ticks = std::uint64_t;
    static constexpr std::array rates{1, 2, 4, 8, 16, 32, 64, 128, 256, 512};
    static constexpr Ticks orbit = 128'000'000'000; // 32 wall seconds at 1x
    static constexpr Ticks limit = orbit * 100'000; // Bound checkpoint memory and file size.

    explicit Playback(Elements elements = {});
    Elements elements() const { return elements_; }
    int stepsPerOrbit() const { return elements_.stepsPerOrbit(); }
    Ticks stepTicks() const { return orbit/stepsPerOrbit(); }
    void advance(std::chrono::nanoseconds elapsed);
    void singleStep(int direction = 1);
    void seek(double fraction);
    void toggle();
    void playForward();
    void rewind();
    void changeSpeed(int delta) { speed_ = std::clamp(speed_ + delta, 0, int(rates.size())-1); }
    bool paused() const { return paused_; }
    bool reversing() const { return reverse_; }
    double speed() const { return rates[speed_] / 4.0; }
    Ticks current() const { return now_; }
    Ticks latest() const { return latest_; }
    double fraction() const { return latest_ ? double(now_)/latest_ : 0; }
    double displayedStep() const { return double(now_)/stepTicks(); }
    double seconds() const { return displayedStep()*sim_.step_seconds(); }
    const perihelion::Simulation& simulation() const { return sim_; }
    const std::vector<Points>& guide() const { return guide_; }
    Points positions() const;

private:
    friend struct Snapshot;
    Elements elements_;
    perihelion::Simulation sim_;
    std::vector<perihelion::Simulation> history_;
    std::vector<Points> guide_;
    Ticks now_ = 0, latest_ = 0;
    int speed_ = 2;
    bool paused_ = false, reverse_ = false;
    void moveTo(Ticks target);
    void predictOrbit();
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
