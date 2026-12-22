#pragma once

#include "ellipse.hpp"

#include <algorithm>
#include <chrono>
#include <vector>

namespace viewer {
using binary_orbit::Elements;
using perihelion::Bodies;
using perihelion::Vec3;
using Points = std::vector<Vec3>;
inline constexpr int maxBodies = 9; // Mac editor and numeric camera shortcuts

// Each insertion is relative to the old center of mass, at one full solver step.
struct Insertion {
    enum Field { mass, radius, angle, speed, tilt, count };
    static constexpr std::array minimum{1,20,0,0,0}, maximum{500,400,359,2000,180};
    std::array<int,count> value{75,155,125,810,20}; // % of secondary, 1000 km, deg, m/s, deg
    explicit Insertion(int currentCount);
    Bodies initialState(const Bodies& current) const;
};

// One unit of the playhead is a quarter nanosecond of 1x playback time.
// Each history entry is a complete solver state, at the start of a fixed window.
// One window is one reference binary period even for aperiodic systems.
class Playback {
public:
    using Ticks = std::uint64_t;
    static constexpr std::array rates{1, 2, 4, 8, 16, 32, 64, 128, 256, 512};
    static constexpr Ticks orbit = 128'000'000'000; // 32 wall seconds at 1x
    static constexpr Ticks limit = orbit * 100'000; // Bound checkpoint memory and file size.

    explicit Playback(Elements elements = {});
    explicit Playback(Bodies initial);
    static constexpr int multiSteps = 16000;
    int count() const { return int(sim_.bodies().size()); }
    bool multi() const { return count()>2; }
    Ticks endTime() const { return multi() ? 4000*orbit : limit; }
    bool encounter() const;
    Playback restarted() const;
    Vec3 center(const Points&) const;
    double fitDistance() const;
    Elements elements() const { return elements_; }
    int stepsPerOrbit() const { return multi() ? multiSteps : elements_.stepsPerOrbit(); }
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
    int guideStride() const { return stepsPerOrbit()==4000 ? 5 : multi() ? 20 : stepsPerOrbit()/1024; }

private:
    friend struct Snapshot;
    Elements elements_{};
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
    bool operator==(const View&) const = default;
    Pixel project(Vec3 point) const;
    Vec3 ray(double x, double y) const;
};

struct Camera {
    double azimuth = -0.46, elevation = 0.57, roll = 0.17; // radians
    double distance = 2.55e8;
    Vec3 offset{};
    int target = 0; // 0 center of mass, 1..9 body ID
    void orbit(double dx, double dy);
    void pan(double dx, double dy, const View& view);
    static constexpr double maxDistance = 1e16;
    void zoom(double logarithmicChange);
    void focus(int body);
    View view(double width, double height, const Points& bodies, Vec3 barycenter) const;
};
} // namespace viewer
