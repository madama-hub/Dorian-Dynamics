#pragma once

#include <array>
#include <vector>
#include <cmath>
#include <cstdint>
#include <limits>

namespace perihelion {

static_assert(std::numeric_limits<double>::is_iec559 &&
              std::numeric_limits<double>::digits == 53 && sizeof(double) == 8);

struct Vec3 {
    double x{}, y{}, z{};
    bool operator==(const Vec3&) const = default;
};

constexpr Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
constexpr Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
constexpr Vec3 operator*(double s, Vec3 a) { return {s*a.x, s*a.y, s*a.z}; }
inline double norm(Vec3 a) { return std::hypot(a.x, a.y, a.z); }

struct Body {
    double mu;       // G times mass, m^3/s^2
    Vec3 position;   // m
    Vec3 velocity;   // m/s
    bool operator==(const Body&) const = default;
};

using Bodies = std::vector<Body>;
using Accelerations = std::vector<Vec3>;

// Index is a body's stable ID within a run. Gravity reads one simultaneous state.
Accelerations gravity(const Bodies& bodies);
Body barycenter(const Bodies& bodies); // total GM, center of mass and its velocity

class Simulation {
public:
    // The state belongs to completed_steps. Gravity reconstructs the Verlet cache.
    Simulation(Bodies initial, double step_seconds, std::uint64_t completed_steps = 0);
    void step();

    const Bodies& bodies() const { return bodies_; }
    const Accelerations& acceleration() const { return acceleration_; }
    std::uint64_t steps() const { return steps_; }
    double step_seconds() const { return h_; }
    double time_seconds() const { return static_cast<double>(steps_) * h_; }

private:
    Bodies bodies_, next_;
    Accelerations acceleration_, updated_;
    double h_;
    std::uint64_t steps_ = 0;
};

} // namespace perihelion
