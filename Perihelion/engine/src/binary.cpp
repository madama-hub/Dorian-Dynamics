#include "perihelion/binary.hpp"

#include <stdexcept>

namespace perihelion {
namespace {
bool finite(Vec3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
} // namespace

Accelerations gravity(const Pair& bodies) {
    for (const auto& b : bodies) {
        if (!std::isfinite(b.mu) || b.mu <= 0 ||
            !finite(b.position) || !finite(b.velocity)) {
            throw std::invalid_argument("Each body needs finite state and positive finite GM");
        }
    }
    const auto& [one, two] = bodies;
    const Vec3 q = two.position - one.position;
    const double r = norm(q);
    if (r == 0) throw std::domain_error("Coincident point masses have singular gravity");
    if (!std::isfinite(r)) throw std::overflow_error("Separation out of range");

    // Divide in stages to avoid overflowing r^3 for distant bodies.
    const Vec3 direction = (1.0 / r) * q;
    const Accelerations a{(two.mu / r / r) * direction, (-one.mu / r / r) * direction};
    for (Vec3 value : a) {
        if (!finite(value) || value == Vec3{}) {
            throw std::range_error("Gravitational acceleration out of range");
        }
    }
    return a;
}

Simulation::Simulation(Pair initial, double step_seconds, std::uint64_t completed_steps)
    : bodies_(initial), acceleration_(gravity(initial)), h_(step_seconds), steps_(completed_steps) {
    if (!std::isfinite(h_) || h_ <= 0) {
        throw std::invalid_argument("Step length must be finite and positive");
    }
    if (!std::isfinite(time_seconds())) throw std::overflow_error("Invalid initial clock");
}

void Simulation::step() {
    if (steps_ == std::numeric_limits<std::uint64_t>::max() ||
        !std::isfinite(static_cast<double>(steps_ + 1) * h_)) {
        throw std::overflow_error("Simulation clock exhausted");
    }
    // Kick and drift both bodies before evaluating any new acceleration.
    Pair next = bodies_;
    for (std::size_t i = 0; i < next.size(); ++i) {
        auto& b = next[i];
        b.velocity = b.velocity + (0.5*h_) * acceleration_[i];
        b.position = b.position + h_ * b.velocity;
    }
    const Accelerations updated = gravity(next);
    for (std::size_t i = 0; i < next.size(); ++i) {
        auto& b = next[i];
        b.velocity = b.velocity + (0.5*h_) * updated[i];
        if (!finite(b.velocity)) throw std::overflow_error("Velocity out of range");
    }
    // A failed step leaves the last complete state and its clock intact.
    bodies_ = next;
    acceleration_ = updated;
    ++steps_;
}
} // namespace perihelion
