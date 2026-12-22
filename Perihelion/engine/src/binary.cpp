#include "perihelion/binary.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace perihelion {
namespace {
bool finite(Vec3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void accumulateGravity(const Bodies& bodies, Accelerations& a) {
    if (bodies.empty()) throw std::invalid_argument("A simulation needs at least one body");
    // IEEE round-to-nearest preserves either sign of a first zero contribution
    // when adding to -0. This keeps the original binary CSVs byte-for-byte stable.
    std::fill(a.begin(), a.end(), Vec3{-0.,-0.,-0.});
    for (const auto& b : bodies) {
        if (!std::isfinite(b.mu) || b.mu <= 0 ||
            !finite(b.position) || !finite(b.velocity)) {
            throw std::invalid_argument("Each body needs finite state and positive finite GM");
        }
    }
    // Each unordered pair has one displacement and two different accelerations.
    // Equal and opposite *forces* mean mu_i a_ij + mu_j a_ji = 0.
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        for (std::size_t j = i+1; j < bodies.size(); ++j) {
            const Vec3 q = bodies[j].position - bodies[i].position;
            const double r = norm(q);
            if (r == 0) throw std::domain_error("Coincident point masses have singular gravity");
            if (!std::isfinite(r)) throw std::overflow_error("Separation out of range");
            const Vec3 direction = (1.0 / r) * q;
            const Vec3 towardJ = (bodies[j].mu / r / r) * direction;
            const Vec3 towardI = (-bodies[i].mu / r / r) * direction;
            if (towardJ == Vec3{} || towardI == Vec3{})
                throw std::range_error("Pair acceleration underflow");
            a[i] = a[i] + towardJ;
            a[j] = a[j] + towardI;
        }
        // Opposing pulls may legitimately sum to zero.
        if (!finite(a[i])) throw std::range_error("Gravitational acceleration out of range");
    }
}
} // namespace

Accelerations gravity(const Bodies& bodies) {
    Accelerations result(bodies.size());
    accumulateGravity(bodies,result);
    return result;
}

Body barycenter(const Bodies& bodies) {
    Body center{};
    for (const auto& b : bodies) center.mu += b.mu;
    if (!(center.mu > 0) || !std::isfinite(center.mu))
        throw std::invalid_argument("Invalid total GM");
    for (const auto& b : bodies) {
        center.position = center.position + (b.mu/center.mu)*b.position;
        center.velocity = center.velocity + (b.mu/center.mu)*b.velocity;
    }
    return center;
}

Simulation::Simulation(Bodies initial, double step_seconds, std::uint64_t completed_steps)
    : bodies_(std::move(initial)), next_(bodies_.size()), acceleration_(gravity(bodies_)),
      updated_(bodies_.size()), h_(step_seconds), steps_(completed_steps) {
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
    // Kick and drift all bodies before evaluating any new acceleration.
    next_ = bodies_;
    for (std::size_t i = 0; i < next_.size(); ++i) {
        auto& b = next_[i];
        b.velocity = b.velocity + (0.5*h_) * acceleration_[i];
        b.position = b.position + h_ * b.velocity;
    }
    accumulateGravity(next_,updated_);
    for (std::size_t i = 0; i < next_.size(); ++i) {
        auto& b = next_[i];
        b.velocity = b.velocity + (0.5*h_) * updated_[i];
        if (!finite(b.velocity)) throw std::overflow_error("Velocity out of range");
    }
    // A failed step leaves the last complete state and its clock intact.
    bodies_.swap(next_);
    acceleration_.swap(updated_);
    ++steps_;
}
} // namespace perihelion
