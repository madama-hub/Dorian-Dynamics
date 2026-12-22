#include "../circle.hpp"
#include <iostream>
#include <iomanip>

int main() {
    using namespace perihelion;
    const auto state = circle::initial_state();
    const auto b1 = state[0], b2 = state[1];
    const auto a = gravity(state);
    const auto a1 = a[0], a2 = a[1];
    const double m1 = b1.mu / circle::G, m2 = b2.mu / circle::G;
    const Vec3 momentum = m1*b1.velocity + m2*b2.velocity;
    const Vec3 center = (1/(m1+m2)) * (m1*b1.position + m2*b2.position);
    std::cout << "a_x = " << a1.x << ", " << a2.x << " m/s^2, |P| = "
              << norm(momentum) << " kg m/s, |COM| = " << norm(center) << " m\n";
    const bool ok = b1.position == Vec3{-2e7,0,0} && b2.position == Vec3{8e7,0,0} &&
        b1.velocity == Vec3{0,-200,0} && b2.velocity == Vec3{0,800,0} &&
        norm(a1 - Vec3{0.002,0,0}) < 1e-14 && norm(a2 - Vec3{-0.008,0,0}) < 1e-14 &&
        norm(center) < 1e-6 && norm(momentum) / ((m1+m2)*1000) < 1e-15 &&
        std::abs(circle::period - 628318.5307179586) < 1e-8;
    Simulation sim(state, circle::period/1000);
    sim.step();
    for (std::size_t i = 0; i < 2; ++i) {
        const auto& [mu,r,v] = sim.bodies()[i];
        const auto a = sim.acceleration()[i];
        std::cout << std::setprecision(13) << "Body " << i+1 << " (x,y) r = "
                  << r.x << ", " << r.y << " m; v = " << v.x << ", " << v.y
                  << " m/s; a = " << a.x << ", " << a.y << " m/s^2\n";
    }
    const Vec3 q = sim.bodies()[1].position - sim.bodies()[0].position;
    const double pi = std::numbers::pi;
    const Vec3 expected{1e8 - 200*pi*pi, 200000*pi, 0};
    return ok && norm(q - expected) < 1e-5 ? 0 : 1;
}
