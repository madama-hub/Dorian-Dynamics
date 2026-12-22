#include "perihelion/binary.hpp"

#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace perihelion;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

template<class Error, class Function>
void rejects(Function f) {
    try { f(); } catch (const Error&) { return; }
    throw std::runtime_error("Expected an exception");
}

void forces() {
    Bodies p{Body{7, {1,2,3}, {}}, Body{11, {1,5,7}, {}}};
    const auto a = gravity(p);
    require(norm(a[0] - Vec3{0,33.0/125,44.0/125}) < 1e-14, "3D direction");
    require(!std::signbit(a[0].x) && std::signbit(a[1].x), "Signed zeros in binary export");
    require(norm(7*a[0] + 11*a[1]) < 1e-14, "Action and reaction");
    std::swap(p[0],p[1]);
    require(gravity(p)[0] == a[1], "Exchange symmetry");
    p[0].position = {1,8,11};
    require(norm(gravity(p)[1] - 0.25*a[0]) < 1e-14, "Inverse square law");

    for (double bad : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
        auto invalid = p;
        invalid[0].mu = bad;
        rejects<std::invalid_argument>([&]{ gravity(invalid); });
        rejects<std::invalid_argument>([&]{ Simulation run(p,bad); });
    }
    p[0].position = p[1].position;
    rejects<std::domain_error>([&]{ gravity(p); });
    p[1].velocity.z = std::numeric_limits<double>::quiet_NaN();
    rejects<std::invalid_argument>([&]{ gravity(p); });
}

void integration() {
    // A collision exactly at the drift endpoint must not partially commit.
    const Bodies p{Body{1, {0,0,0}, {}}, Body{1, {1,0,0}, {}}};
    Simulation collision(p, 1);
    rejects<std::domain_error>([&]{ collision.step(); });
    require(collision.bodies() == p && collision.steps() == 0, "Failed step changed state");

    // 3D pair with a moving origin, asymmetric GM and nonzero z velocity.
    const Bodies moving{Body{2, {1,2,3}, {1,0,1}}, Body{3, {1,2,5}, {0,1,1}}};
    Simulation s(moving, 0.25);
    s.step();
    const auto& one = s.bodies()[0];
    const auto& two = s.bodies()[1];
    require(one.position == Vec3{1.25,2,3.2734375} &&
            two.position == Vec3{1,2.25,5.234375}, "Drift must use half-step velocity");
    const auto a = gravity(s.bodies());
    require(a == s.acceleration(), "Stale cache");
    require(norm(one.velocity - (Vec3{1,0,1.09375} + 0.125*a[0])) < 1e-14 &&
            norm(two.velocity - (Vec3{0,1,0.9375} + 0.125*a[1])) < 1e-14, "Second kick");
}

void independence() {
    const Bodies p{Body{2, {}, {0,-0.5,0}}, Body{1, {2,0,0}, {0,0.5,0}}};
    Bodies q = p;
    q[0].mu = 1.7;
    q[1].velocity.z = 0.3;
    Simulation a(p,0.01), b(q,0.002), solo_a = a, solo_b = b;
    for (int i = 0; i < 500; ++i) solo_a.step();
    for (int i = 0; i < 1000; ++i) solo_b.step();
    for (int i = 0; i < 500; ++i) { b.step(); a.step(); b.step(); }
    require(a.bodies() == solo_a.bodies() && b.bodies() == solo_b.bodies() &&
            a.acceleration() == solo_a.acceleration() && b.acceleration() == solo_b.acceleration(),
            "Interleaving changed results");
    require(a.time_seconds() == 5 && b.time_seconds() == 2, "Clock isolation");

    // Break the exact 4:1 symmetry of the circular benchmark. This pair's
    // center translates, and the two velocities are not scaled copies.
    const auto& one = b.bodies()[0];
    const auto& two = b.bodies()[1];
    const Vec3 p0 = q[0].mu*q[0].velocity + q[1].mu*q[1].velocity;
    const Vec3 p1 = one.mu*one.velocity + two.mu*two.velocity;
    const Vec3 c0 = q[0].mu*q[0].position + q[1].mu*q[1].position;
    const Vec3 c1 = one.mu*one.position + two.mu*two.position;
    const double dp = norm(p1-p0)/(one.mu+two.mu);
    const double dr = norm(c1-(c0 + b.time_seconds()*p0))/(one.mu+two.mu);
    std::cout << "Asymmetric control: COM velocity change " << dp
              << " m/s, COM position residual " << dr << " m\n";
    require(dp < 1e-12 && dr < 1e-12, "Center must move with constant velocity");
}

int main(int argc, char** argv) try {
    const std::string_view test = argc == 2 ? argv[1] : "";
    if (test == "forces") forces();
    else if (test == "integration") integration();
    else if (test == "independence") independence();
    else return 2;
    std::cout << test << " passed\n";
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
