#include "scene.hpp"
#include "circle.hpp"

#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace viewer;
using namespace std::chrono_literals;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void clocks() {
    perihelion::Simulation reference(circle::initial_state(), circle::period/4000);
    for (int k = 0; k < 4000; ++k) reference.step();
    for (int hz : {24, 60, 120}) {
        Playback player;
        Camera camera;
        std::chrono::nanoseconds last{};
        for (int frame = 1; frame <= hz*32; ++frame) {
            const auto time = 1'000'000'000ns * frame/hz;
            player.advance(time - last);
            last = time;
            camera.orbit(2, 0.02);
            camera.zoom(frame % 2 ? .01 : -.01);
            const auto current = player.positions();
            const auto pixel = camera.view(1200, 800, current).project(current[1]);
            check(pixel.depth > 0 && std::isfinite(pixel.x), "Bad projection during playback");
            check(player.simulation().steps() == std::uint64_t(time.count()/8'000'000),
                  "Wrong integer step");
        }
        check(player.simulation().bodies() == reference.bodies(), "State depends on display cadence");
        check(player.guide().front() == player.positions(), "Stale forecast");
        std::cout << hz << " Hz schedule: step " << player.simulation().steps()
                  << ", both bodies exactly match the headless orbit\n";
    }
    Playback p;
    p.advance(4ms);
    const auto middle = p.positions();
    const auto start = p.simulation().bodies();
    p.toggle();
    p.advance(5s);
    check(p.positions() == middle && p.simulation().bodies() == start, "Pause changed state");
    perihelion::Simulation half(start, circle::period/8000);
    half.step();
    const auto miss = norm(middle[1]-half.bodies()[1].position);
    std::cout << "First display midpoint vs half-step integration: " << miss << " m\n";
    check(miss < 25, "Excessive display interpolation error");
    p.singleStep();
    check(p.paused() && p.displayedStep() == 1, "Single step lost synchronization");
    p.changeSpeed(1);
    p.toggle();
    p.advance(100ms);
    check(p.simulation().steps() == 26 && p.simulation().step_seconds() == circle::period/4000,
          "Speed changed physics step");
}

void projection() {
    Playback p;
    const auto bodies = p.positions();
    Camera c;
    auto v = c.view(1200,800,bodies);
    auto near = v.project(v.eye + 1e8*v.forward + 1e7*v.right);
    auto far = v.project(v.eye + 2e8*v.forward + 1e7*v.right);
    std::cout << "Offset at 100,000 / 200,000 km: " << near.x-v.cx << " / " << far.x-v.cx << " pt\n";
    check(std::abs(near.x-v.cx - 2*(far.x-v.cx)) < 1e-10,"Perspective ratio");
    check(v.project(v.eye - v.forward).depth < 0, "Point behind camera");
    for (int i : {1, 2}) {
        c.focus(i);
        c.orbit(320, i == 1 ? 2000 : -2000);
        v = c.view(1200,800,bodies);
        auto pixel = v.project(bodies[i-1]);
        check(std::hypot(pixel.x-600,pixel.y-400) < 1e-8, "Lost focus at pole");
        check(norm(v.ray(pixel.x,pixel.y)-v.forward) < 1e-12, "Inverse projection");
        c.pan(120,-70,v);
        auto moved = c.view(1200,800,bodies).project(bodies[i-1]);
        check(std::hypot(moved.x-720,moved.y-330) < 1e-8, "Pan scale");
    }
    c = Camera{};
    v = c.view(1200,800,bodies);
    const Vec3 translation{1.5e11,-2e11,4e12};
    auto shifted = c.view(1200,800,{bodies[0]+translation,bodies[1]+translation});
    auto a = v.project(bodies[1]), b = shifted.project(bodies[1]+translation);
    check(std::hypot(a.x-b.x,a.y-b.y) < 1e-6, "Lost precision after large translation");
    c.zoom(-2);
    check(c.distance < 2.55e8, "Zoom direction");
    check(p.positions() == bodies && p.simulation().steps() == 0, "Camera altered physics");
}

int main(int argc, char** argv) try {
    if (argc != 2) return 2;
    if (std::string_view(argv[1]) == "camera") projection();
    else clocks();
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
