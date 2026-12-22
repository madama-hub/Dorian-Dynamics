#include "scene.hpp"
#include "snapshot.hpp"
#include "circle.hpp"

#include <chrono>
#include <iostream>
#include <iomanip>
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
            const auto pixel = camera.view(1200, 800, current, player.center(current)).project(current[1]);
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

void same(const Playback& p, const Playback& other) {
    const auto& a = p.simulation();
    const auto& b = other.simulation();
    check(a.steps()==b.steps() && a.bodies()==b.bodies() && a.acceleration()==b.acceleration()
          && a.step_seconds()==b.step_seconds(), "Different physical states");
    check(p.current()==other.current() && p.positions()==other.positions() &&
          p.guide()==other.guide(), "Different displayed states");
}

void timeline() {
    Playback p, reference;
    p.changeSpeed(100);
    check(p.speed()==128,"Wrong fastest speed");
    p.advance(1s);
    reference.advance(128s);
    same(p,reference);
    p.rewind();
    p.advance(625ms);
    Playback earlier;
    earlier.advance(48s);
    same(p,earlier);
    check(p.reversing() && p.latest()==reference.current(),"Lost future during rewind");
    p.rewind();
    check(p.paused(),"Reverse did not pause");
    p.seek(.25);
    check(p.paused() && !p.reversing() && p.simulation().steps()==4000,"Seek to orbit boundary");
    p.singleStep(-1);
    check(p.simulation().steps()==3999,"Previous step missed orbit boundary");
    p.singleStep();
    check(p.simulation().steps()==4000,"Forward step failed");
    p.seek(2);
    same(p,reference);
    p.rewind();
    p.advance(3s);
    check(p.paused() && p.current()==0 && !p.reversing(),"Rewind past origin");
    p.singleStep(-1);
    check(p.current()==0,"Underflow at origin");
    p.toggle();
    p.advance(1s);
    same(p,reference);
    p.advance(12345ns);
    p.rewind();
    p.advance(12345ns);
    same(p,reference);
    std::cout << "128x, reverse, scrubbing, origin clamp and replay agree at step 16000\n";
}

// Reproducing a trajectory and matching the analytic circle are separate tests.
void longReplay() {
    Playback p;
    p.changeSpeed(7);
    p.advance(25s); // 100 periods at 128x
    const auto data = Snapshot::encode(p,Camera{});
    auto loaded = Snapshot::decode(data);
    auto& q = loaded.playback;
    q.seek(.613);
    q.playForward();
    q.advance(9675ms);
    same(p,q);
    auto start = circle::initial_state();
    const auto exact = start[1].position-start[0].position;
    for (int n : {p.stepsPerOrbit(), 2*p.stepsPerOrbit()}) {
        perihelion::Simulation uninterrupted(start,circle::period/n);
        for (int k=0;k<100*n;k++) uninterrupted.step();
        const auto& b = uninterrupted.bodies();
        if (n==p.stepsPerOrbit())
            check(b==q.simulation().bodies(),"Replay disagreed after 100 orbits");
        const auto error = norm((b[1].position-b[0].position)-exact);
        std::cout << n << " steps/orbit, 100-orbit relative position error "
                  << std::setprecision(11) << error << " m\n";
    }
    std::cout << data.size() << " bytes for 100 orbits, restored and replayed to step "
              << q.simulation().steps() << '\n';
}

void snapshots() {
    Playback p;
    Camera c;
    c.focus(2);
    c.orbit(17,34);
    c.pan(15,-24,c.view(1000,700,p.positions(),{}));
    c.zoom(-.25);
    c.roll = -.321;
    same(p, Snapshot::decode(Snapshot::encode(p,c)).playback);
    p.changeSpeed(3);
    p.advance(15001ms);
    p.rewind();
    p.advance(700500us);
    const auto saved = Snapshot::encode(p,c);
    auto restored = Snapshot::decode(saved);
    auto& q = restored.playback;
    same(p,q);
    check(q.paused() && !q.reversing() && q.speed()==8 && q.latest()==p.current(),
          "Snapshot did not resume paused at the branch");
    check(saved==Snapshot::encode(q,restored.camera),"Snapshot failed round-trip");
    q.seek(0);
    q.toggle();
    q.advance(14300500us);
    same(p,q);
    q.advance(1s);
    Playback independent;
    independent.advance(122404ms);
    same(q,independent);
    auto broken = saved;
    broken[broken.find("state ")+7] = 'x';
    for (const auto& bad : {broken,saved.substr(0,saved.size()-4),saved+"!",std::string("invalid")}) {
        bool rejected = false;
        try { (void)Snapshot::decode(bad); }
        catch (const std::invalid_argument&) { rejected = true; }
        check(rejected,"Bad snapshot accepted");
    }
    std::cout << "Restored " << saved.size() << " bytes at step " << p.displayedStep()
              << ", replay through step " << q.simulation().steps() << " matches uninterrupted run\n";
}

void editedReplay() {
    // A real 0.3 render-test save, recorded before the format upgrade.
    constexpr auto legacy = R"snapshot(Perihelion 1 | circular-4-to-1 | barycentric SI | velocity Verlet
model 80000000000000 20000000000000 157.07963267948963
clock 8140 12000000 4
camera 1 -0.46000000000000002 0.56999999999999995 0.17000000000000001 60000000 0 0 0
state -19518380.23468937 -4362664.8849556195 0 43.626621289388154 -195.18380241823371 0 78073520.938757479 17450659.539822478 0 -174.50648515755262 780.73520967293484 0
orbit 0 -20000000 -0 -0 -0 -200 -0 80000000 0 0 0 800 0
orbit 1 -19999999.999733225 103.35416157485088 0 -0.0010335414518140573 -199.9999999973283 0 79999999.998932898 -413.41664629940351 0 0.0041341658072562293 799.99999998931321 0
orbit 2 -19999999.998932246 206.70832458834775 0 -0.0020670829206700103 -199.99999998931565 0 79999999.995728984 -826.833298353391 0 0.0082683316826800413 799.99999995726262 0
check 9555730405160218035
)snapshot";
    auto old = Snapshot::decode(legacy);
    Playback original;
    original.advance(65123ms);
    same(original,old.playback);
    for (auto settings : {Elements{0,180}, Elements{50,30}, Elements{65,90}, Elements{80,147}}) {
        Playback p(settings);
        p.advance(73211ms);
        auto loaded = Snapshot::decode(Snapshot::encode(p,Camera{}));
        auto& next = loaded.playback;
        check(next.elements()==settings && next.paused(),"Lost elements on load");
        same(p,next);
        next.seek(0);
        next.toggle();
        next.advance(73211ms);
        same(p,next);
        next.rewind();
        next.advance(50s);
        Playback first(settings);
        first.advance(23211ms);
        same(first,next);
        next.singleStep(-1);
        next.singleStep();
        check(next.simulation().steps()==first.simulation().steps()+1,"Wrong step duration");
        next.seek(1);
        same(p,next);
        next.playForward();
        next.advance(31s);
        p.advance(31s);
        same(p,next);
    }
    std::cout << "Legacy 0.3 file, polar, retrograde and eccentric replay passed\n";
}

void insertionAccuracy() {
    // At 11 s on the playback clock the three bodies are still well separated.
    // Continue through the first close pass and compare at the window boundary.
    const auto initial=Insertion(2).initialState(circle::initial_state());
    const double h=circle::period/Playback::multiSteps;
    perihelion::Simulation a(initial,h), b(initial,h/2), c(initial,h/4);
    double coarse=0, fine=0, closest=1e10;
    for (int step=1;step<=Playback::multiSteps;++step) {
        a.step();
        for (int k=0;k<2;++k) b.step();
        for (int k=0;k<4;++k) c.step();
        for (int i=0;i<3;++i) {
            coarse=std::max(coarse,norm(a.bodies()[i].position-b.bodies()[i].position));
            fine=std::max(fine,norm(b.bodies()[i].position-c.bodies()[i].position));
            for (int j=0;j<i;++j)
                closest=std::min(closest,norm(a.bodies()[i].position-a.bodies()[j].position));
        }
        if (step==5500 || step==Playback::multiSteps)
            std::cout << "Default insertion through step " << step << ", closest " << closest/1000
                      << " km, max position differences " << coarse << " and " << fine
                      << " m, order " << std::log2(coarse/fine) << '\n';
    }
    check(coarse/fine>3.4 && coarse/fine<4.6,"Missing second order in default insertion");
}

void multiReplay() {
    insertionAccuracy();
    Playback binary(Elements{50,30});
    binary.advance(7013ms);
    const auto& original=binary.simulation().bodies();
    auto initial=Insertion(2).initialState(original);
    const auto frame=barycenter(initial);
    check(norm(frame.position)<1e-7 && norm(frame.velocity)<1e-11,"Wrong inertial frame");
    check(norm((initial[1].position-initial[0].position)-(original[1].position-original[0].position))<1e-7 &&
          norm((initial[1].velocity-initial[0].velocity)-(original[1].velocity-original[0].velocity))<1e-11,
          "Insertion changed an existing relative state");
    const auto a=gravity(initial);
    for (int i=0; i<2; ++i) {
        const auto q=initial[2].position-initial[i].position;
        const auto contribution=(initial[2].mu/std::pow(norm(q),3))*q;
        check(norm(a[i]-binary.simulation().acceleration()[i]-contribution)<1e-15,
              "Third body did not affect the binary correctly");
    }
    // A wide, light third body leaves room to cross multiple checkpoint windows.
    Insertion outer(2);
    outer.value={5,360,240,530,52};
    initial=outer.initialState(circle::initial_state());
    Playback p(initial);
    p.advance(79331ms);
    check(p.simulation().steps()==39665 && !p.paused(),"Wrong window or solver step");
    Camera c;
    c.focus(3);
    const auto data=Snapshot::encode(p,c);
    auto loaded=Snapshot::decode(data);
    auto& q=loaded.playback;
    same(p,q);
    check(q.paused() && loaded.camera.target==3 &&
          Snapshot::encode(q,loaded.camera)==data,"Third body save");
    q.rewind();
    q.advance(49s);
    q.playForward();
    q.advance(49s);
    same(p,q);
    q.seek(0);
    q.changeSpeed(2);
    q.playForward();
    q.advance(19832750us);
    same(p,q);
    auto uninterrupted=p.simulation();
    for (int i=0;i<15000;++i) uninterrupted.step();
    q.advance(7500ms);
    check(q.simulation().bodies()==uninterrupted.bodies() && q.simulation().steps()==54665,
          "Restored trajectory changed");
    std::cout << "Three bodies saved at 39665.5 steps, bitwise replay to 54665\n";
    auto nine=initial;
    for (int n=3; n<maxBodies; ++n) nine=Insertion(n).initialState(nine);
    Playback system(nine);
    system.advance(333ms);
    c.focus(maxBodies);
    same(system,Snapshot::decode(Snapshot::encode(system,c)).playback);
    check(system.guide().front().size()==maxBodies,"Lost a forecast");

    // Fast parallel approach to the secondary. No artificial bounce or softening.
    Insertion near(2);
    near.value={75,82,0,800,0};
    Playback close(near.initialState(circle::initial_state()));
    close.advance(100s);
    check(close.encounter() && close.paused() && close.current()>0 &&
          close.current()<Playback::orbit && close.guide().size()<801,"Unresolved encounter");
    const auto last=close.current();
    close.singleStep();
    check(close.current()==last,"Skipped through encounter");
    same(close,Snapshot::decode(Snapshot::encode(close,Camera{})).playback);
    close.rewind();
    close.advance(1s);
    check(close.current()<last && !close.encounter(),"Failed to rewind after encounter");
    close.seek(1);
    check(close.current()==last && close.encounter(),"Unexpected encounter replay");
    std::cout << "Nine-body round trip and close-approach stop at step "
              << close.simulation().steps() << " passed\n";
}

void projection() {
    Playback p;
    const auto bodies = p.positions();
    Camera c;
    auto v = c.view(1200,800,bodies,p.center(bodies));
    auto near = v.project(v.eye + 1e8*v.forward + 1e7*v.right);
    auto far = v.project(v.eye + 2e8*v.forward + 1e7*v.right);
    std::cout << "Offset at 100,000 / 200,000 km: " << near.x-v.cx << " / " << far.x-v.cx << " pt\n";
    check(std::abs(near.x-v.cx - 2*(far.x-v.cx)) < 1e-10,"Perspective ratio");
    check(v.project(v.eye - v.forward).depth < 0, "Point behind camera");
    for (int i : {1, 2}) {
        c.focus(i);
        c.orbit(320, i == 1 ? 2000 : -2000);
        v = c.view(1200,800,bodies,p.center(bodies));
        auto pixel = v.project(bodies[i-1]);
        check(std::hypot(pixel.x-600,pixel.y-400) < 1e-8, "Lost focus at pole");
        check(norm(v.ray(pixel.x,pixel.y)-v.forward) < 1e-12, "Inverse projection");
        c.pan(120,-70,v);
        auto moved = c.view(1200,800,bodies,p.center(bodies)).project(bodies[i-1]);
        check(std::hypot(moved.x-720,moved.y-330) < 1e-8, "Pan scale");
    }
    c = Camera{};
    v = c.view(1200,800,bodies,p.center(bodies));
    const Vec3 translation{1.5e11,-2e11,4e12};
    auto shifted = c.view(1200,800,{bodies[0]+translation,bodies[1]+translation},p.center(bodies)+translation);
    auto a = v.project(bodies[1]), b = shifted.project(bodies[1]+translation);
    check(std::hypot(a.x-b.x,a.y-b.y) < 1e-6, "Lost precision after large translation");
    c.zoom(-2);
    check(c.distance < 2.55e8, "Zoom direction");
    check(p.positions() == bodies && p.simulation().steps() == 0, "Camera altered physics");
}

int main(int argc, char** argv) try {
    if (argc != 2) return 2;
    if (std::string_view(argv[1]) == "camera") projection();
    else if (std::string_view(argv[1]) == "many") multiReplay();
    else if (std::string_view(argv[1]) == "elements") editedReplay();
    else if (std::string_view(argv[1]) == "long") longReplay();
    else if (std::string_view(argv[1]) == "timeline") timeline();
    else if (std::string_view(argv[1]) == "snapshot") snapshots();
    else clocks();
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
