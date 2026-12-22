#include "solar.hpp"

#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace std::chrono;
using solar::Timeline;

static void check(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}

static void requireSame(const Timeline& a, const perihelion::Simulation& b) {
    const auto& s=a.run().state();
    check(s.steps()==b.steps() && s.bodies()==b.bodies() && s.acceleration()==b.acceleration(),
          "state, force cache or time differs");
}

static void runToLimit() {
    Timeline t;
    t.changeSpeed(20);
    const auto start=steady_clock::now();
    t.advance(seconds(200));
    check(t.finished() && t.paused() && t.days()==73050, "end guard");
    const auto final=t.run().state();
    t.rewind();
    t.advance(seconds(16));
    t.seek(1);
    requireSame(t,final);
    t.rewind();
    t.advance(seconds(200));
    check(t.atStart() && t.paused(), "start guard");
    std::cout << "Limit, rewind and replay passed after " << final.steps() << " steps in "
              << duration<double>(steady_clock::now()-start).count() << " s\n";
}

int main(int argc, char** argv) {
    if (argc==2 && std::string_view(argv[1])=="limit") {
        runToLimit();
        return 0;
    }
    const auto initial=solar::initialState();
    Timeline t;
    check(t.run().state().bodies()==initial && t.run().julianDate()==solar::jdTDB &&
          t.run().state().step_seconds()==28.125 && t.rate()==8, "epoch or grid");
    t.rewind();
    check(t.atStart() && t.paused(), "rewind past epoch");
    t.toggle();
    t.advance(seconds(2));
    const auto day16=t.run().state();
    check(day16.steps()==16*Timeline::perDay && t.run().julianDate()==solar::jdTDB+16,
          "elapsed date");
    for (std::size_t i=0; i<initial.size(); ++i)
        check(day16.bodies()[i].position!=initial[i].position, "stationary source");
    perihelion::Simulation direct(initial,28.125);
    while (direct.steps()<day16.steps()) direct.step();
    requireSame(t,direct);

    for (int hz : {24,60,120}) {
        Timeline split;
        for (int frame=0; frame<2*hz; ++frame)
            split.advance(nanoseconds(1'000'000'000LL*(frame+1)/hz - 1'000'000'000LL*frame/hz));
        requireSame(split,direct);
    }
    t.rewind();
    t.advance(milliseconds(375));
    check(t.reversing() && t.days()==13, "rewind");
    t.rewind();
    t.advance(seconds(3));
    check(t.paused() && t.days()==13, "pause");
    t.seek(.25);
    check(t.paused() && t.days()==4 && t.fraction()==.25, "history rail");
    t.singleStep(-1);
    check(t.run().state().steps()==4*Timeline::perDay-1, "boundary step back");
    t.singleStep(1);
    check(t.days()==4, "boundary step forward");
    t.changeSpeed(1);
    t.toggle();
    t.advance(milliseconds(750));
    requireSame(t,direct);
    t.seek(-1);
    check(t.atStart() && t.run().state().bodies()==initial, "start");
    t.seek(2);
    requireSame(t,direct);
    t.restart();
    t.changeSpeed(50);
    check(t.rate()==512 && t.fraction()==0, "upper rate or restart");
    t.advance(microseconds(31250));
    requireSame(t,direct);
    t.changeSpeed(-50);
    check(t.rate()==.125, "lower rate");
    t.seek(0);
    t.toggle();
    t.advance(seconds(128));
    requireSame(t,direct);

    // Non-integral frame and checkpoint, then replay beyond the previous end.
    t.advance(milliseconds(735));
    auto partial=t.run().state();
    t.seek(.57);
    t.seek(1);
    requireSame(t,partial);
    t.toggle();
    t.advance(milliseconds(265));
    while (direct.steps() < day16.steps()+Timeline::perDay/8) direct.step();
    requireSame(t,direct);
    check(solar::initialState()==initial, "mutated starting catalogue");
    std::cout << "Calendar, all nine sources, 24/60/120 Hz, 0.125 to 512 d/s, "
                 "checkpoint replay and step boundaries passed\n";
}
