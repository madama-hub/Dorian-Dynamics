#include "solar_snapshot.hpp"

#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace std::chrono;
using solar::Timeline;
using viewer::SolarSnapshot;

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void same(const Timeline& a, const Timeline& b) {
    const auto& x=a.run().state();
    const auto& y=b.run().state();
    require(a.currentTicks()==b.currentTicks() && x.steps()==y.steps() &&
            x.bodies()==y.bodies() && x.acceleration()==y.acceleration(),"Replay mismatch");
}

constexpr auto elapsed=46s+654321987ns;
constexpr auto reverseTime=11s+234567890ns;
constexpr auto file="solar-replay.perihelion";

void record() {
    SolarSnapshot session;
    session.inner=false;
    session.lunar=true;
    session.selected=9;
    session.camera.azimuth=.48;
    session.camera.elevation=.44;
    session.camera.roll=-.11;
    session.camera.distance=1.84e9;
    session.camera.offset={1500.,-23.,4200.};
    auto& t=session.time;
    t.advance(elapsed);
    t.rewind();
    t.advance(reverseTime);
    t.changeSpeed(-1);
    require(t.currentTicks()%Timeline::ticksPerStep!=0 && t.reversing(),"Fractional rewind fixture");
    auto data=session.encode();
    std::ofstream out(file,std::ios::binary);
    out.write(data.data(),data.size());
    out.close();
    require(bool(out),"Failed to write fixture");
    std::cout << data.size() << " bytes, current step " << t.run().state().steps()
              << ", latest step " << t.latestTicks()/Timeline::ticksPerStep << '\n';
}

void reopen() {
    std::ifstream stream(file,std::ios::binary);
    const std::string bytes{std::istreambuf_iterator<char>(stream),{}};
    auto loaded=SolarSnapshot::decode(bytes);
    auto& t=loaded.time;
    require(t.paused() && !t.reversing() && t.rate()==4 && loaded.encode()==bytes,
            "Clock or camera did not round-trip");
    Timeline direct;
    direct.advance(elapsed-reverseTime);
    same(t,direct);
    t.rewind();
    t.advance(30s);
    Timeline earlier;
    earlier.advance(elapsed-reverseTime-15s);
    same(t,earlier);
    t.seek(0);
    require(t.atStart() && t.run().state().bodies()==solar::initialState(),"Lost the epoch");
    t.seek(1);
    direct.advance(reverseTime);
    same(t,direct);
    t.toggle();
    t.advance(1111ms);
    direct.changeSpeed(-1);
    direct.advance(1111ms);
    same(t,direct);
    require(t.latestTicks()==t.currentTicks(),"Failed to extend reopened history");
    std::cout << "Exact ticks, bodies and acceleration cache through step "
              << t.run().state().steps() << '\n';
}

void rejects(std::string bytes, bool refresh=false) {
    if (refresh) {
        const auto n=viewer::snapshotChecksum(std::string_view(bytes).substr(0,bytes.size()-8));
        for (int i=0;i<8;++i) bytes[bytes.size()-8+i]=char(n>>(8*i));
    }
    try { (void)SolarSnapshot::decode(bytes); }
    catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Accepted damaged solar snapshot");
}

void boundaries() {
    SolarSnapshot s;
    auto initial=s.encode();
    require(SolarSnapshot::decode(initial).time.atStart(),"Zero length history");
    s.time.advance(125ms);
    auto data=s.encode();
    auto day=SolarSnapshot::decode(data);
    day.time.singleStep(-1);
    day.time.singleStep(1);
    same(day.time,s.time);
    rejects("");
    rejects(data.substr(0,data.size()/2));
    rejects(data+"x");
    auto changed=data;
    changed[changed.size()-10]^=1;
    rejects(changed);
    for (auto index:{SolarSnapshot::header.size(), SolarSnapshot::header.size()+32,
                     data.size()-8-3*480, data.size()-8-2*480}) {
        auto wrong=data;
        wrong[index]^=1; // epoch, first ID, saved state or day zero
        rejects(wrong,true);
    }
    rejects(data.substr(0,data.size()-1),true);
    s.inner=false;
    s.selected=8;
    s.relativeToSun=s.details=true;
    s.guides=false;
    auto outer=SolarSnapshot::decode(s.encode());
    require(!outer.inner && !outer.lunar && outer.relativeToSun && outer.selected==8 &&
            outer.details && !outer.guides,"Outer view");
    s.selected=9;
    rejects(s.encode());
    s.selected=0;
    s.camera.distance=0;
    rejects(s.encode());
    std::cout << "Epoch, day boundary, outer camera and corrupt-file checks passed\n";
}

void longRun() {
    SolarSnapshot s;
    s.time.changeSpeed(20);
    s.time.advance(200s);
    const auto data=s.encode();
    const auto start=steady_clock::now();
    auto loaded=SolarSnapshot::decode(data);
    const auto durationMs=duration_cast<milliseconds>(steady_clock::now()-start).count();
    require(loaded.time.finished(),"End guard");
    loaded.time.rewind();
    loaded.time.advance(71s);
    loaded.time.seek(1);
    same(loaded.time,s.time);
    std::cout << data.size() << " bytes for 73050 days, decoded in " << durationMs
              << " ms, rewind and replay matched\n";
}
} // namespace

int main(int argc, char** argv) {
    const std::string_view mode=argc==2 ? argv[1] : "";
    if (mode=="record") record();
    else if (mode=="reopen") reopen();
    else if (mode=="limit") longRun();
    else boundaries();
}
