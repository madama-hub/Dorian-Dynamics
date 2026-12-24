#include "tracking.hpp"
#include "flight_map.hpp"
#include "orbital_flight.hpp"

#include <iostream>
#include <stdexcept>

namespace {
using namespace viewer;
using namespace std::chrono_literals;
const NSSize size=NSMakeSize(1280,800);

void check(bool value,const char* message) {
    if (!value) throw std::runtime_error(message);
}

void capture(const Display& d,NSString* file,NSSize extent=size) {
    @autoreleasepool {
        auto bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:extent.width
            pixelsHigh:extent.height bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
            colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
        d.draw(extent);
        [NSGraphicsContext restoreGraphicsState];
        auto data=[bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        check([data writeToFile:file atomically:YES],"Tracking PNG export failed");
    }
}

void centered(const Atlas& a,int id) {
    const auto v=a.projection(size);
    const auto p=v.project(a.bodies()[id].position);
    check(p.depth>0 && std::hypot(p.x-v.cx,p.y-v.cy)<.001,"Tracking lost the live body");
}

void doubleClick(Atlas& a,int id) {
    const auto v=a.projection(size);
    const auto p=v.project(a.bodies()[id].position);
    const auto action=a.pick({p.x,p.y},size);
    check(action==(id==9?Action::moon:follow(id+1)),"Tracking marker hit test");
    check(tracking::control(a,action) && a.selected==id,"Single click selection");
    check(norm(v.eye-a.projection(size).eye)<.01,"Selection jumped before the second click");
    check(tracking::focus(a,action),"Double click focus");
    const auto before=a.time.currentTicks();
    const auto distance=a.camera.distance;
    tracking::advance(a,200ms);
    check(a.tracking.duration>0 && a.camera.distance<distance,"Zoom did not ease in");
    tracking::advance(a,2s);
    centered(a,id);
    check(a.time.currentTicks()==before && norm(v.forward-a.projection(size).forward)<1.e-10,
          "Camera motion changed time or orbital orientation");
    // The portable snapshot remains valid throughout the continuous scene.
    Atlas restored{SolarSnapshot::decode(a.encode())};
    tracking::advance(restored,0ns);
    centered(restored,id);
    check(restored.tracking.target==id,"Centered target was not restored");
}

void flightNavigation(Display& d) {
    auto& a=*d.atlas;
    const auto parked=a.time.currentTicks();
    const auto original=a.camera;
    d.perform(Action::orbitalMap);
    check(a.flightMap && a.ascent,"M must open the flight map in place");
    auto centeredOn=[&](int id) {
        const auto v=a.projection(size);
        const auto p=v.project(a.mapBodies()[id].position);
        check(p.depth>0 && std::hypot(p.x-v.cx,p.y-v.cy)<.001,"Flight map lost tracked object");
    };
    centeredOn(3);
    check(a.projection(size).cx==size.width/2,"Flight map is still offset by a side panel");
    auto focus=[&](Action action) {
        check(tracking::focus(a,action),"Flight focus request rejected");
        tracking::advance(a,2s);
    };
    for (int i=0;i<30;++i) tracking::zoom(a,-.35);
    check(a.flightCamera.distance>solar::earthRadius && a.flightCamera.distance<solar::earthRadius+2000,
          "Zoom passed through Earth or hit the old orbit-scale limit");
    for (int i=0;i<40;++i) tracking::zoom(a,.35);
    centeredOn(3);
    check(tracking::control(a,Action::lunar),"Lunar preset");
    tracking::advance(a,2s);
    const auto moon=a.projection(size).project(a.mapBodies()[9].position);
    check(a.pick({moon.x,moon.y},size)==Action::moon,"Moon has no flight-map hit target");
    focus(Action::moon);
    centeredOn(9);
    capture(d,@"flight-moon.png");
    for (int i=0;i<44;++i) tracking::zoom(a,.35);
    centeredOn(9);
    check(a.flightCamera.distance>40*solar::auMeters,"Flight zoom cannot reach the outer planets");
    check(tracking::control(a,Action::full),"Full system preset");
    tracking::advance(a,2s);
    centeredOn(0);
    capture(d,@"flight-solar.png");
    const auto v=a.projection(size);
    a.flightCamera.pan(23,-17,v);
    const auto p=a.projection(size).project(a.mapBodies()[0].position);
    check(std::hypot(p.x-v.cx-23,p.y-v.cy+17)<.001,"Map pan changed scale");
    focus(Action::fourth);
    centeredOn(3);
    focus(Action::fourth);
    centeredOn(3);
    check(a.flightCamera.distance<5.e7,"Local Earth focus unexpectedly backed out");
    focus(Action::mapCraft);
    const auto projected=a.projection(size);
    const auto ship=projected.project(a.mapBodies()[3].position+flightMap::vehicle(a).position);
    check(std::hypot(projected.cx-ship.x,projected.cy-ship.y)<.01,"Vehicle focus");
    check(a.time.currentTicks()==parked && !a.ascent->seconds() && a.camera.offset==original.offset &&
          a.camera.distance==original.distance,"Map navigation changed physical time or parked view");
    d.perform(Action::orbitalMap);
    check(!a.flightMap && a.ascent,"Returning from M replaced the flight");

    // At insertion the live map and the parked tracking station must both
    // resolve the same physical Earth radius and a continuous camera dolly.
    a.ascent->state=solar::Orbit{400,0}.insert();
    a.ascent->phase=solar::Ascent::Phase::orbit;
    check(orbitalFlight::insert(a),"Test insertion");
    d.perform(Action::orbitalMap);
    check(tracking::control(a,Action::fit),"Earth preset");
    tracking::advance(a,2s);
    orbitalFlight::advance(a,2s);
    const auto saved=a.orbital->time.currentTicks();
    centeredOn(3);
    capture(d,@"flight-orbit.png");
    const auto bodies=a.mapBodies();
    d.perform(Action::keepOrbit);
    check(a.craftView && !a.flightMap && a.time.currentTicks()==saved,"Orbit commit");
    check(a.mapBodies()==bodies,"Accepting the orbit moved the solar system at a fractional tick");
    const auto pose=a.projection(size);
    for (int i=0;i<36;++i) {
        tracking::zoom(a,.35);
        tracking::advance(a,17ms);
        centeredOn(3);
        check(a.projection(size).focal==pose.focal && a.craftView,"Orbit switched projection mid-zoom");
    }
    for (int i=0;i<36;++i) tracking::zoom(a,-.35);
    check(norm(a.projection(size).eye-pose.eye)<.01 && a.time.currentTicks()==saved,"Station zoom round trip");
}

void stationNavigation() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    d.perform(Action::orbitalMap);
    auto& a=*d.atlas;
    a.time.singleStep(1);
    auto& station=a.station.emplace();
    station.time=a.time;
    station.time.place({400,0});
    station.origin.at=station.time.currentTicks();
    station.origin.base=station.time.displayCraft();
    auto project=[&] {
        const auto state=a.stationState();
        check(state.has_value(),"Station missing after deployment");
        return a.projection(size).project(a.mapBodies()[solar::earthIndex].position+state->position);
    };
    auto followStation=[&] {
        const auto p=project();
        const auto hit=a.pick({p.x,p.y},size);
        check(hit==Action::mapStation && tracking::control(a,hit),"Station marker cannot be selected");
        check(tracking::focus(a,hit),"Station double click failed");
        tracking::advance(a,2s);
        const auto center=project();
        check(std::hypot(center.x-size.width/2,center.y-size.height/2)<.01,
              "Map camera missed the station");
    };
    check(tracking::focus(a,Action::fourth),"Missing Earth focus");
    tracking::advance(a,2s);
    followStation();
    a.time.singleStep(1);
    tracking::advance(a,1s);
    const auto p=project();
    check(std::hypot(p.x-size.width/2,p.y-size.height/2)<.01,"Lost station after clock advance");
    capture(d,@"tracking-station.png");
    a.time.seekTicksExact(0);
    tracking::advance(a,0ns);
    check(!a.stationState() && a.tracking.target==solar::earthIndex &&
          !tracking::focus(a,Action::mapStation),"Station persisted before deployment");
    centered(a,solar::earthIndex);
    a.time.seekTicksExact(a.time.latestTicks());
    auto& launch=a.ascent.emplace();
    launch.state=solar::Orbit{320,0}.insert();
    launch.phase=solar::Ascent::Phase::orbit;
    check(orbitalFlight::insert(a),"Test chaser insertion");
    d.perform(Action::orbitalMap);
    check(a.flightMap && a.pick({size.width-100,83},size)==Action::stationTransfer,
          "Station has no rendezvous command");
    capture(d,@"flight-station.png");
    followStation();
    a.orbital->pilot.transfer.remaining=1'000'000'000;
    check(a.pick({size.width-100,41},size)==Action::cancelTransfer &&
          a.pick({size.width-200,41},size)!=Action::planBurn,
          "Transfer map exposed an unavailable burn or hid abort");
}

void run() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    d.perform(Action::orbitalMap);
    auto& a=*d.atlas;
    check(!a.atCenter() && !a.editing() && a.inner,"Station did not open on the solar scene");
    if (!a.time.paused()) d.perform(Action::play);
    capture(d,@"tracking-start.png");
    doubleClick(a,3);
    capture(d,@"tracking-earth.png");
    capture(d,@"tracking-compact.png",NSMakeSize(800,540));
    d.perform(Action::play);
    const auto start=a.bodies();
    a.time.advance(500ms);
    tracking::advance(a,500ms);
    check(a.bodies()!=start,"Solar clock did not advance");
    centered(a,3);
    d.perform(Action::play);
    doubleClick(a,9);
    capture(d,@"tracking-moon.png");
    d.perform(Action::play);
    a.time.advance(500ms);
    tracking::advance(a,500ms);
    centered(a,9);
    d.perform(Action::play);

    // The scroll route can traverse all scales while staying on the Moon.
    while (a.camera.distance<4*solar::auMeters) a.camera.zoom(.35);
    centered(a,9);
    check(tracking::control(a,Action::inner),"Inner preset");
    tracking::advance(a,2s);
    centered(a,0);
    capture(d,@"tracking-out.png");
    doubleClick(a,4);
    capture(d,@"tracking-mars.png");

    // A close planet-to-planet trip backs out before approaching its target.
    check(tracking::focus(a,Action::fourth),"Transfer to Earth");
    tracking::advance(a,900ms);
    check(a.camera.distance>solar::auMeters,"Planet transfer stayed at surface scale");
    tracking::interrupt(a);
    a.camera.orbit(14,40);
    const auto direction=a.projection(size).forward;
    tracking::advance(a,2s);
    check(a.projection(size).forward==direction,"Drag did not interrupt the transition");
    d.perform(Action::spaceCenter);
    d.perform(Action::orbitMission);
    check(a.ascent && !a.flightMap,"Launching after tracking failed");
    flightNavigation(d);
    stationNavigation();
    std::cout << "Continuous solar tracking, paused zoom, orbital motion, saved focus and drag passed\n";
}
} // namespace

int main() {
    @autoreleasepool {
        try { run(); }
        catch (const std::exception& e) {
            std::cerr << "Tracking check failed: " << e.what() << '\n';
            return 1;
        }
    }
    return 0;
}
