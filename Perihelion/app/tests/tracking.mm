#include "tracking.hpp"
#include "earth.hpp"
#include "world.hpp"
#include "flight_map.hpp"
#include "fleet.hpp"
#include "station.hpp"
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

using Scene=std::vector<unsigned char>;
Scene capture(const Display& d,NSString* file,NSSize extent=size) {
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
        // Compare the shared scene including labels, excluding the top
        // controls and lower clock, which have different flight functions.
        const auto bytes=bitmap.bytesPerRow;
        return {bitmap.bitmapData+150*bytes,bitmap.bitmapData+(NSInteger(extent.height)-150)*bytes};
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
    const auto scene=capture(d,@"flight-orbit.png");
    const auto eye=a.projection(size).eye;
    const auto bodies=a.mapBodies();
    d.perform(Action::keepOrbit);
    check(a.craftView && !a.flightMap && a.time.currentTicks()==saved,"Orbit commit");
    check(a.mapBodies()==bodies,"Accepting the orbit moved the solar system at a fractional tick");
    const auto pose=a.projection(size);
    check(norm(pose.eye-eye)<.001,"Orbit commit reset the camera");
    check(scene==capture(d,@"tracking-orbit.png"),"Orbit commit changed visible map pixels");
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

void fleetNavigation() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    auto& a=*d.atlas;
    fleet::practice(a);
    check(a.controlOpen && a.fleet.size()==3,"Missing fleet");
    a.perform(Action::fleetFly);
    check(a.orbitalPilot(),"No active orbiter");
    a.perform(Action::orbitalMap);
    tracking::control(a,Action::fit);
    tracking::advance(a,2s);
    capture(d,@"flight-fleet.png");
    a.flightCamera.pan(28,-16,a.projection(size));
    const auto camera=a.projection(size);
    const auto origin=a.mapBodies();
    a.perform(Action::missionControl);
    a.perform(Action::fleetHome);
    a.perform(Action::orbitalMap);
    check(!a.flightMap && !a.atCenter() && origin==a.mapBodies(),"Parking moved world");
    const auto view=a.projection(size);
    check(norm(camera.eye-view.eye)<.001 && camera.forward==view.forward,
          "Parking changed camera pose");
    capture(d,@"tracking-fleet.png");
    const auto& ship=a.fleet.back();
    const auto state=fleet::sample(a,ship);
    check(bool(state),"Parked ship lost");
    const auto p=view.project(origin[solar::earthIndex].position+state->position);
    const auto hit=a.pick({p.x,p.y},size);
    for (int i=0;i<2;++i) {
        check(tracking::focus(a,hit),"Parked ship cannot be followed");
        tracking::advance(a,2s);
    }
    check(a.tracking.target==tracking::fleetBase+int(a.fleet.size())-1 &&
          a.camera.distance<280.,"Camera did not reach parked ship");
    const auto scene=capture(d,@"tracking-vehicle.png");
    const auto close=a.projection(size);
    a.perform(Action::missionControl);
    a.perform(Action::fleetRow1);
    a.perform(Action::fleetFly);
    check(a.orbitalPilot(),"Ship resume");
    a.perform(Action::orbitalMap);
    check(norm(a.projection(size).eye-close.eye)<.001,"Ship resume camera changed");
    check(scene==capture(d,@"flight-vehicle.png"),"Resuming changed visible mesh or horizon");
}

void dockingNavigation() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    auto& a=*d.atlas;
    stationOps::practiceAssembly(a);
    check(a.orbitalPilot() && a.orbital->pilot.dock.station,"No active approach");
    capture(d,@"cockpit-docking.png");
    a.perform(Action::orbitalMap);
    for (int i=0;i<2;++i) {
        check(tracking::focus(a,Action::mapStation),"Station focus");
        tracking::advance(a,2s);
    }
    capture(d,@"flight-docking.png");
}

void surfaceNavigation() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    d.perform(Action::orbitalMap);
    auto& a=*d.atlas;
    if (!a.time.paused()) a.perform(Action::play);
    const auto at=a.time.currentTicks();
    const auto v=a.projection(size);
    // Compare the tangent-cone projection to a separate angular calculation.
    const double jupiter=tracking::diskRadius(5,v,6.0e11);
    const double expected=v.focal*std::tan(std::asin(69911000./6.0e11));
    check(std::abs(jupiter-expected)<1.e-12 && jupiter<.2,"Gas giant scale");
    std::cout<<"Jupiter at 600 million km, disk diameter "<<2*jupiter<<" pt, radius error "
             <<std::abs(jupiter-expected)<<" pt\n";
    check(a.pick({310,755},size)==Action::mapBase,"Sage Flats shortcut");
    a.perform(Action::mapBase);
    auto halfStep=a;
    const auto fixedEye=[&]() {
        return solar::earth::rotate(a.projection(size).eye-a.mapBodies()[3].position,
                                   -flightMap::earthTime(a));
    };
    double error=0;
    for (int i=0;i<120;++i) {
        tracking::advance(a,40ms);
        const auto v=a.projection(size);
        check(norm(fixedEye())>solar::earthRadius,"Camera crossed Earth");
        if (a.tracking.target!=tracking::siteId) continue;
        const auto p=v.project(tracking::sitePosition(a));
        error=std::max(error,std::hypot(p.x-v.cx,p.y-v.cy));
        if (i==49) capture(d,@"base-earth.png");
        if (i==67) capture(d,@"base-continent.png");
        if (i==79) capture(d,@"base-hills.png");
        if (i==90) capture(d,@"base-runway.png");
    }
    check(!a.atCenter() && !a.editing() && a.time.currentTicks()==at &&
          a.tracking.target==tracking::siteId && !a.tracking.duration &&
          a.camera.distance<500 && error<.002,"Map descent did not reach Sage Flats");
    for (int i=0;i<240;++i) tracking::advance(halfStep,20ms);
    const auto stepError=norm(a.projection(size).eye-halfStep.projection(size).eye);
    std::cout<<"Final eye difference at 40 and 20 ms "<<stepError<<" m\n";
    check(stepError<.001,"Camera depends on display step");
    capture(d,@"base-close.png");
    capture(d,@"base-compact.png",NSMakeSize(800,540));
    const auto start=fixedEye();
    auto roof=[&](double east,double height,double south) {
        auto p=a.projection(size).project(tracking::sitePosition(a)+solar::earth::rotate(
            {height-11.,east,-south},flightMap::earthTime(a)));
        return a.pick({p.x,p.y},size);
    };
    check(roof(-94,69,-31)==Action::buildRocket && roof(86,28,39)==Action::buildPlane &&
          roof(-44,28,71)==Action::missionControl,"Picking buildings through the orbital camera");
    auto hangar=a;
    hangar.perform(roof(-94,69,-31));
    check(hangar.blueprint && hangar.time.currentTicks()==at,"Build directly from map");
    auto exit=a;
    exit.perform(Action::mapEarth);
    tracking::advance(exit,3s);
    check(exit.tracking.target==3 && !exit.atCenter(),"Return to Earth");
    const auto base=exit.projection(size).project(tracking::sitePosition(exit));
    tracking::zoomAt(exit,size,{base.x,base.y},-.35);
    tracking::advance(exit,6s);
    check(exit.tracking.target==tracking::siteId,"Scroll over site failed");
    a.time.singleStep(1);
    tracking::advance(a,0ns);
    const auto drift=norm(fixedEye()-start);
    std::cout<<"Surface target error "<<error<<" pt, body-fixed eye drift "<<drift<<" m\n";
    check(drift<.001,"Ground camera slid after time advance");
    a.time.seekTicksExact(at);
    tracking::advance(a,0ns);
    check(norm(fixedEye()-start)<.001,"Ground camera failed to rewind");
    check(tracking::dragSite(a,size,-118,20,false),"Orbit the campus");
    tracking::zoom(a,-.42);
    capture(d,@"base-orbit.png");
    check(norm(start-fixedEye())>50 && a.camera.distance<340,"In-place orbit and zoom");
    auto panned=a;
    tracking::dragSite(panned,size,52,9,true);
    Atlas restored{SolarSnapshot::decode(panned.encode())};
    tracking::advance(restored,0ns);
    tracking::advance(restored,100ms);
    check(restored.tracking.target==tracking::siteId &&
          norm(restored.projection(size).eye-panned.projection(size).eye)<.001,"Panned site restore");
    tracking::zoom(a,1.9);
    const auto pin=a.projection(size).project(tracking::sitePosition(a));
    check(a.pick({pin.x,pin.y+24.},size)==Action::mapBase,"Projected campus label");
    auto refocus=a;
    refocus.perform(Action::mapBase);
    check(refocus.tracking.duration>0 && refocus.camera.distance==a.camera.distance,"Pin jumped");
    tracking::advance(refocus,4s);
    check(refocus.camera.distance<500 && !refocus.atCenter(),"Pin approach");

    for(int i=0;i<29;++i) tracking::zoom(a,.4);
    check(a.tracking.target==3 && a.camera.distance>solar::earthRadius*4.,"Zoom back to Earth");
    capture(d,@"base-out.png");
    d.perform(Action::spaceCenter);
    d.perform(Action::orbitMission);
    d.perform(Action::orbitalMap);
    check(a.flightMap && a.ascent && a.pick({410,755},size)==Action::mapBase,"Flight map base button");
    a.perform(Action::mapBase);
    tracking::advance(a,6s);
    check(a.flightMap && a.flightTracking.target==tracking::siteId && !a.ascent->seconds() &&
          norm(fixedEye()-start)<.001,"Flight map and tracking map disagree at the base");
    capture(d,@"base-flight.png");
    tracking::zoom(a,1.25);
    capture(d,@"base-pad.png");
    for (int i=0;i<2;++i) {
        a.perform(Action::spacecraft);
        tracking::advance(a,2s);
    }
    check(a.flightMap && a.ascent && a.flightCamera.distance<400.,"Follow launcher on pad");
    capture(d,@"base-launcher.png");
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
    fleetNavigation();
    dockingNavigation();
    surfaceNavigation();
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
