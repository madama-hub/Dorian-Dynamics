#include "display.hpp"
#include "mission.hpp"
#include "snapshot_file.hpp"

#include <iostream>
#include <stdexcept>

namespace {
using namespace viewer;
using namespace std::chrono_literals;

void check(bool valid,const char* message) {
    if (!valid) throw std::runtime_error(message);
}

void capture(const Display& d,NSString* file,int width=1280,int height=800) {
    @autoreleasepool {
        auto bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:width
            pixelsHigh:height bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
            colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
        d.draw(NSMakeSize(width,height));
        [NSGraphicsContext restoreGraphicsState];
        auto data=[bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        check([data writeToFile:file atomically:YES],"PNG export failed");
    }
}

void aircraft(Display& d) {
    d.perform(Action::buildPlane);
    check(d.atlas->airframe.has_value(),"Aircraft hangar did not open");
    d.perform(Action::aircraftPart5);
    const auto design=*d.atlas->airframe;
    check(design.wing==1,"Aircraft part did not change");
    capture(d,@"aircraft-hangar.png");
    capture(d,@"aircraft-hangar-compact.png",800,540);
    auto file=[NSURL fileURLWithPath:@"center-aircraft.periplane"];
    saveFile(file,d);
    d.perform(Action::buildCancel);
    check(d.atlas->atCenter() && d.atlas->planeDesign!=design,"Cancel applied the aircraft draft");
    openFile(file,d);
    check(d.atlas && d.atlas->airframe==design,"Aircraft design round trip");
    d.perform(Action::buildLaunch);
    check(d.atlas->plane && d.atlas->plane->design==design && !d.atlas->airframe,"Runway rollout");
    capture(d,@"runway.png");
    d.perform(Action::groundLaunch);
    auto& plane=*d.atlas->plane;
    plane.advance(24031ms);
    check(plane.phase==solar::PlaneFlight::Phase::flying && plane.y>0,"Guided takeoff");
    capture(d,@"aircraft-flight.png");
    const auto before=plane.steps;
    d.perform(Action::orbitalMap);
    check(d.atlas->flightMap,"Aircraft map did not open");
    capture(d,@"aircraft-map.png");
    d.perform(Action::orbitalMap);
    check(!d.atlas->flightMap && d.atlas->plane && d.atlas->plane->steps==before,"Aircraft map switch changed the flight");

    auto flight=[NSURL fileURLWithPath:@"center-flight.perihelion"];
    saveFile(flight,d);
    Display reopened;
    openFile(flight,reopened);
    check(reopened.atlas && reopened.atlas->plane && reopened.atlas->plane->paused,"Aircraft must reopen paused");
    auto& restored=*reopened.atlas->plane;
    auto matches=[&] {
        return restored.design==plane.design && restored.steps==plane.steps && restored.fraction==plane.fraction &&
               restored.phase==plane.phase && restored.x==plane.x && restored.y==plane.y && restored.z==plane.z &&
               restored.vx==plane.vx && restored.vy==plane.vy && restored.vz==plane.vz && restored.fuel==plane.fuel;
    };
    check(matches(),"Aircraft checkpoint state");
    reopened.perform(Action::play);
    plane.advance(967ms);
    restored.advance(967ms);
    check(restored.steps>before && matches(),"Resumed aircraft diverged");
    std::cout << "Aircraft design, takeoff, map and checkpoint at " << restored.y << " m\n";
    d.perform(Action::exitGround);
    d.perform(Action::spaceCenter);
    check(d.atlas->atCenter(),"Return from aircraft to center");
}

void rocket(Display& d) {
    d.perform(Action::buildRocket);
    d.perform(Action::surveyModule);
    check(d.atlas->blueprint && d.atlas->blueprint->module==1,"Survey module selection");
    const auto design=*d.atlas->blueprint;
    capture(d,@"rocket-hangar.png");
    capture(d,@"rocket-hangar-compact.png",800,540);
    auto file=[NSURL fileURLWithPath:@"center-survey.perirocket"];
    saveFile(file,d);
    d.perform(Action::buildCancel);
    check(d.atlas->atCenter() && d.atlas->design!=design,"Cancel applied the rocket draft");
    openFile(file,d);
    check(d.atlas && d.atlas->blueprint==design,"Survey design round trip");
    d.perform(Action::buildLaunch);
    check(d.atlas->ascent && d.atlas->ascent->design==design,"Survey module missing on pad");

    // Use the reference launcher for the timed insertion and toggle checks.
    d.perform(Action::buildRocket);
    d.perform(Action::defaultRocket);
    d.perform(Action::buildLaunch);
    auto& a=*d.atlas;
    check(a.ascent && a.ascent->design==solar::Rocket{},"Default vehicle rollout");
    for (int i=0;i<6;++i) d.perform(Action::bankRight);
    d.perform(Action::orbitalMap);
    d.perform(Action::groundLaunch);
    check(a.flightMap && a.ascent,"Lost map on ignition");
    d.perform(Action::orbitalMap);
    missionView::advance(a,45s);
    check(a.ascent && !a.ascent->done(),"Expected live powered ascent");
    const auto ascent=a.ascent->state;
    d.perform(Action::orbitalMap);
    check(a.flightMap && a.ascent && !a.time.run().flight(),"Ascent map committed a flight");
    capture(d,@"ascent-map.png");
    capture(d,@"ascent-map-compact.png",800,540);
    auto checkpoint=[NSURL fileURLWithPath:@"ascent-map.perihelion"];
    saveFile(checkpoint,d);
    Display reopened;
    openFile(checkpoint,reopened);
    check(reopened.atlas && reopened.atlas->flightMap && reopened.atlas->ascent &&
          reopened.atlas->ascent->paused && reopened.atlas->ascent->state==ascent,"Map checkpoint");
    d.perform(Action::orbitalMap);
    check(!a.flightMap && a.ascent && a.ascent->state==ascent,"Map switch changed ascent state");

    // Cross insertion with the map still open, then sample the live coast.
    d.perform(Action::orbitalMap);
    missionView::advance(a,195s);
    check(a.flightMap && !a.ascent && a.orbital && a.orbital->provisional && !a.time.run().flight(),
          "Map lost the provisional orbit during insertion");
    missionView::advance(a,500ms);
    const auto coast=a.orbital->time.displayCraft();
    check(std::abs(a.orbital->seconds()-962.)<1e-6,"Clock stopped in flight map");
    capture(d,@"orbit-map.png");
    d.perform(Action::orbitalMap);
    check(!a.flightMap && a.orbital && !a.time.run().flight() && a.orbital->time.displayCraft()==coast,
          "Leaving the coast map changed the flight");
    d.perform(Action::orbitalMap);
    d.perform(Action::keepOrbit);
    check(!a.flightMap && !a.orbital && a.craftView && a.time.run().inFlight() && a.time.displayCraft()==coast,
          "Keep orbit did not commit the displayed spacecraft");
    std::cout << "Survey module, live ascent, orbital handoff and explicit orbit commit passed\n";
}

void run() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    check(d.atlas && d.atlas->atCenter(),"Space center did not open");
    capture(d,@"space-center.png");
    capture(d,@"space-center-compact.png",800,540);
    check(d.pick({390,505},{1280,800})==Action::buildRocket &&
          d.pick({754,410},{1280,800})==Action::buildPlane &&
          d.pick({1060,380},{1280,800})==Action::orbitalMap,"Campus buildings");
    check(d.pick({160,74},{800,540})==Action::buildRocket &&
          d.pick({400,74},{800,540})==Action::buildPlane &&
          d.pick({640,74},{800,540})==Action::orbitalMap,"Compact space center cards");
    d.perform(Action::orbitalMap);
    check(!d.atlas->atCenter() && !d.atlas->lunar,"Tracking station");
    d.perform(Action::spaceCenter);
    aircraft(d);
    rocket(d);
}
} // namespace

int main(int argc,char** argv) {
    @autoreleasepool {
        try {
            run();
            if (argc==3) {
                Display d;
                openFile([NSURL fileURLWithPath:@(argv[1])],d);
                check(d.atlas && d.atlas->blueprint && !d.atlas->blueprint->module,"Legacy rocket default module");
                openFile([NSURL fileURLWithPath:@(argv[2])],d);
                check(d.atlas && flightSnapshot(d) && !d.atlas->blueprint,"Legacy flight checkpoint");
                std::cout << "Legacy rocket and flight imported\n";
            }
        }
        catch (const std::exception& e) {
            std::cerr << "Space center check failed: " << e.what() << '\n';
            return 1;
        }
    }
    return 0;
}
