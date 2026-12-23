#include "display.hpp"
#include "mission.hpp"
#include "snapshot_file.hpp"
#include "placement.hpp"
#include "landscape.hpp"
#include "attached.hpp"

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

void layouts() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    auto& a=*d.atlas;
    const NSSize size{1280,800};
    auto at=[&](Vec3 v){
        const auto lens=landscape::hangarCamera(a,size);
        const auto p=lens.project(lens.camera(v));
        return NSMakePoint(p.x,size.height-p.y);
    };
    auto attach=[&](NSPoint tray,Action tool,Vec3 v){
        check(d.pick(tray,size)==tool,"Attachment tray target");
        const auto p=at(v);
        check(placement::down(a,tool,tray,size),"Grab new part");
        placement::drag(a,p,size);
        check(a.layout->ghost.has_value(),"Missing placement preview");
        placement::up(a,p,size);
        check(!a.layout->ghost && a.layout->selected>=0,"Attachment was not placed");
    };
    d.perform(Action::buildRocket);
    check(d.pick({640,100},size)==Action::placeParts,"Rocket placement button");
    d.perform(Action::placeParts);
    auto& r=*a.blueprint;
    const double baseline=r.mass();
    d.perform(Action::partSnap);
    d.perform(Action::partSym4);
    attach({100,451},Action::partB,{2.2,11,0});
    std::cout << "Group " << int(r.parts.at(0).kind) << " x" << r.parts.at(0).copies
              << " at " << r.parts.at(0).station << " on stage " << r.parts.at(0).stage
              << ", " << r.mass() << " kg, T " << r.stageThrust(0) << " N, fuel " << r.stageCapacity(0) << " kg\n";
    check(r.parts.size()==1 && r.parts[0].copies==4 && r.mass()==baseline+80000 &&
        r.stageThrust(0)==7800000 && r.stageCapacity(0)==372000,"Four powered boosters");
    const auto cm=placement::balance(a);
    check(std::hypot(cm.x,cm.z)<1e-10,"Unbalanced radial group");
    d.perform(Action::partSym1);
    check(r.mass()==baseline+20000,"Symmetry edit");
    d.perform(Action::partUndo);
    check(r.mass()==baseline+80000,"Undo symmetry");
    d.perform(Action::partRedo);
    d.perform(Action::partSym4);
    d.perform(Action::partA);
    d.perform(Action::partSym4);
    const auto p=at({1,24,2});
    placement::hover(a,p,size);
    check(r.parts.size()==1 && d.pick(p,size)==Action::partCanvas,"Hover changed the design");
    placement::down(a,Action::partCanvas,p,size);
    placement::up(a,p,size);
    check(r.parts.size()==2 && r.parts.back().kind==solar::PartKind::fin,"Click to place");
    d.perform(Action::partDelete);
    check(r.parts.size()==1,"Delete whole symmetry group");
    d.perform(Action::partUndo);
    const auto handle=at(attached::anchor(r,r.parts.back(),0));
    check(placement::down(a,d.pick(handle,size),handle,size),"Pick attachment on 3D assembly");
    const auto dest=at({1,29,2});
    placement::up(a,dest,size);
    check(r.parts.back().station>.7 && r.parts.back().copies==4,"Drag all copies");
    capture(d,@"rocket-placement.png");
    capture(d,@"rocket-placement-compact.png",800,540);
    d.perform(Action::placeParts);
    d.perform(Action::moveStageUp);
    check(r.parts.front().stage==1 && r.parts.back().stage==1,"Lost parts on reordered stage");
    d.perform(Action::moveStageDown);
    d.perform(Action::addStage);
    d.perform(Action::removeStage);
    const auto rocket=r;
    auto file=[NSURL fileURLWithPath:@"ring.perirocket"];
    saveFile(file,d);
    d.perform(Action::buildCancel);
    openFile(file,d);
    check(a.blueprint==rocket,"Rocket design round trip");
    d.perform(Action::buildLaunch);
    d.perform(Action::groundLaunch);
    missionView::advance(a,2s);
    check(a.ascent && a.ascent->design==rocket && a.ascent->altitude()>0,"Mounted rocket flight");
    auto flight=[NSURL fileURLWithPath:@"ring.perihelion"];
    saveFile(flight,d);
    Display loaded;
    openFile(flight,loaded);
    check(loaded.atlas->ascent && loaded.atlas->ascent->design==rocket &&
        loaded.atlas->ascent->state==a.ascent->state,"Mounted rocket checkpoint");
    capture(d,@"rocket-attached.png");
    d.perform(Action::exitGround);
    d.perform(Action::spaceCenter);
    d.perform(Action::buildPlane);
    check(d.pick({640,110},size)==Action::placeParts,"Aircraft placement button");
    d.perform(Action::placeParts);
    auto& ac=*a.airframe;
    const auto wing=attached::handle(ac,1,1);
    const auto grip=at(wing);
    check(placement::down(a,d.pick(grip,size),grip,size) && a.layout->stock==1,"Pick wing");
    placement::up(a,at(wing+Vec3{1,0,0}),size);
    check(std::abs((ac.wingStation-.485)*11-1.)<1.e-6,"Rail motion differs from cursor");
    d.perform(Action::partB);
    d.perform(Action::partSym2);
    attach({100,451},Action::partB,{-.8,1.3,2.4});
    const auto port=attached::anchor(ac,ac.parts.front(),1),starboard=attached::anchor(ac,ac.parts.front(),0);
    check(port.x==starboard.x && port.y==starboard.y && port.z==-starboard.z &&
          ac.thrust()==26500,"Mirror pair geometry or thrust");
    attach({100,533},Action::partA,{2.,1.25,.57});
    check(ac.area()>24 && ac.mass()==4000,"Added wings and jets");
    capture(d,@"plane-placement.png");
    capture(d,@"plane-placement-compact.png",800,540);
    const auto plane=ac;
    file=[NSURL fileURLWithPath:@"tandem.periplane"];
    saveFile(file,d);
    d.perform(Action::placeParts);
    d.perform(Action::buildCancel);
    openFile(file,d);
    check(a.airframe==plane,"Aircraft design round trip");
    d.perform(Action::buildLaunch);
    d.perform(Action::groundLaunch);
    a.plane->advance(20s);
    check(a.plane->design==plane && a.plane->y>0,"Mounted aircraft takeoff");
    capture(d,@"plane-attached.png");
    flight=[NSURL fileURLWithPath:@"tandem.perihelion"];
    saveFile(flight,d);
    openFile(flight,loaded);
    check(loaded.atlas->plane && loaded.atlas->plane->design==plane && loaded.atlas->plane->y==a.plane->y,
          "Mounted aircraft checkpoint");
    std::cout << "Part editing, mirror pair, radial symmetry, stage routing and both vehicle saves passed\n";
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
    layouts();
}
} // namespace

int main(int argc,char** argv) {
    @autoreleasepool {
        try {
            run();
            if (argc>=3) {
                Display d;
                openFile([NSURL fileURLWithPath:@(argv[1])],d);
                check(d.atlas && d.atlas->blueprint && !d.atlas->blueprint->module,"Legacy rocket default module");
                openFile([NSURL fileURLWithPath:@(argv[2])],d);
                check(d.atlas && flightSnapshot(d) && !d.atlas->blueprint,"Legacy flight checkpoint");
                std::cout << "Legacy rocket and flight imported\n";
            }
            if (argc==7) {
                Display d;
                openFile([NSURL fileURLWithPath:@(argv[3])],d);
                check(d.atlas && d.atlas->blueprint && d.atlas->blueprint->module==1 &&
                      d.atlas->blueprint->parts.empty(),"0.27 Survey import");
                openFile([NSURL fileURLWithPath:@(argv[4])],d);
                check(d.atlas->airframe && d.atlas->airframe->wing==1 &&
                      d.atlas->airframe->parts.empty(),"0.27 aircraft import");
                openFile([NSURL fileURLWithPath:@(argv[5])],d);
                check(d.atlas->plane && d.atlas->plane->paused,"0.27 airborne import");
                openFile([NSURL fileURLWithPath:@(argv[6])],d);
                check(d.atlas->ascent && d.atlas->flightMap && d.atlas->ascent->paused,"0.27 ascent import");
                std::cout << "0.27 rocket, aircraft and both checkpoints imported\n";
            }
        }
        catch (const std::exception& e) {
            std::cerr << "Space center check failed: " << e.what() << '\n';
            return 1;
        }
    }
    return 0;
}
