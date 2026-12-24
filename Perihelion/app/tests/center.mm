#include "display.hpp"
#include "mission.hpp"
#include "snapshot_file.hpp"
#include "placement.hpp"
#include "clearance.hpp"
#include "landscape.hpp"
#include "spaceport.hpp"
#include "attached.hpp"
#include "models.hpp"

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

void habitat(Display& d) {
    check(d.pick({781,698},{1280,800})==Action::stationPreset &&
          d.pick({497,445},{800,540})==Action::stationPreset,"Station payload control");
    d.perform(Action::stationPreset);
    const auto& stock=*d.atlas->blueprint;
    std::cout << "Station launcher " << stock.mass() << " kg, TWR " << stock.twr()
              << ", ideal delta-v " << stock.deltaV() << " m/s, height " << stock.height() << " m\n";
    d.perform(Action::crewModule);
    d.perform(Action::moreTanks);
    d.perform(Action::morePayload);
    const auto edited=*d.atlas->blueprint;
    d.perform(Action::stationPreset);
    const auto station=*d.atlas->blueprint;
    check(station.module==solar::stationModule && station.stages==edited.stages &&
          station.payload==2000 && station.valid(),"Station preset changed the launcher");
    auto crew=station;
    crew.module=0;
    check(station.mass()-crew.mass()==2320 && station.height()-crew.height()==1,
          "Station hardware mass or height");
    auto invalid=station;
    invalid.payload+=500;
    check(!invalid.valid(),"Station accepted an inconsistent launch mass");
    d.perform(Action::morePayload);
    check(*d.atlas->blueprint==station,"Station accepted additional payload");
    d.perform(Action::lessPayload);
    check(*d.atlas->blueprint==station,"Station allowed removal of structure");
    capture(d,@"station-hangar.png");
    capture(d,@"station-hangar-compact.png",800,540);
    auto file=[NSURL fileURLWithPath:@"center-station.perirocket"];
    saveFile(file,d);
    d.perform(Action::defaultRocket);
    check(*d.atlas->blueprint==solar::Rocket{},"Reset did not restore Crew");
    openFile(file,d);
    check(d.atlas && d.atlas->blueprint==station,"Station design round trip");
    d.perform(Action::crewModule);
    check(d.atlas->blueprint==crew,"Crew selection lost the launcher");
    d.perform(Action::defaultRocket);

    for (bool deployed:{false,true}) {
        three::Mesh habitat;
        three::station(habitat,{},deployed);
        double radius=0,top=-10,bottom=10;
        for (const auto& face:habitat.faces) for (auto v:{face.a,face.b,face.c}) {
            radius=std::max(radius,std::hypot(v.x,v.z));
            top=std::max(top,v.y);
            bottom=std::min(bottom,v.y);
        }
        check(top==solar::Docking::arm && bottom==-3,"Station port or base datum");
        check(deployed?radius>11:radius<=2.2,"Station array deployment");
        std::cout << "Station " << (deployed?"deployed":"folded") << " radius " << radius
                  << " m, " << habitat.faces.size() << " triangles\n";
    }

    // The asymmetric payload shifts the orbital reference point. Every
    // mount should still agree with its physics center in the same frame.
    solar::Assembly built;
    for (int i=0;i<solar::Assembly::ports;++i) {
        const int module=1+i%3;
        check(built.install(i,module,2000+solar::modules[module].addedMass),"Install station segment");
    }
    const auto offset=built.body(93).center;
    auto mesh=[](three::V p){return three::V{p.y,p.x,-p.z};};
    const three::Transform hub{mesh(-1.*offset)};
    for (int i=0;i<solar::Assembly::ports;++i) {
        const auto mount=three::stationPort(hub,i);
        const int module=built.slots[i].module;
        const double length=solar::modules[module].height;
        check(norm(mount.base-mesh(built.port(i)-offset))<1e-12,"Incorrect port position");
        check(norm(mount.apply({0,-.5*length,0})-mesh(built.center(i)-offset))<1e-12,
              "Incorrect orientation of installed module");
        double low=0,high=-length,radius=0;
        for (const auto& face:three::stationSegment(module,false).faces)
            for (auto v:{face.a,face.b,face.c}) {
                low=std::min(low,v.y);
                high=std::max(high,v.y);
                radius=std::max(radius,std::hypot(v.x,v.z));
            }
        check(std::abs(low+length)<1e-12 && std::abs(high)<1e-12 && radius<=2.2,
              "Station segment exceeds its mounting envelope");
    }
}

void rocket(Display& d) {
    d.perform(Action::buildRocket);
    habitat(d);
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
    missionView::advance(a,225s);
    check(a.flightMap && !a.ascent && a.orbital && a.orbital->provisional && !a.time.run().flight(),
          "Map lost the provisional orbit during insertion");
    missionView::advance(a,500ms);
    const auto coast=a.orbital->time.displayCraft();
    check(std::abs(a.orbital->seconds()-1082.)<1e-6,"Clock stopped in flight map");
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
    check(!a.showCenters,"Clean hangar default");
    d.perform(Action::partBalance);
    check(a.showCenters,"Show centers");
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
    const auto wet=placement::balance(a);
    check(norm(wet-solar::centers(r).mass)<1e-10,"Mass marker differs from simulation");
    check(d.pick({1190,643},size)==Action::partFuel && d.pick({1100,643},size)==Action::partStage,
          "Stage and fuel preview buttons");
    capture(d,@"rocket-single.png");
    saveFile([NSURL fileURLWithPath:@"Single-booster.perirocket"],d);
    d.perform(Action::partFuel);
    d.perform(Action::partStage);
    const auto upper=solar::centers(r,1,0).mass+Vec3{0,r.stages[0].height(),0};
    check(norm(placement::balance(a)-upper)<1e-10,"Spent stage still affects upper-stage preview");
    d.perform(Action::partStage);
    check(norm(placement::balance(a)-wet)>.1 && r.mass()==baseline+20000,"Dry preview mutated the design");
    d.perform(Action::partFuel);
    d.perform(Action::partBalance);
    check(!a.showCenters,"Hide centers");
    d.perform(Action::partBalance);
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
    check(clearance::check(r).empty(),"Reference rocket clearance");
    r.parts.push_back(r.parts[0]);
    d.perform(Action::buildLaunch);
    check(a.layout && a.layout->selected>=0 && !a.ascent,"Rocket overlap did not prevent launch");
    capture(d,@"rocket-overlap.png");
    check(d.pick({1190,41},size)==Action::partConflict,"Overlap review");
    d.perform(Action::partConflict);
    check(a.layout->selected==2,"Review should cycle implicated attachments");
    d.perform(Action::partDelete);
    check(r==rocket,"Resolve rocket conflict");
    d.perform(Action::placeParts);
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
    ac.parts.push_back({solar::PartKind::jet,0,.78,1.5707963267948966,2.,2});
    d.perform(Action::placeParts);
    d.perform(Action::buildLaunch);
    check(a.layout && a.layout->selected==0 && !a.plane,"Mirrored jet collision bypassed rollout check");
    saveFile([NSURL fileURLWithPath:@"draft.periplane"],d);
    capture(d,@"plane-overlap.png");
    d.perform(Action::partDelete);
    const auto wing=attached::handle(ac,1,1);
    const auto grip=at(wing);
    check(placement::down(a,d.pick(grip,size),grip,size) && a.layout->stock==1,"Pick wing");
    placement::up(a,at(wing+Vec3{1,0,0}),size);
    check(std::abs((ac.wingStation-.485)*11-1.)<1.e-6,"Rail motion differs from cursor");
    d.perform(Action::partB);
    d.perform(Action::partSym2);
    attach({100,451},Action::partB,{-1.,2.6,.1});
    const auto port=attached::anchor(ac,ac.parts.front(),1),starboard=attached::anchor(ac,ac.parts.front(),0);
    check(port.x==starboard.x && port.y==starboard.y && port.z==-starboard.z &&
          ac.thrust()==26500,"Mirror pair geometry or thrust");
    attach({100,533},Action::partA,{4.,1.25,.32});
    check(ac.area()>24 && ac.mass()==4000,"Added wings and jets");
    // Both layouts fit. Moving lift far forward overwhelms pitch control.
    check(clearance::check(ac).empty(),"Front-wing aircraft clearance");
    solar::PlaneFlight forward(ac);
    forward.launch();
    forward.advance(20s);
    std::cout << "Forward panel outcome " << int(forward.phase) << " strike " << int(forward.strike)
              << " at " << forward.seconds() << " s, " << forward.y << " m, " << forward.pitch << " deg\n";
    // Project the nose ring through the actual pose. The incidence after
    // stall changes the crash angle, so test contact and intact gear directly.
    const auto cg=forward.centers().mass;
    const auto tip=perihelion::Vec3{.5*solar::airframes[ac.airframe].length,
                                     solar::landingGears[ac.gear].height+.1-.14,0};
    const auto axis=forward.orientation.rotate({1,0,0});
    const double nose=forward.y+cg.y+forward.orientation.rotate(tip-cg).y
                      -.005*std::hypot(axis.x,axis.z);
    std::cout<<"Nose clearance "<<nose<<" m, gear load "<<forward.gearLoad<<'\n';
    check(forward.phase==solar::PlaneFlight::Phase::crashed && nose<=0 && forward.gearLoad<1. &&
          forward.strike==solar::PlaneFlight::Strike::gear && forward.y>0,
          "Forward panels should cause a nose strike");
    capture(d,@"plane-forward.png");
    saveFile([NSURL fileURLWithPath:@"Forward-wings.periplane"],d);
    ac.parts.back().station=.08;
    capture(d,@"plane-placement.png");
    capture(d,@"plane-placement-compact.png",800,540);
    const auto plane=ac;
    file=[NSURL fileURLWithPath:@"tandem.periplane"];
    saveFile(file,d);
    d.perform(Action::placeParts);
    d.perform(Action::buildCancel);
    openFile(file,d);
    check(a.airframe==plane,"Aircraft design round trip");
    check(clearance::check(plane).empty(),"Reference aircraft clearance");
    d.perform(Action::buildLaunch);
    check(a.plane.has_value(),"Aircraft rollout");
    d.perform(Action::groundLaunch);
    a.plane->advance(20s);
    check(a.plane->design==plane && a.plane->y>0,"Mounted aircraft takeoff");
    std::cout << "Aft panels at 20 s, " << a.plane->y << " m, pitch " << a.plane->pitch << " deg\n";
    capture(d,@"plane-attached.png");
    flight=[NSURL fileURLWithPath:@"tandem.perihelion"];
    saveFile(flight,d);
    openFile(flight,loaded);
    check(loaded.atlas->plane && loaded.atlas->plane->design==plane && loaded.atlas->plane->y==a.plane->y,
          "Mounted aircraft checkpoint");
    std::cout << "Part editing, mirror pair, radial symmetry, stage routing and both vehicle saves passed\n";
}

// Leave a repeatable comparison next to the screenshots. Each file opens
// directly in the hangar, so the two designs can be flown without a rebuild.
void compareJets() {
    for (int copies:{1,2}) {
        Display d;
        d.perform(Action::atlas);
        d.perform(Action::spaceCenter);
        d.perform(Action::buildPlane);
        auto& a=*d.atlas;
        a.airframe->parts.push_back({solar::PartKind::jet,0,.78,0,2.1,copies});
        saveFile([NSURL fileURLWithPath:copies==1?@"Right-jet.periplane":@"Mirrored-jets.periplane"],d);
        d.perform(Action::placeParts);
        d.perform(Action::partNext);
        d.perform(Action::partTopView);
        capture(d,copies==1?@"right-jet.png":@"mirrored-jets.png");
        d.perform(Action::placeParts);
        d.perform(Action::buildLaunch);
        check(a.plane.has_value(),"Jet comparison failed clearance");
        d.perform(Action::groundLaunch);
        a.plane->advance(24s);
        check(a.plane->phase==solar::PlaneFlight::Phase::flying,"Jet comparison failed takeoff");
        if (copies==1) {
            check(a.plane->heading<-10 && a.plane->z<-100,"Jet comparison lost the asymmetric force");
            auto flight=[NSURL fileURLWithPath:@"Right-jet-24s.perihelion"];
            saveFile(flight,d);
            capture(d,@"right-jet-flight.png");
            Display loaded;
            openFile(flight,loaded);
            check(loaded.atlas->plane && loaded.atlas->plane->yawRate==a.plane->yawRate &&
                loaded.atlas->plane->moment==a.plane->moment,"Aircraft rotational state after reopening");
        } else check(std::abs(a.plane->z)<1.e-8,"Mirrored jets turned the aircraft");
    }
}

void run() {
    Display d;
    d.perform(Action::atlas);
    d.perform(Action::spaceCenter);
    check(d.atlas && d.atlas->atCenter(),"Space center did not open");
    capture(d,@"space-center.png");
    capture(d,@"space-center-compact.png",800,540);
    auto& a=*d.atlas;
    const auto world=a.time.currentTicks();
    const auto flightEye=a.chase;
    auto projected=[&](NSSize size,three::V p) {
        const auto lens=spaceport::camera(size.width,size.height,a.campus);
        const auto q=lens.project(lens.camera(p));
        return NSMakePoint(q.x,size.height-q.y);
    };
    auto checkFacility=[&](NSSize size,three::V point,Action expected) {
        const auto p=projected(size,point);
        if(d.pick(p,size)!=expected)
            std::cerr<<"Campus selection at "<<p.x<<" "<<p.y<<", expected "<<int(expected)
                     <<" got "<<int(d.pick(p,size))<<'\n';
        check(d.pick(p,size)==expected,"Campus hit test");
    };
    const NSSize size={1280,800};
    for (NSSize viewport:{size,NSMakeSize(800,540)}) {
        checkFacility(viewport,{-94,35,-31},Action::buildRocket);
        checkFacility(viewport,{86,14,39},Action::buildPlane);
        checkFacility(viewport,{51,6,-91},Action::orbitalMap);
        checkFacility(viewport,{-44,20,71},Action::missionControl);
        const auto roof=projected(viewport,{86,29,39});
        check(d.pick({roof.x,roof.y+29},viewport)==Action::buildPlane,"Aircraft roof label");
    }
    check(d.pick({1180,40},size)==Action::resetView,"Camera reset button");
    spaceport::drag(a.campus,size,333,-72,false);
    a.campusSeconds=8;
    capture(d,@"campus-orbit.png");
    checkFacility(size,{-94,35,-31},Action::buildRocket);
    spaceport::drag(a.campus,size,58,-16,true);
    const auto key=three::V{-94,11,-31};
    const auto cursor=projected(size,key);
    spaceport::zoom(a.campus,size,cursor,-.67);
    const auto target=projected(size,key);
    check(std::hypot(target.x-cursor.x,target.y-cursor.y)<.01,"Cursor-anchored campus zoom");
    capture(d,@"campus-pan.png");
    checkFacility(size,key,Action::buildRocket);
    check(spaceport::route(0).base!=spaceport::route(a.campusSeconds).base &&
          a.time.currentTicks()==world && a.chase.yaw==flightEye.yaw && a.chase.zoom==flightEye.zoom,
          "Campus changed the simulation or flight camera");
    a.campus={};
    spaceport::zoom(a.campus,size,projected(size,{51,11,-91}),-.95);
    capture(d,@"campus-tracking.png");
    checkFacility(size,{51,7,-91},Action::orbitalMap);
    a.campus={};
    spaceport::drag(a.campus,size,32,63,false);
    capture(d,@"campus-horizon.png");
    a.campus={};
    d.perform(Action::orbitalMap);
    check(!d.atlas->atCenter() && !d.atlas->lunar,"Tracking station");
    d.perform(Action::spaceCenter);
    aircraft(d);
    rocket(d);
    layouts();
    compareJets();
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
            if (argc>=7) {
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
            if (argc==11) {
                Display d;
                openFile([NSURL fileURLWithPath:@(argv[7])],d);
                check(d.atlas && d.atlas->blueprint && !d.atlas->blueprint->parts.empty(),"0.28 rocket import");
                openFile([NSURL fileURLWithPath:@(argv[8])],d);
                check(d.atlas->airframe && !d.atlas->airframe->parts.empty(),"0.28 airframe import");
                openFile([NSURL fileURLWithPath:@(argv[9])],d);
                check(d.atlas->ascent && d.atlas->ascent->paused,"0.28 rocket flight");
                openFile([NSURL fileURLWithPath:@(argv[10])],d);
                check(d.atlas->plane && d.atlas->plane->paused,"0.28 plane flight");
                std::cout << "0.28 designs and both mounted flights imported\n";
            }
        }
        catch (const std::exception& e) {
            std::cerr << "Space center check failed: " << e.what() << '\n';
            return 1;
        }
    }
    return 0;
}
