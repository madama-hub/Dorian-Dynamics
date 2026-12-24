// Compile the actual Cocoa event routing without launching the application.
#define PERIHELION_VIEW_TEST
#include "../main.mm"
#include "flight_map.hpp"
#include "checkpoint.hpp"
#include <iostream>

namespace {
using namespace std::chrono_literals;
using A=Action;
void check(bool v,const char* why) { if (!v) throw std::runtime_error(why); }
void key(OrbitView* view,unichar c,NSEventModifierFlags mods=0) {
    auto chars=[NSString stringWithCharacters:&c length:1];
    [view keyDown:[NSEvent keyEventWithType:NSEventTypeKeyDown location:NSZeroPoint modifierFlags:mods
        timestamp:0 windowNumber:0 context:nil characters:chars charactersIgnoringModifiers:chars
        isARepeat:NO keyCode:c==27?53:0]];
}
void capture(OrbitView* view,NSString* file) {
    @autoreleasepool {
        auto size=view.bounds.size;
        auto bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:size.width
            pixelsHigh:size.height bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
            colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
        [view drawRect:view.bounds];
        [NSGraphicsContext restoreGraphicsState];
        auto data=[bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        check([data writeToFile:file atomically:YES],"PNG export failed");
    }
}
void test(bool render) {
    auto view=[[OrbitView alloc] initWithFrame:NSMakeRect(0,0,1280,800)];
    [view control:A::atlas];
    auto& d=*[view testDisplay];
    auto& a=*d.atlas;
    auto& menu=*[view testMenu];
    [view control:A::spaceCenter];
    key(view,'a');
    check(a.airframe.has_value(),"A did not open aircraft hangar");
    key(view,27); key(view,'\r');
    check(!menu.open && a.airframe,"Resume dropped design");
    if (render) capture(view,@"hangar.png");
    key(view,'\r');
    check(a.plane && !a.airframe && !a.plane->paused,"Runway rollout");
    key(view,'l',NSEventModifierFlagOption);
    key(view,' ');
    check(a.plane->phase==solar::PlaneFlight::Phase::ready,"Stage lock");
    key(view,'l',NSEventModifierFlagOption);
    key(view,' ');
    check(pauseUI::running(d),"Space did not start takeoff");
    history::advance(a,6s);
    d.notice=nil;
    if (render) capture(view,@"departure.png");
    key(view,' ');
    check(pauseUI::running(d),"Space paused flight");
    key(view,'m');
    const auto now=a.plane->steps;
    key(view,27);
    key(view,' '); key(view,'m'); key(view,'x');
    [view control:A::reset];
    [view advanceFrame:1s];
    check(menu.open && a.flightMap && a.plane->steps==now && a.plane->throttle>0,"Menu leaked input");
    key(view,27);
    check(!menu.open && a.flightMap && pauseUI::running(d),"Escape changed view");
    key(view,'m');
    [view advanceFrame:1s];
    check(a.plane->steps==now+solar::PlaneFlight::hz,"Clock after resume");
    history::advance(a,6400ms);
    const auto atCapture=a.plane->steps;
    key(view,'l');
    check(a.plane->landingGuide && a.plane->steps==atCapture && !a.plane->onWheels(),"Airborne guidance capture");
    const auto savedHop=checkpoint::encode(a);
    auto hop=checkpoint::decode(savedHop);
    check(hop.plane && hop.plane->paused && hop.plane->landingGuide,"Guidance state after loading");
    hop.perform(A::play);
    history::advance(hop,18s);
    check(hop.plane->success() && hop.plane->onRunway(),"Hop did not end on pavement");
    std::cout<<"Landing assist at T+13.4 s, stopped at T+"<<hop.plane->seconds()<<" s, "
             <<hop.plane->x-solar::runway::first<<" m from threshold.\n";
    history::seek(hop,atCapture*history::second/solar::PlaneFlight::hz-history::second);
    check(!hop.plane->landingGuide && !hop.plane->onWheels(),"Rewind before guidance capture");
    if (render) {
        auto url=[NSURL fileURLWithPath:@"Sage-Flats.perihelion"];
        Display review;
        review.atlas=hop;
        review.atlas->tape.visible=true;
        saveFile(url,review);
        Display reopened;
        openFile(url,reopened);
        auto& replay=*reopened.atlas;
        check(replay.plane && replay.tape.now==hop.tape.now && replay.tape.visible &&
              replay.tape.now<replay.tape.end,"Reopened hop lost its playhead");
        replay.perform(A::play);
        history::advance(replay,20s);
        check(replay.plane->success() && replay.tape.now==replay.tape.end,"Saved replay lost landing");
    }
    hop.perform(A::latest);
    check(hop.plane->success(),"Latest landing lost");
    history::advance(a,2600ms);
    check(a.plane->phase==solar::PlaneFlight::Phase::flying,"Aircraft failed to lift off");
    if (render) capture(view,@"airborne.png");
    [view control:A::play];
    check(menu.open && !a.plane->paused,"HUD should use same menu");
    if (render) capture(view,@"paused.png");
    [view choosePauseItem:pauseUI::controls];
    if (render) capture(view,@"controls.png");
    key(view,27);
    check(menu.open && menu.page==pauseUI::Page::home,"Back from controls");
    [view choosePauseItem:pauseUI::groups];
    menu.mask()=(1u<<pauseUI::lights)|(1u<<pauseUI::gear);
    if (render) capture(view,@"groups.png");
    key(view,27); key(view,'\r');
    const bool gear=a.plane->gearDown;
    key(view,'1');
    check(a.lights && a.plane->gearDown!=gear,"Action group did not fire");
    a.plane->paused=true;
    key(view,27); key(view,'\r');
    check(!a.plane->paused && !menu.open,"Paused flight could not resume");
    key(view,27);
    [view choosePauseItem:pauseUI::leave];
    key(view,'\r');
    check(a.plane && menu.open,"Return accidentally confirmed a destructive action");
    [view choosePauseItem:pauseUI::leave];
    const auto expected=fleet::epoch(a);
    [view choosePauseItem:pauseUI::accept];
    check(a.atCenter() && !a.plane && a.time.currentTicks()==expected,"Aircraft exit lost elapsed time");

    // Depart again with real spacecraft already on orbit. Compare the same
    // parked vessel at the instant before and after the plane is retired.
    fleet::practice(a);
    check(a.fleet.size()==3 && a.controlOpen,"Fleet setup");
    key(view,27); key(view,27);
    check(a.controlOpen,"Pause left Mission Control");
    [view control:A::fleetHome];
    a.time.sampleAt(a.time.currentTicks()+1234567);
    const auto before=a.time.currentTicks();
    [view control:A::buildPlane];
    d.notice=nil;
    [view control:A::practiceLanding];
    check(a.plane && !a.airframe && a.time.currentTicks()==before,"Approach rounded the world clock");
    history::advance(a,14s);
    if (render) capture(view,@"inbound.png");
    auto restored=checkpoint::decode(checkpoint::encode(a));
    check(restored.plane && restored.plane->landingGuide && restored.fleet.size()==3,"Fleet approach save");
    restored.perform(A::play);
    history::advance(restored,27s);
    history::advance(a,15s);
    if (render) capture(view,@"flare.png");
    history::advance(a,12s);
    check(a.plane->success(),"Guided landing missed runway");
    check(restored.plane->x==a.plane->x && restored.plane->steps==a.plane->steps &&
          fleet::epoch(restored)==fleet::epoch(a),"Resumed approach diverged");
    if (render) capture(view,@"landed.png");
    const auto stopped=fleet::epoch(a);
    const auto ship=fleet::sample(a,a.fleet.front());
    check(ship && stopped>before,"Orbital clock stopped");
    [view control:A::buildPlane];
    check(a.airframe && !a.plane && a.time.currentTicks()==stopped,"Hangar lost the landing epoch");
    [view control:A::buildCancel];
    const auto after=fleet::sample(a,a.fleet.front());
    check(a.atCenter() && a.time.currentTicks()==stopped && after && norm(ship->position-after->position)<1e-5,
          "Space Center moved parked craft");
    [view control:A::buildPlane]; [view control:A::buildLaunch];
    check(a.plane && a.time.currentTicks()==stopped,"Second flight reset world");
    std::cout<<"Runway recovered with "<<a.fleet.size()<<" orbiters at "<<stopped<<" ticks.\n";
}
}
int main(int argc,char**) {
    @autoreleasepool {
        try { test(argc>1); }
        catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
    }
}
