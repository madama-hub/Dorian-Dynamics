#include "tracking.hpp"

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
