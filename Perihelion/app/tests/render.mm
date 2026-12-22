#include "display.hpp"

#include <iostream>
#include <stdexcept>

using namespace viewer;

static void checkControls() {
    Display d;
    NSSize size = NSMakeSize(1280,800);
    auto click = [&](double x, double y) {
        d.perform(d.pick(NSMakePoint(x,y),size));
    };
    click(550,49);
    if (!d.playback.paused()) throw std::runtime_error("Missed pause button");
    const auto position = d.playback.positions();
    const auto original = d.projection(size).project(position[1]);
    d.camera.orbit(140,90);
    auto moved = d.projection(size).project(position[1]);
    if (std::hypot(moved.x-original.x,moved.y-original.y)<50)
        throw std::runtime_error("Camera did not orbit");
    click(moved.x,moved.y);
    auto focused = d.projection(size).project(position[1]);
    if (d.camera.target!=2 || std::hypot(focused.x-640,focused.y-400)>1e-6)
        throw std::runtime_error("Selection failed");
    click(1231,187);
    if (d.camera.distance>=4.4e7) throw std::runtime_error("Missed zoom button");
    click(1231,105);
    if (d.camera.distance!=Camera{}.distance || d.camera.target!=0)
        throw std::runtime_error("Missed restore button");
    if (d.playback.positions()!=position) throw std::runtime_error("Input changed physics");
}

// Exercise the same drawing path without starting a window or a timer.
static void capture(Display& display, NSString* name, int width, int height) {
    auto bitmap = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:width
        pixelsHigh:height bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
        colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
    [NSGraphicsContext saveGraphicsState];
    NSGraphicsContext.currentContext = [NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
    const auto before = display.playback.simulation().bodies();
    display.draw(NSMakeSize(width,height));
    [NSGraphicsContext restoreGraphicsState];
    if (display.playback.simulation().bodies() != before) throw std::runtime_error("Draw mutated state");
    auto data = [bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
    if (![data writeToFile:name atomically:YES]) throw std::runtime_error("PNG export failed");
}

int main() {
    @autoreleasepool {
        checkControls();
        Display d;
        d.playback.advance(std::chrono::milliseconds(970));
        capture(d,@"binary.png",1280,800);
        d.perform(Action::secondary);
        d.camera.orbit(-82,60);
        d.perform(Action::play);
        capture(d,@"follow.png",1000,700);
        d.perform(Action::fit);
        d.camera.elevation = 0;
        d.camera.roll = 0;
        capture(d,@"edge.png",800,540);
        d.perform(Action::help);
        capture(d,@"help.png",800,540);
        std::cout << "Rendered orbit, follow, edge-on and help views\n";
    }
}
