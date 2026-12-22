#include "display.hpp"
#include "snapshot_file.hpp"

#include <iostream>
#include <stdexcept>

using namespace viewer;

static void checkControls() {
    Display d;
    NSSize size = NSMakeSize(1280,800);
    auto click = [&](double x, double y) {
        d.perform(d.pick(NSMakePoint(x,y),size));
    };
    click(592,46);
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
    if (d.pick({1115,657},size)!=Action::save || d.pick({1200,657},size)!=Action::open ||
        d.pick({640,85},size)!=Action::scrub) throw std::runtime_error("Timeline hit test");
    click(592,46);
    click(832,46);
    d.playback.advance(std::chrono::seconds(24));
    click(544,46);
    d.playback.advance(std::chrono::seconds(4));
    if (d.playback.simulation().steps()!=5000) throw std::runtime_error("Reverse at 2x");
    click(592,46);
    if (d.playback.paused() || d.playback.reversing()) throw std::runtime_error("Play from rewind");
    d.scrub(640,size);
    if (!d.playback.paused() || d.playback.simulation().steps()!=3000)
        throw std::runtime_error("Scrub midpoint");
    click(448,85);
    if (d.playback.current()!=0) throw std::runtime_error("Start");
    click(832,85);
    if (d.playback.simulation().steps()!=6000) throw std::runtime_error("Latest");
    click(496,46);
    if (d.playback.simulation().steps()!=5999) throw std::runtime_error("Back button");
}

static void fileTest() {
    Playback p;
    Camera c;
    c.focus(1);
    p.advance(std::chrono::milliseconds(65123));
    NSURL* url = [NSURL fileURLWithPath:@"roundtrip.perihelion"];
    saveFile(url,p,c);
    auto session = openFile(url);
    if (!session.playback.paused() ||
        Snapshot::encode(session.playback,session.camera)!=Snapshot::encode(p,c))
        throw std::runtime_error("File round trip");
    std::cout << "Saved and reopened simulation, history and camera through the Mac file API\n";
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

static void editOrbit() {
    Display d;
    const auto size=NSMakeSize(1280,800);
    auto click=[&](double x,double y) { d.perform(d.pick(NSMakePoint(x,y),size)); };
    d.playback.advance(std::chrono::seconds(43));
    d.perform(Action::secondary);
    d.perform(Action::play);
    const auto before=Snapshot::encode(d.playback,d.camera);
    click(135,644);
    if (!d.preview) throw std::runtime_error("Missed edit button");
    auto e=d.pick({124,601},size), i=d.pick({124,519},size);
    if (e!=Action::eccentricity || i!=Action::inclination)
        throw std::runtime_error("Editor slider hit test");
    d.slide(e,1000);
    d.slide(i,1000);
    click(251,601);
    click(251,519);
    if (d.preview->elements()!=Elements{80,180}) throw std::runtime_error("Slider upper bounds");
    capture(d,@"retrograde.png",800,540);
    d.slide(e,-100);
    d.slide(i,-100);
    click(57,601);
    click(57,519);
    if (d.preview->elements()!=Elements{}) throw std::runtime_error("Slider lower bounds");
    d.slide(e,172);
    d.slide(i,106);
    click(251,601);
    click(57,519);
    if (d.preview->elements()!=Elements{51,29}) throw std::runtime_error("Slider rounding or nudge");
    click(85,326);
    if (d.preview || before!=Snapshot::encode(d.playback,d.camera) || !d.playback.paused())
        throw std::runtime_error("Cancel changed session");
    click(130,644);
    click(205,468);
    if (d.visible().elements()!=Elements{50,30}) throw std::runtime_error("Example preset");
    capture(d,@"editor.png",1280,800);
    click(193,326);
    if (d.preview || d.playback.current()!=0 || d.playback.latest()!=0 || d.playback.paused() ||
        d.playback.elements()!=Elements{50,30}) throw std::runtime_error("Start orbit");
    d.playback.advance(std::chrono::seconds(8));
    capture(d,@"inclined.png",1280,800);
    d.perform(Action::reset);
    if (d.playback.elements()!=Elements{50,30} || d.playback.current()!=0)
        throw std::runtime_error("Return lost elements");
    d.perform(Action::edit);
    click(90,468);
    click(195,326);
    if (d.playback.elements()!=Elements{}) throw std::runtime_error("Circle preset");
    std::cout << "Orbit preview, limits, nudge, presets, cancel, apply and restart passed\n";
}

int main(int argc, char** argv) {
    @autoreleasepool {
        if (argc>1) {
            if (std::string_view(argv[1])=="edit") editOrbit();
            else fileTest();
            return 0;
        }
        checkControls();
        Display d;
        d.playback.advance(std::chrono::milliseconds(970));
        capture(d,@"binary.png",1280,800);
        d.perform(Action::faster);
        d.perform(Action::faster);
        d.playback.advance(std::chrono::seconds(11));
        d.perform(Action::rewind);
        d.playback.advance(std::chrono::seconds(4));
        capture(d,@"rewind.png",1280,800);
        d.perform(Action::reset);
        d.playback.advance(std::chrono::milliseconds(970));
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
