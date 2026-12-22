#include "display.hpp"
#include "catalogue.hpp"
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

static void addBodies() {
    Display d;
    const auto size=NSMakeSize(1280,800);
    auto click=[&](double x,double y) { d.perform(d.pick(NSMakePoint(x,y),size)); };
    d.playback.advance(std::chrono::milliseconds(3051));
    d.perform(Action::secondary);
    const auto before=Snapshot::encode(d.playback,d.camera);
    click(135,601);
    if (!d.insertion || d.visible().count()!=3) throw std::runtime_error("Missed Add body");
    for (int i=0;i<Insertion::count;++i) {
        const auto slider=d.pick({100.,616.-i*56},size);
        if (!isSlider(slider) || int(slider)!=int(Action::mass)+i)
            throw std::runtime_error("Placement slider hit");
        d.slide(slider,400);
        d.perform(Action::increase);
        if (d.insertion->value[i]!=Insertion::maximum[i]) throw std::runtime_error("Upper bound");
        d.slide(slider,10);
        d.perform(Action::decrease);
        if (d.insertion->value[i]!=Insertion::minimum[i]) throw std::runtime_error("Lower bound");
    }
    d.perform(Action::previousField);
    d.perform(Action::increase);
    if (d.insertion->value[Insertion::speed]!=1) throw std::runtime_error("Keyboard placement");
    click(85,326);
    if (d.preview || d.insertion || before!=Snapshot::encode(d.playback,d.camera))
        throw std::runtime_error("Cancel changed session");
    d.perform(Action::reset);
    click(135,601);
    d.insertion->value[Insertion::radius]=80;
    d.insertion->value[Insertion::angle]=0;
    d.updateInsertion();
    d.perform(Action::apply);
    if (d.validInsertion || !d.preview || d.playback.count()!=2)
        throw std::runtime_error("Coincident placement accepted");
    d.perform(Action::cancel);
    click(135,601);
    capture(d,@"insertion.png",1280,800);
    capture(d,@"compact.png",800,540);
    click(195,326);
    if (d.preview || d.playback.count()!=3 || d.playback.paused() || d.playback.latest())
        throw std::runtime_error("Add and run");
    auto body=d.projection(size).project(d.playback.positions().back());
    click(body.x,body.y);
    if (d.camera.target!=3) throw std::runtime_error("Pick third body");
    d.perform(Action::fit);
    d.playback.advance(std::chrono::seconds(11));
    click(100,557);
    if (!d.vectors) throw std::runtime_error("Gravity switch");
    capture(d,@"gravity.png",1280,800);
    d.perform(Action::secondary);
    capture(d,@"pulls.png",1280,800);
    d.perform(Action::fit);
    for (int i=4; i<=maxBodies; ++i) {
        d.perform(Action::add);
        d.perform(Action::apply);
        if (d.playback.count()!=i || d.playback.current()) throw std::runtime_error("Repeated add");
        d.playback.advance(std::chrono::seconds(i==4 ? 13 : 1));
        if (i==4) {
            capture(d,@"nbody.png",1280,800);
            auto url=[NSURL fileURLWithPath:@"multibody.perihelion"];
            saveFile(url,d.playback,d.camera);
            const auto opened=openFile(url);
            if (opened.playback.simulation().bodies()!=d.playback.simulation().bodies())
                throw std::runtime_error("Mac save with added bodies");
        }
    }
    d.perform(Action::add);
    if (d.preview) throw std::runtime_error("Exceeded editor limit");
    d.perform(Action::reset);
    capture(d,@"nine.png",1280,800);
    d.perform(follow(9));
    if (d.playback.count()!=9 || d.playback.current() || d.camera.target!=9)
        throw std::runtime_error("Nine-body restart or focus");
    d.perform(Action::edit);
    d.perform(Action::apply);
    if (d.playback.count()!=2 || d.camera.target!=0) throw std::runtime_error("Return to binary");
    std::cout << "Add, adjust, cancel, apply, follow, save, restart and return to binary passed\n";
}

static void solarAtlas() {
    Display d;
    const auto size=NSMakeSize(1280,800);
    auto click=[&](double x,double y) { d.perform(d.pick(NSMakePoint(x,y),size)); };
    d.perform(Action::add);
    d.perform(Action::apply);
    d.playback.advance(std::chrono::milliseconds(12777));
    d.perform(Action::third);
    d.perform(Action::rewind);
    const auto saved=Snapshot::encode(d.playback,d.camera);
    const auto original=solar::initialState();
    click(135,515);
    if (!d.atlas || !d.atlas->inner || d.atlas->selected!=3)
        throw std::runtime_error("Solar System button");
    capture(d,@"solar.png",1280,800);
    capture(d,@"solar-compact.png",800,540);
    for (int i=0;i<5;++i) {
        const auto p=d.projection(size).project(original[i].position);
        click(p.x,p.y);
        if (d.atlas->selected!=i) throw std::runtime_error("Selecting an inner body on map");
    }
    auto& t=d.atlas->time;
    t.advance(std::chrono::seconds(2));
    if (t.days()!=16 || d.atlas->bodies()==original ||
        ![d.atlas->description() containsString:@"17 Jan 2000"]) throw std::runtime_error("Solar clock");
    const auto current=d.atlas->bodies();
    const auto p=d.projection(size).project(current[2].position);
    click(p.x,p.y);
    if (d.atlas->selected!=2) throw std::runtime_error("Moving marker hit test");
    const auto eye=d.projection(size).eye;
    click(140,90);
    click(195,624);
    if (!d.atlas->relativeToSun || d.projection(size).eye!=eye)
        throw std::runtime_error("Changing origin moved the map");
    capture(d,@"solar-vectors.png",800,540);
    click(140,90);
    click(412,737);
    if (d.atlas->inner) throw std::runtime_error("Full view");
    for (int i=0;i<9;++i) {
        click(120,635-i*38);
        if (d.atlas->selected!=i) throw std::runtime_error("Catalogue hit test");
    }
    capture(d,@"outer.png",1280,800);
    d.activeCamera().orbit(19,24);
    d.activeCamera().zoom(.2);
    d.perform(Action::fit);
    click(978,62);
    if (t.rate()!=16) throw std::runtime_error("Faster");
    click(784,62);
    click(607,62);
    t.advance(std::chrono::milliseconds(500));
    if (t.rate()!=8 || !t.reversing() || t.days()!=12) throw std::runtime_error("Reverse");
    capture(d,@"solar-rewind.png",1280,800);
    if (d.pick({769,106},size)!=Action::scrub) throw std::runtime_error("Missing solar scrubber");
    d.scrub(769,size);
    if (t.days()!=8 || !t.paused()) throw std::runtime_error("Solar scrub");
    click(657,62);
    t.advance(std::chrono::seconds(1));
    if (d.atlas->bodies()!=current) throw std::runtime_error("Solar resumed");
    click(657,62);
    d.perform(Action::add);
    if (d.preview || d.atlas->selected!=8) throw std::runtime_error("Edited the catalogue");
    click(320,738);
    d.perform(Action::ssb);
    if (!d.atlas->inner || d.atlas->relativeToSun) throw std::runtime_error("Inner or SSB");
    d.perform(follow(7));
    if (d.atlas->inner || d.atlas->selected!=6) throw std::runtime_error("Outer selection");
    click(130,46);
    if (d.atlas || saved!=Snapshot::encode(d.playback,d.camera) || !d.playback.reversing() ||
        solar::initialState()!=original) throw std::runtime_error("Reference changed run");
    d.perform(Action::atlas);
    if (!d.atlas->time.paused() || d.atlas->bodies()!=current) throw std::runtime_error("Lost solar run");
    d.perform(Action::reset);
    if (d.atlas->bodies()!=original || d.atlas->time.paused()) throw std::runtime_error("Solar restart");
    d.atlas->time.advance(std::chrono::milliseconds(7375));
    if (![d.atlas->description() containsString:@"29 Feb 2000"]) throw std::runtime_error("Leap day");
    std::cout << "Solar clock, rewind, controls, origins, selection and sandbox isolation passed\n";
}

int main(int argc, char** argv) {
    @autoreleasepool {
        if (argc>1) {
            if (std::string_view(argv[1])=="edit") editOrbit();
            else if (std::string_view(argv[1])=="add") addBodies();
            else if (std::string_view(argv[1])=="atlas") solarAtlas();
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
