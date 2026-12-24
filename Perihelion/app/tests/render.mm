#include "display.hpp"
#include "lunar.hpp"
#include "landscape.hpp"
#include "mission.hpp"
#include "world.hpp"
#include "catalogue.hpp"
#include "snapshot_file.hpp"

#include <iostream>
#include <stdexcept>
#include <thread>
#include <numbers>
#include <sys/resource.h>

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
    Display source;
    auto& p=source.playback;
    auto& c=source.camera;
    c.focus(1);
    p.advance(std::chrono::milliseconds(65123));
    NSURL* url = [NSURL fileURLWithPath:@"roundtrip.perihelion"];
    saveFile(url,source);
    Display session;
    openFile(url,session,true);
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
    const auto solarBefore = display.atlas ? display.atlas->bodies() : perihelion::Bodies{};
    display.draw(NSMakeSize(width,height));
    if (display.atlas && display.atlas->bodies()!=solarBefore)
        throw std::runtime_error("Draw mutated solar state");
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
            saveFile(url,d);
            Display opened;
            openFile(url,opened,true);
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

// Timed separately from CTest. One minute of paced playback, offscreen at 1x.
// Include stepping, projection, stars, shading, text and UI, exclude PNG export.
static void mapBenchmark(bool craft) {
    using namespace std::chrono;
    Display d;
    d.perform(Action::atlas);
    auto& a=*d.atlas;
    if (craft) {
        d.perform(Action::spacecraft);
        d.perform(Action::launchCraft);
    }
    const auto home=a.camera;
    const int frames=craft ? 240 : 3600;
    auto bitmap = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:1920
        pixelsHigh:1080 bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
        colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
    [NSGraphicsContext saveGraphicsState];
    NSGraphicsContext.currentContext = [NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
    d.draw({1920,1080}); // warm caches
    std::vector<double> cost;
    cost.reserve(frames);
    const auto start=steady_clock::now();
    for (long long k=0;k<frames;++k) {
        const auto instant=[](long long frame) { return nanoseconds(1'000'000'000LL*frame/60); };
        if (!craft) std::this_thread::sleep_until(start+instant(k));
        const auto tick=steady_clock::now();
        @autoreleasepool {
            const double angle=craft ? 0 : 2*std::numbers::pi*k/frames;
            a.camera.azimuth=home.azimuth+angle;
            a.camera.elevation=home.elevation+.29*std::sin(2*angle);
            a.camera.distance=home.distance*(1+.12*std::sin(3*angle));
            a.time.advance(instant(k+1)-instant(k));
            d.draw({1920,1080});
        }
        cost.push_back(duration<double,std::milli>(steady_clock::now()-tick).count());
    }
    if (!craft) std::this_thread::sleep_until(start+seconds(60));
    const auto elapsed=duration<double>(steady_clock::now()-start).count();
    [NSGraphicsContext restoreGraphicsState];
    std::sort(cost.begin(),cost.end());
    rusage usage{};
    getrusage(RUSAGE_SELF,&usage);
    std::cout << "1920x1080 offscreen, " << frames << " frames in " << elapsed << " s, "
              << a.time.days() << " days, " << a.time.days()/elapsed << " d/s, p50 "
              << cost[frames/2-1] << " ms, p95 " << cost[frames*95/100-1] << " ms, max "
              << cost.back() << " ms, peak RSS " << usage.ru_maxrss/1048576. << " MiB\n";
}

static void lunarAtlas() {
    using namespace std::chrono;
    using namespace lunarView;
    Display d;
    d.perform(Action::atlas);
    auto& a=*d.atlas;
    auto& t=a.time;
    const auto size=NSMakeSize(1280,800);
    if (!a.lunar || t.rate()!=2 || a.selected!=moon || a.bodies().size()!=10 ||
        solar::initial[moon].id!=301 || solar::initial[earth].id!=399)
        throw std::runtime_error("Initial lunar view");
    auto verify=[&] {
        const auto& b=a.bodies();
        const auto view=d.projection(size);
        const auto p=view.project(lunarView::center(b).position);
        if (std::hypot(p.x-view.cx,p.y-view.cy)>.001)
            throw std::runtime_error("Camera lost moving barycenter");
        for (auto i: {earth,moon}) {
            const auto body=view.project(b[i].position);
            const auto hit=d.pick({body.x,body.y},size);
            if (hit!=(i==earth?Action::fourth:Action::moon))
                throw std::runtime_error("Selecting a lunar view marker");
            d.perform(hit);
            if (a.selected!=i || !a.lunar) throw std::runtime_error("Lost lunar frame");
        }
    };
    verify();
    capture(d,@"lunar-start.png",1280,800);
    const auto initial=a.bodies();
    const auto first=initial[moon].position-initial[earth].position;
    const auto annual=lunarView::center(initial).position-initial[0].position;
    t.advance(milliseconds(3500));
    verify();
    const auto week=a.bodies();
    auto q=week[moon].position-week[earth].position;
    auto r=lunarView::center(week).position-week[0].position;
    if (t.days()!=7 || std::abs(dot(unit(q),unit(first)))>.3 ||
        norm(unit(r)-unit(annual))<.10 || norm(q)<3.5e8 || norm(q)>4.1e8)
        throw std::runtime_error("Both orbits should move in seven days");
    capture(d,@"lunar.png",1280,800);
    capture(d,@"lunar-compact.png",800,540);
    d.perform(Action::vectors);
    d.perform(d.pick({211,624},size));
    if (!a.details || !a.relativeToEarth || ![a.description() containsString:@"Earth origin"])
        throw std::runtime_error("Geocentric readout");
    capture(d,@"lunar-vectors.png",800,540);
    d.perform(Action::vectors);
    d.activeCamera().orbit(-191,44);
    d.activeCamera().zoom(.1);
    capture(d,@"lunar-camera.png",1280,800);
    d.perform(Action::fit);
    d.perform(follow(5));
    if (a.lunar || !a.inner || a.selected!=4 || a.relativeToEarth)
        throw std::runtime_error("Selecting Mars from lunar view");
    d.perform(Action::full);
    d.perform(d.pick({415,495},NSMakeSize(800,540)));
    if (!a.lunar || a.bodies()!=week || t.rate()!=2 || t.days()!=7)
        throw std::runtime_error("Scale changed the simulation");
    for (int day=8;day<=32;++day) { t.advance(milliseconds(500)); verify(); }
    d.perform(Action::rewind);
    t.advance(milliseconds(12500));
    if (a.bodies()!=week || !t.reversing()) throw std::runtime_error("Lunar replay");
    d.perform(Action::forward);
    d.perform(Action::faster);
    t.advance(milliseconds(1250));
    if (t.days()!=12 || t.rate()!=4) throw std::runtime_error("Lunar speed");
    d.perform(Action::reset);
    if (a.bodies()!=initial || t.rate()!=2) throw std::runtime_error("Lunar restart");
    std::cout << "Both orbital scales, tracking, vectors, picking and rewind passed\n";
}

static void lunarGeometry() {
    using namespace lunarView;
    Display d;
    const auto size=NSMakeSize(1280,800);
    d.perform(Action::atlas);
    auto& a=*d.atlas;
    auto projected=[&]{ return layout(a,a.projection(size),size); };
    const auto original=a.bodies();
    d.perform(d.pick({200,size.height-45},size)); // Bodies reveals the lunar presets.
    if (!a.mapPanel || d.pick({size.width-63,size.height-90},size)!=Action::lookSun)
        throw std::runtime_error("Missing Face Sun control");
    d.perform(d.pick({size.width-63,size.height-90},size));
    auto sun=projected().sun;
    if (!a.sunFacing || sun.depth<1e11 || sun.x<310 || sun.x>size.width-34 ||
        sun.y<185 || sun.y>size.height-127) throw std::runtime_error("Missing distant Sun");
    capture(d,@"sunward.png",1280,800);
    capture(d,@"sunward-compact.png",800,540);
    for (int i=0;i<52;++i) {
        a.time.advance(std::chrono::milliseconds(3500));
        sun=projected().sun;
        if (sun.depth<1e11 || sun.x<310 || sun.x>size.width-34 || sun.y<185 || sun.y>size.height-127)
            throw std::runtime_error("Sun left tracked view");
    }
    a.time.seek(0);
    if (d.pick({size.width-153,size.height-90},size)!=Action::edgeOn)
        throw std::runtime_error("Missing Edge on control");
    d.perform(d.pick({size.width-153,size.height-90},size));
    d.perform(Action::panel);
    auto back=projected();
    if (!back.behind || back.earthOpacity>.5 || std::hypot(back.a.x-back.m.x,back.a.y-back.m.y)>.001 ||
        d.pick({back.m.x,back.m.y},size)!=Action::moon)
        throw std::runtime_error("Occluded Moon should remain visible and selectable");
    capture(d,@"behind-earth.png",1280,800);
    capture(d,@"behind-compact.png",800,540);
    const auto aligned=a.camera;
    for (int i=-50;i<=50;++i) {
        a.camera.azimuth=aligned.azimuth+i*.008;
        const auto l=projected();
        if (std::abs(NSMidX(l.moonLabel)-l.m.x)>.001 ||
            std::abs((l.m.y-NSMidY(l.moonLabel))-(back.m.y-NSMidY(back.moonLabel)))>.001 ||
            NSIntersectsRect(l.moonLabel,l.earthLabel) ||
            d.pick({NSMidX(l.moonLabel),NSMidY(l.moonLabel)},size)!=Action::moon)
            throw std::runtime_error("Label detached or overlapped");
        if (i==15) capture(d,@"partial.png",1280,800);
        if (i==50 && l.earthOpacity!=1) throw std::runtime_error("Earth stayed transparent");
    }
    a.camera=aligned;
    a.camera.azimuth+=std::numbers::pi;
    a.camera.elevation*=-1;
    auto front=projected();
    if (front.m.depth>=front.a.depth || front.behind || front.earthOpacity!=1 ||
        std::hypot(front.a.x-front.m.x,front.a.y-front.m.y)>.001 || a.bodies()!=original)
        throw std::runtime_error("Foreground Moon changed Earth opacity or physics");
    capture(d,@"in-front.png",1280,800);
    std::cout << "Sun tracking, label placement and both overlap directions passed\n";
}

static void solarFiles() {
    Display d;
    const auto size=NSMakeSize(1280,800);
    d.perform(Action::atlas);
    d.perform(Action::lookSun);
    // Files live in the Mac File menu. Drive the visible Orbits toggle
    // and Earth origin selector, then exercise the menu's file operations.
    d.perform(d.pick({200,size.height-45},size));
    d.perform(d.pick({84,size.height-90},size));
    const auto earth=d.pick({215,size.height-178},size);
    const auto guides=d.pick({size.width-146,size.height-45},size);
    if (earth!=Action::earthOrigin || guides!=Action::trails)
        throw std::runtime_error("Solar toolbar hit test");
    d.perform(earth);
    d.perform(guides);
    d.atlas->time.advance(std::chrono::milliseconds(11857));
    const auto end=d.atlas->bodies();
    d.perform(Action::rewind);
    d.atlas->time.advance(std::chrono::milliseconds(4723));
    const auto saved=d.atlas->encode();
    auto url=[NSURL fileURLWithPath:@"solar-file.perihelion"];
    saveFile(url,d);
    Display opened;
    opened.perform(Action::atlas);
    const auto sandbox=Snapshot::encode(opened.playback,opened.camera);
    openFile(url,opened);
    if (!opened.atlas || !opened.atlas->time.paused() || opened.atlas->encode()!=saved ||
        !opened.atlas->relativeToEarth || !opened.atlas->sunFacing || opened.atlas->guides)
        throw std::runtime_error("Incorrect loaded map");
    auto broken=[NSURL fileURLWithPath:@"broken-solar.perihelion"];
    if (![[NSData dataWithBytes:saved.data() length:saved.size()-17] writeToURL:broken atomically:YES])
        throw std::runtime_error("Corruption fixture");
    bool rejected=false;
    try { openFile(broken,opened); } catch (const std::invalid_argument&) { rejected=true; }
    if (!rejected || !opened.atlas || saved!=opened.atlas->encode())
        throw std::runtime_error("Damaged save replaced active world");
    opened.perform(Action::rewind);
    opened.atlas->time.advance(std::chrono::seconds(2));
    opened.perform(Action::latest);
    if (opened.atlas->bodies()!=end) throw std::runtime_error("Lost later history");
    opened.perform(Action::atlas);
    if (Snapshot::encode(opened.playback,opened.camera)!=sandbox)
        throw std::runtime_error("Solar load affected sandbox");
    auto old=[NSURL fileURLWithPath:@"sandbox-control.perihelion"];
    saveFile(old,opened);
    openFile(url,opened);
    rejected=false;
    try { openFile(old,opened); } catch (const std::invalid_argument&) { rejected=true; }
    if (!rejected || !opened.atlas || opened.atlas->encode()!=saved)
        throw std::runtime_error("Historical study opened in spaceflight mode");
    openFile(old,opened,true);
    if (opened.atlas || !opened.parkedAtlas || opened.parkedAtlas->encode()!=saved)
        throw std::runtime_error("Mixed session loading");
    std::cout << "Atomic file round trip, detached worlds and failed load recovery passed\n";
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
    if (!d.atlas || !d.atlas->lunar) throw std::runtime_error("Solar System button");
    d.perform(Action::inner);
    d.perform(Action::reset);
    if (!d.atlas->inner || d.atlas->selected!=3)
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
    click(201,755);
    click(80,710);
    click(195,624);
    if (!d.atlas->relativeToSun || d.projection(size).eye!=eye)
        throw std::runtime_error("Changing origin moved the map");
    capture(d,@"solar-vectors.png",800,540);
    click(80,710);
    click(1050,755);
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
    click(975,755);
    d.perform(Action::ssb);
    if (!d.atlas->inner || d.atlas->relativeToSun) throw std::runtime_error("Inner or SSB");
    d.perform(follow(7));
    if (d.atlas->inner || d.atlas->selected!=6) throw std::runtime_error("Outer selection");
    click(130,46);
    if (!d.atlas || !d.atlas->atCenter() || saved!=Snapshot::encode(d.playback,d.camera) || !d.playback.reversing() ||
        solar::initialState()!=original) throw std::runtime_error("Reference changed run");
    d.perform(Action::inner);
    if (!d.atlas->time.paused() || d.atlas->bodies()!=current) throw std::runtime_error("Lost solar run");
    d.perform(Action::reset);
    if (d.atlas->bodies()!=original || d.atlas->time.paused()) throw std::runtime_error("Solar restart");
    d.atlas->time.advance(std::chrono::milliseconds(7375));
    if (![d.atlas->description() containsString:@"29 Feb 2000"]) throw std::runtime_error("Leap day");
    std::cout << "Solar clock, rewind, controls, origins, selection and sandbox isolation passed\n";
}

static void spacecraftMap() {
    Display d;
    d.perform(Action::atlas);
    auto& a=*d.atlas;
    const auto size=NSMakeSize(1280,800);
    auto click=[&](double x,double y) { d.perform(d.pick(NSMakePoint(x,y),size)); };
    a.time.advance(std::chrono::seconds(1));
    const auto before=a.encode();
    if (d.pick({201,42},NSMakeSize(800,540))!=Action::spacecraft)
        throw std::runtime_error("Compact spacecraft button missing");
    click(201,42);
    if (!a.draft || a.time.run().flight()) throw std::runtime_error("Preview mutated the world");
    capture(d,@"orbit-preview.png",1280,800);
    capture(d,@"orbit-preview-compact.png",800,540);
    d.slide(d.pick({130,536},size),234);
    d.slide(d.pick({145,456},size),57);
    if (a.draft->altitudeKm!=36000 || a.draft->inclinationTenths!=0)
        throw std::runtime_error("Insertion slider limits");
    click(145,619);
    if (a.draft->altitudeKm!=800 || a.draft->inclinationTenths!=900)
        throw std::runtime_error("Polar preset");
    click(215,619);
    if (a.draft->altitudeKm!=35786 || a.draft->inclinationTenths!=0)
        throw std::runtime_error("High preset");
    capture(d,@"orbit-high.png",1280,800);
    d.activeCamera().orbit(200,40);
    click(994,61);
    if (a.draft || before!=a.encode() || a.time.paused()) throw std::runtime_error("Cancel changed solar run");

    d.perform(Action::spacecraft);
    click(239,566);
    click(239,486);
    if (a.draft->altitudeKm!=410 || a.draft->inclinationTenths!=526)
        throw std::runtime_error("Orbit increment controls");
    click(71,620);
    click(1154,60);
    if (a.draft || !a.craftView || !a.time.run().inFlight() || a.time.rate()!=1./512)
        throw std::runtime_error("Place in orbit");
    a.time.advance(std::chrono::milliseconds(5570));
    d.perform(Action::play);
    const auto saved=a.encode();
    capture(d,@"spacecraft.png",1280,800);
    capture(d,@"spacecraft-compact.png",800,540);
    if (saved!=a.encode()) throw std::runtime_error("Draw mutated probe");
    NSURL* url=[NSURL fileURLWithPath:@"First-orbit.perihelion"];
    saveFile(url,d);
    Display other;
    openFile(url,other);
    if (!other.atlas || !other.atlas->craftView || !other.atlas->time.paused() || other.atlas->encode()!=saved)
        throw std::runtime_error("Could not resume flight");
    other.perform(Action::insertionTime);
    other.activeCamera().azimuth=-std::numbers::pi/2;
    other.activeCamera().elevation=0;
    capture(other,@"spacecraft-far.png",1280,800);
    d.perform(Action::lunar);
    if (a.craftView || !a.lunar || !a.time.run().inFlight()) throw std::runtime_error("Moon during flight");
    click(201,42);
    const auto tracked=a.encode();
    click(80,90);
    if (!a.draft) throw std::runtime_error("Edit flight");
    d.perform(Action::cancel);
    if (a.encode()!=tracked) throw std::runtime_error("Cancel replaced flight");
    d.scrub(390,size);
    if (a.time.run().inFlight()) throw std::runtime_error("Probe appeared before placement");
    capture(d,@"spacecraft-pending.png",1280,800);
    click(201,90);
    if (!a.time.run().inFlight() || !a.time.paused() || a.time.run().flight()->state!=a.settings().insert())
        throw std::runtime_error("Return to insertion");
    d.perform(Action::latest);
    if (tracked!=a.encode()) throw std::runtime_error("Lost future flight");
    d.perform(Action::planCraft);
    d.perform(Action::polarOrbit);
    d.perform(Action::launchCraft);
    if (a.settings().inclinationTenths!=900) throw std::runtime_error("Apply with Return");
    if (!a.mapPanel) click(201,755);
    if (!a.mapPanel || d.pick({201,399},size)!=Action::removeCraft) throw std::runtime_error("Missing Remove in Info");
    click(201,399);
    if (a.time.run().flight() || !a.lunar || a.craftView) throw std::runtime_error("Remove probe");
    std::cout << "Orbit preview, placement, flight controls and Mac file replay passed\n";
}

// One connected flight. Keep disk snapshot verification separate.
// One uninterrupted default flight, including an insertion that falls
// inside a display frame. The sampler measures offscreen frames, not FPS.
static void continuousFlight() {
    using namespace std::chrono;
    Display d;
    d.perform(Action::orbitMission);
    auto& a=*d.atlas;
    if (!a.ascent) throw std::runtime_error("No pad");
    d.perform(Action::groundLaunch);
    const int density=std::getenv("PERIHELION_RETINA")?2:1;
    auto bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:1280*density
        pixelsHigh:800*density bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
        colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
    [NSGraphicsContext saveGraphicsState];
    NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
    CGContextScaleCTM(NSGraphicsContext.currentContext.CGContext,density,density);
    std::vector<double> cost;
    for (int i=0;i<34;++i) {
        @autoreleasepool {
            const auto start=steady_clock::now();
            missionView::advance(a,milliseconds(250));
            d.draw({1280,800});
            if (i>=2) cost.push_back(duration<double,std::milli>(steady_clock::now()-start).count());
        }
    }
    [NSGraphicsContext restoreGraphicsState];
    std::sort(cost.begin(),cost.end());
    std::cout << (landscape::accelerated()?"Metal":"CPU") << " " << 1280*density << "x" << 800*density << ", 32 moving ascent frames, median "
              << (cost[15]+cost[16])*.5 << " ms, p95 " << cost[30] << " ms\n";
    d.perform(Action::hide);
    missionView::advance(a,seconds(15));
    capture(d,@"flight-clean.png",1280,800);
    d.perform(Action::hide);
    missionView::advance(a,seconds(260)); // 34 + 60 + 1040 = 1134 s
    if (!a.orbital || a.ascent || std::abs(a.orbital->seconds()-1134)>1e-6)
        throw std::runtime_error("Lost time at the coast boundary");
    const auto inserted=a.orbital->time.displayCraft();
    std::cout << "T+" << a.orbital->seconds() << " s, " << (norm(inserted.position)-solar::earthRadius)/1000 << " km\n";
    d.perform(Action::faster);
    missionView::advance(a,seconds(350));
    capture(d,@"coast.png",1280,800);
    // Keep an inspectable, directly reopenable frame of the same orbit.
    const auto atCoast=a.orbital->time.displayCraft();
    saveFile([NSURL fileURLWithPath:@"Low-Earth-orbit.perihelion"],d);
    d.perform(Action::hide);
    capture(d,@"orbit-clean.png",1600,960);
    d.perform(Action::hide);
    if (a.orbital->time.displayCraft()!=atCoast)
        throw std::runtime_error("Drawing the atmosphere changed the orbit");
    d.perform(Action::returnMission);
    if (!a.entry || !a.entry->valid) throw std::runtime_error("Default return unavailable");
    d.perform(Action::groundLaunch);
    bool opening=false,hot=false;
    for (int i=0;i<400 && !a.entry->done();++i) {
        missionView::advance(a,seconds(1));
        if (a.entry->heatRate>350000 && !hot) {
            hot=true;
            capture(d,@"heating.png",1280,800);
        }
        if (a.entry->canopyFraction()>.96) opening=true;
    }
    const auto& e=*a.entry;
    const auto normal=(1/norm(e.state.position))*e.state.position;
    const double surface=world::height(3,solar::earth::rotate(normal,-(e.epoch+e.seconds())));
    if (!hot || !opening || !e.success() || std::abs(e.altitude()-surface)>.01)
        throw std::runtime_error("Heat / canopy / terrain contact");
    std::cout << "No map switch, touchdown terrain " << surface << " m, speed "
              << e.speed() << " m/s, peak flux " << e.peakHeatRate*.001 << " kW/m^2\n";
    d.perform(Action::groundLaunch);
    if (a.mission() || a.time.run().flight()) throw std::runtime_error("Live flight cleanup");
}

static void flightControls() {
    using namespace std::chrono;
    Display d;
    d.perform(Action::atlas);
    auto& a=*d.atlas;
    auto click=[&](double x,double y) { d.perform(d.pick({x,y},{1280,800})); };
    click(201,755);
    click(331,710);
    if (!a.blueprint) throw std::runtime_error("Missing builder");
    capture(d,@"builder.png",1280,800);
    std::cout << "Renderer " << (landscape::accelerated()?"Metal":"CPU") << '\n';
    d.perform(Action::autoStage);
    d.perform(Action::addStage);
    d.perform(Action::engine3);
    d.perform(Action::tank3);
    d.perform(Action::moveStageUp);
    a.chase.rotate(-151,36);
    capture(d,@"builder-compact.png",800,520);
    click(1170,45);
    if (!a.ascent || a.ascent->design.stages.size()!=3 || a.ascent->design.automatic ||
        a.ascent->design.stages.back()!=solar::Stage{2,1,2,1})
        throw std::runtime_error("Editor to pad");
    d.perform(Action::groundLaunch);
    a.ascent->advance(milliseconds(1050));
    capture(d,@"liftoff.png",1280,800);
    d.perform(Action::separate);
    if (a.ascent->stage()!=2) throw std::runtime_error("Manual separation");
    d.perform(Action::reset);
    d.perform(Action::buildRocket);
    d.perform(Action::defaultRocket);
    d.perform(Action::buildLaunch);
    d.perform(Action::exitGround);
    d.perform(Action::surfaceView);
    if (!a.exploring) throw std::runtime_error("Missing surface");
    capture(d,@"solid.png",1000,660);
    d.perform(Action::exitGround);
    if (!a.mapPanel) click(201,755);
    click(530,710);
    if (!a.ground) throw std::runtime_error("Missing launch site");
    capture(d,@"range.png",1280,800);
    d.perform(Action::groundLaunch);
    a.ground->advance(seconds(60));
    if (!a.ground->success()) throw std::runtime_error("Guided hop missed the pad");
    std::cout << "Hop " << a.ground->peak << " m, x " << a.ground->x << " m, vertical "
              << a.ground->vy << " m/s, duration " << a.ground->seconds() << " s\n";
    click(1020,753);
    if (!a.ascent) throw std::runtime_error("Missing orbit option");
    capture(d,@"ascent.png",1280,800);
    for (int i=0;i<18;++i) d.perform(Action::bankRight);
    d.perform(Action::groundLaunch);
    // Reach orbit through the same automatic transition that the native
    // display clock uses. Inspect both sides of the launch-plane rotation.
    auto reference=*a.ascent;
    reference.advance(seconds(300));
    missionView::advance(a,seconds(15));
    capture(d,@"climb.png",1280,800);
    missionView::advance(a,seconds(23));
    capture(d,@"separation.png",1280,800);
    missionView::advance(a,duration_cast<nanoseconds>(duration<double>((reference.seconds()-152)/4)));
    if (!reference.success() || !a.orbital || a.ascent || a.time.run().flight())
        throw std::runtime_error("Automatic insertion or parked timeline");
    const auto handoff=a.orbital->time.displayCraft();
    const auto fixed=solar::earth::fixed(handoff,a.orbital->time.flightSeconds());
    if (a.orbital->time.run().flight()->orbit.inclinationTenths!=900 ||
        norm(fixed.position-Vec3{reference.state.position.x,-reference.state.position.z,reference.state.position.y})>1e-6 ||
        norm(fixed.velocity-Vec3{reference.state.velocity.x,-reference.state.velocity.z,reference.state.velocity.y})>1e-9)
        throw std::runtime_error("Polar launch handoff");
    std::cout << "Insertion " << reference.altitude()/1000 << " km, " << reference.speed()
              << " m/s after " << reference.seconds() << " s\n";
    capture(d,@"insertion.png",1280,800);
    const auto t=a.orbital->time.flightSeconds();
    missionView::advance(a,milliseconds(550));
    auto moving=a.orbital->time.displayCraft();
    if (std::abs(a.orbital->time.flightSeconds()-t-2.2)>1e-7 || norm(moving.position-handoff.position)<16000)
        throw std::runtime_error("Continuous fractional coast");
    d.perform(Action::returnMission);
    if (!a.entry || a.entry->state!=moving) throw std::runtime_error("Deorbit jumped to another sample");
    d.perform(Action::groundLaunch);
    if (a.entry->phase!=solar::EntryFlight::Phase::coast || a.entry->state.position!=moving.position)
        throw std::runtime_error("Instantaneous entry burn at the current position");
    d.perform(Action::exitGround);
    if (!a.orbital || a.orbital->time.displayCraft()!=moving) throw std::runtime_error("Cancel descent");
    d.perform(Action::insertionTime);
    d.perform(Action::keepOrbit);
    if (!a.craftView || a.orbital || a.time.displayCraft()!=handoff) throw std::runtime_error("Map handoff");
    d.perform(Action::followFlight);
    if (!a.orbital || !a.orbital->vehicle) throw std::runtime_error("Return to 3D flight");
    d.perform(Action::exitGround);
    if (!a.mapPanel) click(201,755);
    click(84,439);
    if (!a.plan) throw std::runtime_error("Missing planner");
    d.perform(Action::burnLater);
    const auto expected=a.prediction.after;
    if (!a.prediction.valid || a.time.displayCraft()!=handoff) throw std::runtime_error("Preview mutation");
    std::cout << "Projected orbit " << a.prediction.perigeeKm << " to " << a.prediction.apogeeKm << " km\n";
    capture(d,@"maneuver.png",1280,800);
    click(1169,48);
    if (a.plan || a.time.displayCraft()!=expected) throw std::runtime_error("Maneuver execution");
    d.perform(Action::back);
    d.perform(Action::step);
    if (a.time.displayCraft()!=expected) throw std::runtime_error("Replay of burn");
    d.perform(Action::planBurn);
    d.perform(Action::roundApogee);
    if (!a.prediction.valid || a.plan->delaySteps<1 ||
        std::abs(a.prediction.apogeeKm-a.prediction.perigeeKm)>.001)
        throw std::runtime_error("Circularization at apogee");
    std::cout << "Second burn after " << a.plan->delaySteps*28.125 << " s at "
              << a.prediction.perigeeKm << " km, delta-v " << norm(a.prediction.deltaV) << " m/s\n";
    d.perform(Action::executeBurn);
    if (a.time.run().flight()->burns.size()!=2) throw std::runtime_error("Second burn");
    d.perform(Action::returnMission);
    if (!a.entry || !a.entry->valid) throw std::runtime_error("Return unavailable");
    d.perform(Action::groundLaunch);
    for (int i=0;i<420 && !a.entry->done();++i) {
        const auto phase=a.entry->phase;
        a.entry->advance(seconds(1));
        if (phase==solar::EntryFlight::Phase::entry && a.entry->phase==solar::EntryFlight::Phase::chute)
            capture(d,@"descent.png",1280,800);
    }
    if (std::abs(a.entry->height())>.01) throw std::runtime_error("Contact above terrain");
    capture(d,@"touchdown.png",1280,800);
    if (!a.entry->success()) throw std::runtime_error("Recovery");
    std::cout << "Recovery " << a.entry->speed() << " m/s after " << a.entry->seconds()
              << " s, peak load " << a.entry->peakLoad << " g\n";
    d.perform(Action::groundLaunch);
    if (a.entry || a.time.run().flight() || !a.lunar) throw std::runtime_error("End of flight");
}

int main(int argc, char** argv) {
    @autoreleasepool {
        if (argc>1) {
            if (std::string_view(argv[1])=="edit") editOrbit();
            else if (std::string_view(argv[1])=="add") addBodies();
            else if (std::string_view(argv[1])=="atlas") solarAtlas();
            else if (std::string_view(argv[1])=="lunar") lunarAtlas();
            else if (std::string_view(argv[1])=="lunar-benchmark") mapBenchmark(false);
            else if (std::string_view(argv[1])=="craft-benchmark") mapBenchmark(true);
            else if (std::string_view(argv[1])=="geometry") lunarGeometry();
            else if (std::string_view(argv[1])=="solar-files") solarFiles();
            else if (std::string_view(argv[1])=="craft") spacecraftMap();
            else if (std::string_view(argv[1])=="flight") flightControls();
            else if (std::string_view(argv[1])=="continuous") continuousFlight();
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
