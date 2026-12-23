#include "display.hpp"
#include "snapshot_file.hpp"
#include "drawing.hpp"
#include "catalogue.hpp"
#include "lunar.hpp"
#include "tracking.hpp"
#include "spacecraft.hpp"
#include "ground.hpp"
#include "maneuver.hpp"
#include "mission.hpp"
#include "builder.hpp"
#include "clearance.hpp"
#include "aviation.hpp"
#include "spaceport.hpp"
#include "flight_map.hpp"
#include "landscape.hpp"
#include "orbital_flight.hpp"

#include <numbers>

namespace viewer {
using namespace drawing;
namespace {
using solar::initial;
constexpr double au=solar::auMeters;
constexpr std::array<Color,10> colors{0xffbf69,0xbfbab7,0xf5c78b,0x68dbff,0xff8b65,
                                      0xe9a583,0xf4de9b,0x6ee5d8,0x82a8ff,0xe6e1d7};
NSString* name(int i) {
    return [NSString stringWithUTF8String:initial[i].name];
}

NSString* heading(int i) {
    return i==0 || i==lunarView::earth || i==lunarView::moon ? name(i) :
        [NSString stringWithFormat:@"%@ barycenter",name(i)];
}

struct Button { Action action; NSRect rect; NSString* title; };
// Keep the hit targets identical to the controls that fit beside telemetry.
std::vector<Button> flightFiles(const Atlas& a, NSSize size) {
    const double w=size.width, y=size.height-65;
    if (a.mission()) return {};
    const double left=333, right=w-447;
    std::vector<Button> result;
    if (left+90<=right) result.push_back({Action::save,NSMakeRect(left,y,82,36),@"Save   ⌘S"});
    if (left+180<=right) result.push_back({Action::open,NSMakeRect(left+90,y,82,36),@"Open   ⌘O"});
    if (left+278<=right && (!a.orbital || a.entry))
        result.push_back({Action::orbitalMap,NSMakeRect(left+180,y,90,36),@"Map   M"});
    return result;
}

std::vector<Button> buttons(const Atlas& atlas, NSSize size) {
    const double h=size.height;
    const bool narrow=size.width<920;
    const double w=narrow?52:76, x=289+(w+5)*3;
    std::vector<Button> result{
        {Action::spaceCenter,NSMakeRect(28,24,235,38),@"Space center"},
        {Action::vectors,NSMakeRect(28,71,235,38),atlas.details?@"All systems":@"Position & velocity"},
        {Action::lunar,NSMakeRect(289,h-78,w,31),narrow?@"Moon":@"Earth–Moon"},
        {Action::inner,NSMakeRect(294+w,h-78,w,31),@"Inner"},
        {Action::full,NSMakeRect(299+2*w,h-78,w,31),@"Full"},
        {Action::fit,NSMakeRect(x,h-78,36,31),@"R"},
        {Action::trails,NSMakeRect(x+42,h-78,36,31),@"T"}
    };
    if (atlas.plan) {
        return {{Action::fit,NSMakeRect(289,h-78,48,31),@"Fit  R"},
                {Action::roundApogee,NSMakeRect(344,h-78,95,31),@"Apogee  A"},
                {Action::roundPerigee,NSMakeRect(446,h-78,99,31),@"Perigee  P"}};
    }
    if (atlas.draft) {
        return {{Action::fit,NSMakeRect(289,h-78,100,31),@"Fit orbit   R"}};
    }
    const bool compact=h<705 && !atlas.craftView;
    result[0].rect.size.width=112;
    if (compact) {
        result[1].rect.size.width=112;
        result[1].title=atlas.details?@"Overview":@"Vectors   G";
    }
    result.push_back({Action::groundSite,NSMakeRect(148,compact?71:24,115,38),@"Hop range   V"});
    if (atlas.craftView) {
        result.erase(result.begin()+1); // Flight has its own telemetry.
    } else {
        result.push_back({Action::labels,NSMakeRect(289,h-126,75,25),@"Labels"});
        result.push_back({Action::buildRocket,NSMakeRect(289,151,121,31),@"Rocket bay  W"});
        if (size.width>895 || !atlas.lunar)
            result.push_back({Action::orbitMission,NSMakeRect(525,151,108,31),@"Launch    O"});
        if (atlas.selected>0)
            result.push_back({Action::surfaceView,NSMakeRect(417,151,101,31),@"Surface   U"});
        if ([NSUserDefaults.standardUserDefaults stringForKey:lastFlightKey].length) {
            const bool wide=size.width>=(atlas.lunar?1030:800);
            result.push_back({Action::resumeLast,NSMakeRect(wide?640:289,wide?151:189,134,31),@"Resume last flight"});
        }
        result.push_back({Action::spacecraft,compact?NSMakeRect(148,24,115,38):NSMakeRect(28,118,235,38),
                          atlas.time.run().flight()?@"Track probe":@"Spacecraft"});
    }
    if (atlas.lunar) {
        result.push_back({Action::edgeOn,NSMakeRect(size.width-245,151,100,31),@"Edge-on    K"});
        result.push_back({Action::lookSun,NSMakeRect(size.width-137,151,109,31),@"Face Sun    L"});
    }
    if (size.width>=1090) {
        result.push_back({Action::save,NSMakeRect(x+94,h-78,76,31),@"Save   ⌘S"});
        result.push_back({Action::open,NSMakeRect(x+176,h-78,76,31),@"Open   ⌘O"});
    }
    if (atlas.details && !atlas.craftView) {
        result.push_back({Action::ssb,NSMakeRect(44,h-191,atlas.lunar?62:94,27),@"SSB"});
        result.push_back({Action::sun,NSMakeRect(atlas.lunar?114:148,h-191,atlas.lunar?62:98,27),@"Sun"});
        if (atlas.lunar) result.push_back({Action::earthOrigin,NSMakeRect(184,h-191,62,27),@"Earth"});
    }
    return result;
}

struct Controls {
    double left=286, right, center, railMin, railMax;
    explicit Controls(double width) : right(width-28), center((left+right)/2),
        railMin(left+68), railMax(right-68) {}

    std::array<Button,8> items() const {
        return {{
            {Action::start,NSMakeRect(left+5,91,56,30),@"Start"},
            {Action::latest,NSMakeRect(right-61,91,56,30),@"Latest"},
            {Action::back,NSMakeRect(center-231,43,38,38),@"backward.end.fill"},
            {Action::rewind,NSMakeRect(center-181,43,38,38),@"backward.fill"},
            {Action::play,NSMakeRect(center-131,43,38,38),@"play.fill"},
            {Action::step,NSMakeRect(center-81,43,38,38),@"forward.end.fill"},
            {Action::slower,NSMakeRect(center-4,43,38,38),@"minus"},
            {Action::faster,NSMakeRect(center+190,43,38,38),@"plus"}
        }};
    }
};

void transport(const solar::Timeline& time, NSSize size, Action hovered) {
    const Controls c(size.width);
    box(NSMakeRect(c.left,24,c.right-c.left,110),16,0x0d1724,.98,.17);
    const double head=c.railMin+(c.railMax-c.railMin)*time.fraction();
    line(c.railMin,106,c.railMax,106,dim,.31,3);
    line(c.railMin,106,head,106,cyan,.88,3);
    dotAt(head,106,hovered==Action::scrub?10:8,cyan,.2);
    dotAt(head,106,5,white,1);
    line(c.center-25,42,c.center-25,80,white,.16);
    for (auto [action,rect,title] : c.items()) {
        const double x=NSMidX(rect),y=NSMidY(rect);
        if (action==Action::start || action==Action::latest) {
            text(title,x,y,12,hovered==action?cyan:dim,.5);
            continue;
        }
        const bool reverse=action==Action::rewind;
        const bool primary=action==Action::play;
        const bool active=(primary && !time.reversing()) || (reverse && time.reversing());
        const bool inactive=(action==Action::slower && time.rate()==time.minimumRate()) ||
                            (action==Action::faster && time.rate()==time.rates.back());
        if (active || hovered==action) box(rect,19,active?cyan:white,active?1:.1);
        symbol(active && !time.paused() ? @"pause.fill" : title,x,y,primary?17:15,
               active?sky:inactive?0x536779:white);
    }
    NSString* speed=time.rate()<.125 ? [NSString stringWithFormat:@"%.2f×",time.rate()*solar::day]
        : [NSString stringWithFormat:@"%g  d/s",time.rate()];
    text(speed,c.center+112,65,17,white,.5,true,0,true);
}

NSRect rowRect(int i, NSSize size) {
    const auto step=std::min(38.,(size.height-294)/10.);
    return NSMakeRect(35,size.height-146-step*(i+1),221,step-2);
}


// Instantaneous two-body ellipses for orientation only. In this basis the
// first vertex lies at the planet. The N-body solver never reads these lines.
void orbitGuides(const Atlas& atlas, const View& view) {
    constexpr int n=256;
    static const auto circle=[] {
        std::array<std::array<double,2>,n+1> unitCircle{};
        for (int k=0;k<=n;++k) {
            const double a=k*2*std::numbers::pi/n;
            unitCircle[k]={std::cos(a),std::sin(a)};
        }
        return unitCircle;
    }();
    const auto& bodies=atlas.bodies();
    const auto& sun=bodies[0];
    const auto g=context();
    for (int i=1;i<9;++i) {
        const auto system=i==lunarView::earth ? lunarView::center(bodies) : bodies[i];
        const double mu=sun.mu+system.mu;
        const lunarView::Ellipse ellipse(system.position-sun.position,system.velocity-sun.velocity,mu);
        if (!ellipse.bound()) continue;
        const bool active=i==atlas.selected;
        bool connected=false;
        CGContextBeginPath(g);
        for (const auto& [c,s] : circle) {
            const auto b=view.project(sun.position+ellipse.point(c,s));
            if (b.depth<=1e8) { connected=false; continue; }
            if (connected) CGContextAddLineToPoint(g,b.x,b.y);
            else CGContextMoveToPoint(g,b.x,b.y);
            connected=true;
        }
        CGContextSetStrokeColorWithColor(g,ink(colors[i],active?.77:.38).CGColor);
        CGContextSetLineWidth(g,active?1.5:1.);
        CGContextStrokePath(g);

        // Brighter arc = measured history, relative to the Sun at each sample.
        // Use the instantaneous period only to size the lookback window.
        const double a=ellipse.p/(1-dot(ellipse.e,ellipse.e));
        const double window=0.075*2*std::numbers::pi*std::sqrt(a*a*a/mu)/solar::day;
        const double now=atlas.time.days();
        const int stride=std::max(1,int(window/28));
        auto b=view.project(system.position);
        for (int d=int(std::ceil(now))-1; d>=0 && now-d<=window; d-=stride) {
            const auto& past=atlas.time.run().checkpoint(d);
            const auto prior=i==lunarView::earth ? lunarView::center(past) : past[i];
            const auto prev=view.project(sun.position+(prior.position-past[0].position));
            if (prev.depth>1e8 && b.depth>1e8)
                line(prev.x,prev.y,b.x,b.y,colors[i],.86*(1-(now-d)/window),active?3:2);
            b=prev;
        }
    }
}


void readout(const Atlas& atlas, NSSize size) {
    const double h=size.height;
    const int i=atlas.selected;
    const auto& state=atlas.bodies()[i];
    const auto origin=atlas.relativeToEarth ? atlas.bodies()[lunarView::earth] :
                      atlas.relativeToSun ? atlas.bodies()[0] : perihelion::Body{};
    const Vec3 r=.001*(state.position-origin.position);
    const Vec3 v=.001*(state.velocity-origin.velocity);
    dotAt(47,h-136,4,colors[i],1);
    text(heading(i),60,h-136,13,white,0,false,0,true);
    auto group=[&](double top,NSString* title,Vec3 v, int digits,Color color) {
        text(title,45,top,10,dim,0,true,.8,true);
        int k=0;
        for (double value : {v.x,v.y,v.z}) {
            const double y=top-21*(k+1);
            text(@[@"X",@"Y",@"Z"][k++],45,y,11,dim,0,true);
            text([NSString stringWithFormat:@"%.*f",digits,value],245,y,13,color,1,true);
        }
    };
    group(h-213,@"POSITION  /  KM",r,2,white);
    group(h-307,@"VELOCITY  /  KM/S",v,6,colors[i]);
    if (h>590) {
        text([NSString stringWithFormat:@"ID %d    GM %.7g km³/s²",initial[i].id,state.mu/1e9],
             45,h-402,11,dim,0,true);
    }
}

NSString* calendar(double seconds) {
    // Gregorian labels on the TDB axis. No time zone, UTC or leap-second conversion.
    using namespace std::chrono;
    const auto stamp=sys_days{year{2000}/January/1}+hours{12}+std::chrono::seconds{long(seconds)};
    const auto date=floor<days>(stamp);
    const year_month_day ymd(date);
    const hh_mm_ss clock(stamp-date);
    NSString* month=@[@"Jan",@"Feb",@"Mar",@"Apr",@"May",@"Jun",@"Jul",@"Aug",@"Sep",@"Oct",@"Nov",@"Dec"][unsigned(ymd.month())-1];
    return [NSString stringWithFormat:@"%02u %@ %04d   %02ld:%02ld:%02ld TDB",
            unsigned(ymd.day()),month,int(ymd.year()),long(clock.hours().count()),
            long(clock.minutes().count()),long(clock.seconds().count())];
}
} // namespace

Atlas::Atlas() { perform(Action::lunar); perform(Action::reset); }

void Atlas::fit() {
    if (plan) return maneuver::fit(*this);
    if (local()) return spacecraft::fit(*this);
    tracking.target=-1;
    tracking.duration=0;
    tracking.anchor={};
    camera=Camera{};
    sunFacing=false;
    if (lunar) {
        camera.azimuth=.48;
        camera.elevation=.44;
        camera.roll=-.11;
        camera.distance=1.84e9;
        return;
    }
    camera.azimuth=inner?-.24:.43;
    camera.elevation=inner?.41:.36;
    camera.roll=.04;
    camera.distance=(inner?6.05:113.)*au;
}

View Atlas::projection(NSSize size) const {
    const auto origin=local()?Vec3{}:viewer::tracking::origin(*this);
    auto pose=camera;
    if (!local() && lunar && sunFacing) {
        // Keep the Sun in the field of view as the pair travels around it.
        // Store user offsets in the camera so the map still rotates freely.
        const auto sun=bodies()[0].position-origin;
        pose.azimuth+=std::atan2(-sun.x,sun.y);
        pose.elevation+=std::atan2(-sun.z,std::hypot(sun.x,sun.y));
    }
    auto view=pose.view(size.width,size.height,{},origin);
    view.cx=(size.width+270)*.5;
    view.cy=(size.height+48)*.5;
    view.focal=1.86*std::min((size.width-320)/1.39,size.height-262);
    return view;
}

void Atlas::perform(Action action) {
    history::perform(*this,action);
}

void Atlas::dispatch(Action action) {
    // A pre-0.29 save can reopen directly on the pad or runway. Preserve
    // airborne checkpoints and offer edits before a fresh launch.
    if (flyingView() && (plane || mission())) {
        if (action==Action::flightData) { flightData=!flightData; flightSettings=showFuel=false; return; }
        if (action==Action::flightSettings) { flightSettings=!flightSettings; flightData=showFuel=false; return; }
        if (action==Action::fuelPanel) { showFuel=!showFuel; flightData=flightSettings=false; return; }
        if (showFuel && (action==Action::tankPrevious || action==Action::tankNext)) {
            const int count=plane?int(plane->tanks.size()):ascent?int(ascent->tanks().size()):
                orbitalPilot()?int(orbital->pilot.body(*orbital->vehicle,orbital->active).propellant.size()):0;
            if (count) fuelTank=(fuelTank+count+(action==Action::tankNext?1:-1))%count;
            return;
        }
        if (showFuel && plane && !plane->done()) {
            auto& tanks=plane->tanks;
            if (plane->phase==solar::PlaneFlight::Phase::ready && fuelTank<int(tanks.size()) &&
                (action==Action::tankLess || action==Action::tankMore)) {
                const auto& t=tanks[fuelTank];
                plane->setTank(fuelTank,t.kg+(action==Action::tankMore?.1:-.1)*t.capacity);
                return;
            }
            if (tanks.size()>=2 && (action==Action::transferLeft || action==Action::transferRight)) {
                // Instant transfer between the two built-in wing tanks.
                // The first tank is on the right wing (+Z).
                const int from=action==Action::transferLeft?0:1, to=1-from;
                const double amount=std::min({tanks[from].kg,tanks[to].capacity-tanks[to].kg,
                                              .1*tanks[from].capacity});
                plane->setTank(from,tanks[from].kg-amount);
                plane->setTank(to,tanks[to].kg+amount);
                return;
            }
        }
        if (action==Action::cycleSas && orbitalPilot()) {
            orbital->pilot.sas=!orbital->pilot.sas;
            return;
        }
        if (action==Action::toggleWheels) {
            if (orbitalPilot()) orbital->pilot.jets.wheels=!orbital->pilot.jets.wheels;
            if (plane && !plane->done()) plane->setWheels(!plane->jets.wheels);
            if (ascent && !ascent->done()) ascent->jets.wheels=!ascent->jets.wheels;
            return;
        }
        if (action==Action::toggleRcs && (orbitalPilot() || (ascent && !ascent->done()))) {
            auto& jets=orbitalPilot()?orbital->pilot.jets:ascent->jets;
            jets.rcs=!jets.rcs;
            if (!jets.rcs) jets.translation={};
            return;
        }
        if (action==Action::groundCut || action==Action::fullThrottle) {
            const double power=action==Action::groundCut?-1.:1.;
            if (plane) plane->adjust(power,0);
            if (ascent) ascent->adjust(power,0);
            return;
        }
        if (action==Action::reset || action==Action::exitGround) resetInstruments();
    }
    if (action==Action::groundLaunch && !assembling()) {
        if (ascent && ascent->phase==solar::Ascent::Phase::ready && !clearance::check(ascent->design).empty())
            return perform(Action::buildRocket);
        if (plane && plane->phase==solar::PlaneFlight::Phase::ready && !clearance::check(plane->design).empty())
            return perform(Action::buildPlane);
    }
    if (action==Action::spaceCenter) {
        if (assembling() || draft || plan || exploring) return;
        if (plane && (plane->done() || plane->phase==solar::PlaneFlight::Phase::ready)) plane.reset();
        if (ascent && (ascent->done() || ascent->phase==solar::Ascent::Phase::ready)) ascent.reset();
        if (ground && (ground->done() || ground->phase==solar::Ground::Phase::ready)) ground.reset();
        if (!surface()) { centerOpen=true; flightMap=cinematic=false; }
        return;
    }
    if (action==Action::orbitalMap && !assembling() && !plan && !draft) {
        if (flyingView()) {
            flightMap=!flightMap;
            cinematic=false;
            return;
        }
        if (exploring) exploring=false;
        const bool fromHome=atCenter();
        centerOpen=false;
        if (fromHome) return perform(Action::inner);
        if (time.run().flight()) {
            if (craftView && time.run().inFlight() && !time.run().flight()->landed())
                return orbitalFlight::resume(*this);
            return spacecraft::focus(*this);
        }
        return perform(lunar?Action::inner:Action::lunar);
    }
    if (atCenter() && action!=Action::buildRocket && action!=Action::buildPlane &&
        action!=Action::groundSite && action!=Action::orbitMission) {
        if (action==Action::lunar || action==Action::inner || action==Action::full ||
            action==Action::spacecraft || action==Action::followFlight || action==Action::planBurn)
            centerOpen=false;
        else return;
    }
    if (flightMap) {
        if (action==Action::exitGround) { flightMap=false; return; }
        if (action==Action::fit || action==Action::resetView) { flightCamera={}; return; }
        if (action==Action::hide) return;
        const bool finishing=action==Action::groundLaunch &&
            (entry?entry->done():orbital.has_value() || (ascent && ascent->success()));
        if (action==Action::returnMission || action==Action::planBurn || action==Action::keepOrbit ||
            action==Action::buildPlane || action==Action::buildRocket || finishing)
            flightMap=false;
    }
    if (action==Action::keepOrbit && orbital && !entry && !assembling()) {
        centerOpen=false;
        return orbitalFlight::perform(*this,Action::keepOrbit);
    }
    if (orbital && !entry && !assembling() && (action==Action::groundLaunch || action==Action::planBurn))
        centerOpen=false;
    if (entry && entry->done() && action==Action::groundLaunch) centerOpen=false;
    if (surface() && !assembling() && action==Action::hide) {
        cinematic=!cinematic;
        return;
    }
    if (action==Action::exitGround || action==Action::buildRocket || action==Action::orbitalMap ||
        action==Action::returnMission || action==Action::planBurn || !surface()) cinematic=false;
    if (surface() && (action==Action::resetView || action==Action::fit)) {
        chase={};
        if (airframe) chase={-.68,.31,1,0};
        else if (plane) chase={-1.19,.25,1,0};
        return;
    }
    if (blueprint) {
        builder::perform(*this,action==Action::exitGround?Action::buildCancel:action);
        if (!blueprint) {
            if (action!=Action::buildLaunch && parkedChase) chase=*parkedChase;
            parkedChase.reset();
        }
        return;
    }
    if (airframe || plane) {
        const bool editingPlane=airframe.has_value();
        aviation::perform(*this,action);
        if (editingPlane && !airframe) {
            if (action!=Action::buildLaunch && parkedChase) chase=*parkedChase;
            parkedChase.reset();
        }
        if (!airframe && !plane) { chase={}; flightMap=false; }
        return;
    }
    if (action==Action::buildPlane && !editing()) {
        parkedChase=chase;
        chase={-.68,.31,1,0};
        airframe=planeDesign;
        return;
    }
    if (exploring) {
        if (action==Action::exitGround) exploring=false;
        return;
    }
    if (action==Action::surfaceView && !editing() && selected>0 && selected<int(bodies().size())) {
        exploring=true;
        chase={};
        return;
    }
    if (action==Action::buildRocket && !plan && !draft && !entry && !orbital &&
        (!ascent || ascent->done() || ascent->phase==solar::Ascent::Phase::ready)) {
        parkedChase=chase;
        chase={};
        return builder::begin(*this);
    }
    if (mission()) return missionView::perform(*this,action);
    if (!plan && !draft && action==Action::orbitMission) {
        if (!clearance::check(design).empty()) return perform(Action::buildRocket);
        chase={};
        resetInstruments();
        ascent.emplace(design);
        return;
    }
    if (!editing() && time.run().inFlight()) {
        if (action==Action::followFlight) return orbitalFlight::resume(*this);
        if (action==Action::returnMission) {
            chase={};
            if (kept.end) {
                orbitalFlight::resume(*this);
                if (orbital) return perform(Action::returnMission);
            }
            return orbitalFlight::beginEntry(*this);
        }
    }
    if (ground) return groundView::perform(*this,action);
    if (plan) return maneuver::edit(*this,action);
    if (draft) return spacecraft::edit(*this,action);
    if (action==Action::groundSite) return groundView::begin(*this);
    if (action==Action::planBurn) {
        if (time.run().inFlight() && !time.run().flight()->landed()) {
            if (!craftView) spacecraft::focus(*this);
            maneuver::begin(*this);
        } else if (!time.run().flight()) spacecraft::begin(*this);
        else spacecraft::focus(*this);
        return;
    }
    if (action==Action::planCraft || (action==Action::spacecraft && !time.run().flight()))
        return spacecraft::begin(*this);
    if (action==Action::spacecraft) return spacecraft::focus(*this);
    if (craftView) {
        if (action==Action::insertionTime || action==Action::reset) {
            time.seekInsertion();
            return;
        }
        if (action==Action::removeCraft) {
            time.removeFlight();
            mapVehicle.reset();
            mapPilot.reset();
            kept={};
            mapStage=0;
            perform(Action::lunar);
            return;
        }
        if (action==Action::vectors || action==Action::sun || action==Action::ssb ||
            action==Action::earthOrigin) return;
        if (action>=Action::primary && action<=Action::ninth)
            perform(Action::inner);
    }
    if (action>=Action::primary && action<=Action::ninth) {
        selected=int(action)-int(Action::primary);
        if (lunar && selected!=lunarView::earth)
            perform(selected<=4?Action::inner:Action::full);
        else if (!lunar && inner && selected>4) perform(Action::full);
        return;
    }
    switch (action) {
        case Action::lunar:
            craftView=false;
            lunar=true;
            inner=false;
            selected=lunarView::moon;
            fit();
            break;
        case Action::lookSun:
            perform(Action::lunar);
            sunFacing=true;
            camera.azimuth=.204;
            camera.elevation=.166;
            camera.roll=0;
            break;
        case Action::edgeOn: {
            perform(Action::lunar);
            // Look along the separation, then roll until the projected
            // relative velocity is horizontal. The Moon starts behind Earth.
            const auto& a=bodies()[lunarView::earth];
            const auto& m=bodies()[lunarView::moon];
            const auto q=m.position-a.position, v=m.velocity-a.velocity;
            camera.azimuth=std::atan2(-q.x,q.y);
            camera.elevation=std::atan2(-q.z,std::hypot(q.x,q.y));
            camera.roll=0;
            const auto axes=camera.view(1,1,{},{});
            camera.roll=-std::atan2(dot(v,axes.up),dot(v,axes.right));
            break;
        }
        case Action::moon: viewer::tracking::control(*this,action); break;
        case Action::inner: case Action::full: case Action::center:
            craftView=false;
            lunar=false;
            relativeToEarth=false;
            inner=action==Action::inner;
            if (selected==lunarView::moon || (inner && selected>4)) selected=lunarView::earth;
            fit();
            break;
        case Action::fit: fit(); break;
        case Action::earthOrigin:
            if (lunar) { relativeToEarth=true; relativeToSun=false; details=true; }
            break;
        case Action::ssb: relativeToEarth=false; relativeToSun=false; details=true; break;
        case Action::vectors: details=!details; break;
        case Action::labels: tracking.labels=!tracking.labels; break;
        case Action::trails: guides=!guides; break;
        case Action::play: time.toggle(); break;
        case Action::forward:
            if (time.reversing()) time.rewind();
            if (time.paused()) time.toggle();
            break;
        case Action::rewind: time.rewind(); break;
        case Action::faster: time.changeSpeed(1); break;
        case Action::slower: time.changeSpeed(-1); break;
        case Action::step: time.singleStep(1); break;
        case Action::back: time.singleStep(-1); break;
        case Action::start: time.seek(0); break;
        case Action::latest: time.seek(1); break;
        case Action::reset:
            time.restart();
            mapVehicle.reset();
            mapPilot.reset();
            mapStage=0;
            if (lunar) time.changeSpeed(-2); // 2 d/s on the local scale
            break;
        case Action::sun: relativeToEarth=false; relativeToSun=true; details=true; break;
        case Action::zoomIn: camera.zoom(-.17); break;
        case Action::zoomOut: camera.zoom(.17); break;
        default: break;
    }
}

void Atlas::scrub(double x, NSSize size) {
    if (flyingView()) {
        const auto u=std::clamp(history::fraction(x,size.width),0.,1.);
        return history::seek(*this,history::Tick(u*tape.end));
    }
    const Controls c(size.width);
    time.seek((x-c.railMin)/(c.railMax-c.railMin));
}

Action Atlas::pick(NSPoint point, NSSize size) const {
    if (flyingView() && !cinematic) {
        const auto command=history::pick(*this,point,size.width,size.height);
        if (command!=Action::none) return command;
    }
    if (atCenter()) return spaceport::pick(point,size);
    if (flightMap && flyingView()) return viewer::flightMap::pick(*this,point,size);
    if (cinematic && surface()) return Action::none;
    if (airframe || plane) return aviation::pick(*this,point,size);
    if (blueprint) return builder::pick(*this,point,size);
    if (exploring) return landscape::pick(point,size);
    if (surface()) for (auto b: flightFiles(*this,size))
        if (NSPointInRect(point,b.rect)) return b.action;
    if (mission()) return missionView::pick(*this,point,size);
    if (ground) return groundView::pick(*this,point,size);
    for (auto b: buttons(*this,size)) {
        if (NSPointInRect(point,b.rect)) return b.action;
    }
    if (plan) return maneuver::pick(*this,point,size);
    if (local()) {
        const auto action=spacecraft::pick(*this,point,size);
        if (draft || action!=Action::none) return action;
    }
    const Controls c(size.width);
    for (auto b : c.items()) if (NSPointInRect(point,b.rect))
        return b.action==Action::play && time.reversing() ? Action::forward : b.action;
    if (NSPointInRect(point,NSMakeRect(c.railMin-6,92,c.railMax-c.railMin+12,28))) return Action::scrub;
    if (craftView) return Action::none;
    if (!details)
        for (int i=0;i<10;++i) if (NSPointInRect(point,rowRect(i,size)))
            return i==lunarView::moon?Action::moon:follow(i+1);
    return viewer::tracking::pick(*this,projection(size),size,point);
}

NSString* Atlas::description() const {
    if (atCenter()) return @"Sage Flats Space Center. W rocket hangar. A aircraft hangar. M map.";
    if (airframe || plane) return aviation::description(*this);
    if (blueprint) return builder::description(*this);
    if (exploring) return [NSString stringWithFormat:@"%@ surface",heading(selected)];
    if (mission()) return missionView::description(*this);
    if (ground) return groundView::description(*this);
    if (plan) return maneuver::description(*this);
    if (local()) return spacecraft::description(*this);
    return [NSString stringWithFormat:@"%@, JD %.6f TDB, %@, %g days per second, %@ view, %@, ID %d, %@ origin, distance %.3f AU, step %llu, latest step %llu",
            calendar(time.run().state().time_seconds()),time.run().julianDate(),
            time.paused()?@"paused":time.reversing()?@"rewinding":@"running",time.rate(),
            lunar?(sunFacing?@"Earth–Moon facing Sun":@"Earth–Moon"):inner?@"inner":@"full",heading(selected),initial[selected].id,
            relativeToEarth?@"Earth":relativeToSun?@"Sun":@"solar system barycenter",camera.distance/au,
            (unsigned long long)time.run().state().steps(),
            (unsigned long long)(time.latestTicks()/solar::Timeline::ticksPerStep)];
}

void Atlas::draw(NSSize size, Action hovered) const {
    drawScene(size,hovered);
    if (flyingView() && !cinematic) history::draw(*this,size.width,size.height);
}

void Atlas::drawScene(NSSize size, Action hovered) const {
    if (atCenter()) {
        landscape::draw(*this,size);
        return spaceport::draw(size,hovered);
    }
    if (flightMap && flyingView()) return viewer::flightMap::draw(*this,size,hovered);
    if (cinematic && surface()) return landscape::draw(*this,size);
    if (airframe || plane) {
        landscape::draw(*this,size);
        return aviation::draw(*this,size,hovered);
    }
    if (blueprint) {
        landscape::draw(*this,size);
        return builder::draw(*this,size,hovered);
    }
    if (exploring) return landscape::drawExplorer(*this,size,hovered);
    if (surface()) {
        if (mission()) missionView::draw(*this,size,hovered);
        else groundView::draw(*this,size,hovered);
        for (auto b: flightFiles(*this,size)) {
            box(b.rect,9,hovered==b.action?0x28445d:0x101e2c,.94,.18);
            text(b.title,NSMidX(b.rect),NSMidY(b.rect),12,white,.5,false,0,true);
        }
        return;
    }
    const auto view=projection(size);
    if (!local()) skyDome(view,size);
    if (plan) maneuver::draw(*this,view,size,hovered);
    else if (local()) spacecraft::draw(*this,view,size,hovered);
    else {
        if (guides && camera.distance>.02*au) {
            CGContextSaveGState(context());
            CGContextSetAlpha(context(),std::clamp((camera.distance/au-.02)/.05,0.,1.));
            CGContextClipToRect(context(),CGRectMake(274,144,size.width-274,size.height-240));
            orbitGuides(*this,view);
            CGContextRestoreGState(context());
        }
        viewer::tracking::draw(*this,view,size);
    }
    const double w=size.width,h=size.height;
    text(plan?@"Maneuver":local()?@"Earth orbit":@"Tracking station",29,h-82,25,white,0,false,0,true);
    NSString* status=plan?@"BURN PREVIEW":draft?@"ORBIT PREVIEW":time.finished()?@"LIMIT · RETURN TO RESTART":time.paused()?@"PAUSED":
                     time.reversing()?@"REWINDING":@"RUNNING";
    text(status,w-30,h-40,10,time.paused()?colors[0]:time.reversing()?cyan:0x67e3ba,1,true,1,true);
    const double seconds=craftView && !editing() ? time.flightSeconds() : time.run().state().time_seconds();
    const auto days=seconds/solar::day;
    text(calendar(seconds),w-30,h-62,w<850?13:16,white,1,true,0,true);
    if (details) text([NSString stringWithFormat:@"JD %.5f   ·   +%.2f d",solar::jdTDB+days,days],
         w-30,h-84,10,dim,1,true);
    if (!local()) {
        const auto bottom=details?std::max(145.,h-427.):NSMinY(rowRect(9,size))-7;
        box(NSMakeRect(28,bottom,235,h-112-bottom),16,0x0d1724,.97,.15);
        if (details) readout(*this,size);
        else {
            text(@"SYSTEM",47,h-131,10,dim,0,true,1,true);
            text(@"DISTANCE",242,h-131,10,dim,1,true,1,true);
            for (int i=0;i<10;++i) {
                const auto r=rowRect(i,size);
                const auto y=NSMidY(r);
                const bool active=i==selected;
                const bool satellite=i==lunarView::moon;
                if (active || hovered==(satellite?Action::moon:follow(i+1))) box(r,8,active?colors[i]:white,active?.14:.08);
                text(satellite?@"↳":[NSString stringWithFormat:@"%d",i+1],48,y,10,dim,.5,true);
                dotAt(65,y,3.4,colors[i],1);
                text(name(i),78,y,13,active?colors[i]:white,0,false,0,active);
                const auto distance=norm(bodies()[i].position-bodies()[satellite?lunarView::earth:0].position);
                text([NSString stringWithFormat:satellite?@"%.0f km":@"%.3f AU",distance/(satellite?1000.:au)],241,y,11.5,active?white:dim,1,true);
            }
        }
        const auto target=tracking.target;
        NSString* focus=target<0?(lunar?@"Earth–Moon":@"Sun"):target==10?@"Earth–Moon":target==11?@"Spacecraft":name(target);
        text([NSString stringWithFormat:@"%@   /   %@",tracking.duration?@"Focusing":@"Following",focus],378,h-113,12,cyan,0,false,0,true);
        // The scale refers to the plane through the camera's focus, not
        // the apparent sizes of the enlarged and selectable body glyphs.
        const auto kmPerPoint=camera.distance/(1000*view.focal);
        const auto decade=std::pow(10.,std::floor(std::log10(118*kmPerPoint)));
        const auto range=decade*(118*kmPerPoint>=5*decade?5:118*kmPerPoint>=2*decade?2:1);
        const double end=w-30,start=end-range/kmPerPoint;
        line(start,h-113,end,h-113,dim,.95,1.3);
        for (auto x:{start,end}) line(x,h-117,x,h-109,dim,.95,1.25);
        text(range>=1e7?[NSString stringWithFormat:@"%.2g AU",range*1000/au]:
                        [NSString stringWithFormat:@"%.0f km",range],start-10,h-113,11,dim,1,true);
    }
    if (!editing()) transport(time,size,hovered);
    for (auto b : buttons(*this,size)) {
        const bool active=(b.action==Action::lookSun && sunFacing) || (b.action==Action::labels && tracking.labels) ||
                          b.action==(relativeToEarth?Action::earthOrigin:relativeToSun?Action::sun:Action::ssb) || (b.action==Action::trails && guides);
        box(b.rect,8,active?cyan:hovered==b.action?0x28445d:b.action==Action::spacecraft?0x12362f:0x142232,1,.15);
        const double x=NSMidX(b.rect),y=NSMidY(b.rect);
        if (b.action==Action::fit && editing()) text(b.title,x,y,12,white,.5,false,0,true);
        else if (b.action==Action::fit) symbol(@"scope",x,y,17,white);
        else if (b.action==Action::trails) symbol(@"circle.dotted",x,y,17,active?sky:white);
        else if (b.action==Action::groundSite) text(b.title,x,y,12,0xffc778,.5,false,0,true);
        else if (b.action==Action::resumeLast) text(b.title,x,y,12,0x71edc0,.5,false,0,true);
        else if (b.action==Action::vectors && b.rect.size.width<150) text(b.title,x,y,12,cyan,.5,false,0,true);
        else if (b.action==Action::vectors) {
            symbol(details?@"list.bullet":@"waveform.path.ecg",49,y,16,cyan);
            text(b.title,67,y,13,white,0,false,0,true);
            text(@"G",245,y,11,dim,1,true);
        } else if (b.action==Action::spacecraft) {
            if (h<705) text(b.title,x,y,12,0x71edc0,.5,false,0,true);
            else {
                symbol(time.run().flight()?@"scope":@"plus.circle",49,y,16,0x71edc0);
                text(time.run().flight()?@"Track spacecraft":@"Place spacecraft",67,y,13,0x71edc0,0,false,0,true);
                text(@"C",245,y,11,0x71edc0,1,true);
            }
        } else if (b.action==Action::spaceCenter) {
            text(@"Space center",x,y,12,white,.5,false,0,true);
        } else text(b.title,x,y,12,active?sky:white,.5,false,0,true);
    }
}
} // namespace viewer
