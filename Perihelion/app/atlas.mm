#include "display.hpp"
#include "snapshot_file.hpp"
#include "drawing.hpp"
#include "hud.hpp"
#include "catalogue.hpp"
#include "lunar.hpp"
#include "tracking.hpp"
#include "fleet.hpp"
#include "mission_control.hpp"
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

using Button=tracking::MapButton;
// Keep the hit targets identical to the controls that fit beside telemetry.
std::vector<Button> flightFiles(const Atlas& a, NSSize size) {
    const double w=size.width, y=size.height-65;
    if (a.mission()) return {};
    std::vector<Button> result{{Action::orbitalMap,NSMakeRect(240,y,56,36),@"Map"}};
    if (w>=948) result.push_back({Action::flightData,NSMakeRect(304,y,65,36),@"Data"});
    return result;
}

std::vector<Button> buttons(const Atlas& atlas, NSSize size) {
    const double h=size.height;
    const double width=size.width;
    if (atlas.plan) {
        return {{Action::fit,NSMakeRect(289,h-78,48,31),@"Fit  R"},
                {Action::roundApogee,NSMakeRect(344,h-78,95,31),@"Apogee  A"},
                {Action::roundPerigee,NSMakeRect(446,h-78,99,31),@"Perigee  P"}};
    }
    if (atlas.draft) {
        return {{Action::fit,NSMakeRect(289,h-78,100,31),@"Fit orbit   R"}};
    }
    const int id=atlas.tracking.target;
    NSString* following=tracking::title(atlas,id);
    std::vector<Button> result{
        {Action::fit,NSMakeRect(20,h-64,129,38),following},
        {Action::panel,NSMakeRect(155,h-64,95,38),atlas.craftView?@"Info":@"Bodies"},
        {Action::spaceCenter,NSMakeRect(20,24,120,38),@"Space center"},
        {id==tracking::siteId?Action::mapEarth:Action::mapBase,NSMakeRect(257,h-64,110,38),
            id==tracking::siteId?@"Earth orbit":@"Sage Flats"}
    };
    for (auto item:tracking::tools(size)) result.push_back(item);
    if (atlas.craftView) {
        result.push_back({Action::groundSite,NSMakeRect(148,24,115,38),@"Hop range"});
        return result;
    }
    result.push_back({Action::spacecraft,NSMakeRect(148,24,115,38),
                      atlas.time.run().flight()?@"Track craft":@"Spacecraft"});
    if (!atlas.mapPanel) return result;
    result.push_back({Action::buildRocket,NSMakeRect(277,h-105,113,30),@"Rocket hangar"});
    result.push_back({Action::orbitMission,NSMakeRect(396,h-105,87,30),@"Launch"});
    result.push_back({Action::groundSite,NSMakeRect(489,h-105,98,30),@"Hop range"});
    result.push_back({Action::vectors,NSMakeRect(28,h-105,112,30),atlas.details?@"List":@"Vectors"});
    if (atlas.selected>0) result.push_back({Action::surfaceView,NSMakeRect(148,h-105,115,30),@"Surface"});
    if (atlas.lunar) {
        result.push_back({Action::edgeOn,NSMakeRect(width-195,h-105,83,30),@"Edge on"});
        result.push_back({Action::lookSun,NSMakeRect(width-106,h-105,86,30),@"Face Sun"});
    }
    if (atlas.details) {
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
    hud::surface(NSMakeRect(c.left,90,c.right-c.left,32));
    hud::surface(NSMakeRect(c.center-235,39,196,46));
    hud::surface(NSMakeRect(c.center-8,39,240,46));
    const double head=c.railMin+(c.railMax-c.railMin)*time.fraction();
    line(c.railMin,106,c.railMax,106,dim,.31,3);
    line(c.railMin,106,head,106,cyan,.88,3);
    dotAt(head,106,hovered==Action::scrub?10:8,cyan,.2);
    dotAt(head,106,5,white,1);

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
    text(speed,c.center+112,62,15,white,.5,true,0,true);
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
    const auto& bodies=atlas.mapBodies();
    const auto& clock=atlas.flightMap?flightMap::clock(atlas):atlas.time;
    const auto& sun=bodies[0];
    const auto g=context();
    for (int i=1;i<9;++i) {
        const auto system=i==lunarView::earth ? lunarView::center(bodies) : bodies[i];
        const double mu=sun.mu+system.mu;
        const lunarView::Ellipse ellipse(system.position-sun.position,system.velocity-sun.velocity,mu);
        if (!ellipse.bound()) continue;
        const bool active=i==(atlas.flightMap?atlas.flightSelection:atlas.selected);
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
        const double now=clock.days();
        const int stride=std::max(1,int(window/28));
        auto b=view.project(system.position);
        for (int d=int(std::ceil(now))-1; d>=0 && now-d<=window; d-=stride) {
            const auto& past=clock.run().checkpoint(d);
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
    const auto& state=atlas.mapBodies()[i];
    const auto origin=atlas.relativeToEarth ? atlas.mapBodies()[lunarView::earth] :
                      atlas.relativeToSun ? atlas.mapBodies()[0] : perihelion::Body{};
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
    tracking.approachBase=false;
    tracking.duration=0;
    tracking.anchor={};
    sunFacing=false;
    camera=lunar?viewer::tracking::lunarPose():viewer::tracking::solarPose(inner);
}

const Bodies& Atlas::mapBodies() const {
    return flightMap || !surface()?viewer::flightMap::bodies(*this):bodies();
}

View Atlas::projection(NSSize size) const {
    const auto origin=plan || draft?Vec3{}:viewer::tracking::origin(*this);
    auto pose=mapCamera();
    if (!flightMap && !plan && !draft && !local() && lunar && sunFacing) {
        // Keep the Sun in the field of view as the pair travels around it.
        // Store user offsets in the camera so the map still rotates freely.
        const auto sun=mapBodies()[0].position-origin;
        pose.azimuth+=std::atan2(-sun.x,sun.y);
        pose.elevation+=std::atan2(-sun.z,std::hypot(sun.x,sun.y));
    }
    auto view=pose.view(size.width,size.height,{},origin);
    if (!plan && !draft) {
        view.cy=size.height*.5;
        view.focal=1.55*std::min(size.height,size.width/1.35);
        return view;
    }
    view.cx=(size.width+270)*.5;
    view.cy=(size.height+48)*.5;
    view.focal=1.86*std::min((size.width-320)/1.39,size.height-262);
    return view;
}

void Atlas::perform(Action action) {
    // Transfer only a camera when ownership of the orbit changes. The
    // spacecraft and clock remain under the fleet and history controllers.
    const bool handoff=action==Action::keepOrbit || action==Action::followFlight ||
        action==Action::orbitalMap || action==Action::fleetHome || action==Action::spaceCenter ||
        action==Action::exitGround || action==Action::fleetFly || action==Action::groundLaunch;
    const auto prior=handoff?viewer::tracking::bookmark(*this):std::nullopt;
    const bool live=bool(orbital);
    if (!fleet::handle(*this,action)) history::perform(*this,action);
    if (prior && live!=bool(orbital) && !entry && (orbital || atCenter() || craftView))
        prior->restore(*this);
}

void Atlas::dispatch(Action action) {
    // A pre-0.29 save can reopen directly on the pad or runway. Preserve
    // airborne checkpoints and offer edits before a fresh launch.
    if (flyingView() && (plane || mission())) {
        if (ascent && !ascent->done()) {
            auto& system=ascent->resources;
            if (action==Action::openFeed) return ascent->setFeed(!system.valve);
            if (action==Action::crossfeed) return ascent->setCrossfeed(!system.crossfeed);
            if (action==Action::generator) return ascent->setGenerator(!system.power.generator);
        }
        if (orbitalPilot() && !pilotingBooster()) {
            auto& p=orbital->pilot;
            auto& d=p.dock;
            if (action==Action::generator) {
                p.resources.power.generator=!p.resources.power.generator;
                return;
            }
            if (action==Action::serviceModule) {
                if (!d.active) {
                    const auto& design=*orbital->vehicle;
                    d.start(p.attitude,p.body(design,orbital->active),design.height(orbital->active),
                            orbital->time.displayCraft().position);
                    orbital->rateIndex=std::min(2,orbital->rateIndex);
                    chase={};
                }
                if (d.joined) d.release=true;
                else {
                    d.assist=!d.assist;
                    if (d.station && d.assist) { p.jets.rcs=p.sas=true; d.flyModule=false; }
                    d.spinInput=d.jets.translation={};
                }
                return;
            }
            if (d.active && action==Action::flyModule && !d.joined) {
                d.flyModule=!d.flyModule;
                d.assist=false;
                p.stick=p.jets.translation=d.spinInput=d.jets.translation={};
                return;
            }
            if (action==Action::serviceLink && d.joined) { d.link=!d.link; return; }
            if (d.active && !d.joined && action==Action::endService) {d={}; return;}
        }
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
    // A plane flies against a fixed timeline anchor. Consume its elapsed
    // duration exactly once when retiring the sortie, including a reflight.
    if (plane && !assembling() && !controlOpen &&
        ((action==Action::spaceCenter && plane->done()) ||
         (action==Action::exitGround && !flightMap) || action==Action::reset ||
         (action==Action::buildPlane && plane->done()))) {
        time.sampleAt(fleet::epoch(*this));
        // A completed flight is no longer an overlay beneath the hangar.
        // Back returns to the center without applying the same offset twice.
        if (action==Action::buildPlane) {
            plane.reset();
            tape={};
            centerOpen=true;
            flightMap=cinematic=false;
        }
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
            if (flightMap && flightTracking.target<0) {
                flightTracking.target=solar::earthIndex;
                flightTracking.labels=tracking.labels;
                flightGuides=guides;
                flightCamera=viewer::tracking::earthPose(*this);
            }
            cinematic=false;
            return;
        }
        if (exploring) exploring=false;
        const bool fromHome=atCenter();
        centerOpen=false;
        if (fromHome) {
            // Re-enter the view the player left. On first opening with a
            // fleet, start at Earth scale where parked ships can be seen.
            if (tracking.target>=0) {
                viewer::tracking::advance(*this,std::chrono::nanoseconds{});
                return;
            }
            if (!fleet.empty() || station || time.run().inFlight()) {
                perform(Action::inner);
                camera=viewer::tracking::earthPose(*this);
                tracking.target=solar::earthIndex;
                tracking.anchor=mapBodies()[solar::earthIndex].position-mapBodies()[0].position;
                camera.offset=tracking.anchor;
                return;
            }
            return perform(Action::inner);
        }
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
    if ((action==Action::mapBase || action==Action::mapEarth) &&
        viewer::tracking::control(*this,action)) return;
    if (flightMap) {
        if (action==Action::exitGround) { flightMap=false; return; }
        if (viewer::tracking::control(*this,action)) return;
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
            if (action!=Action::buildLaunch && action!=Action::practiceLanding && parkedChase) chase=*parkedChase;
            parkedChase.reset();
        }
        return;
    }
    if (airframe || plane) {
        const bool editingPlane=airframe.has_value();
        aviation::perform(*this,action);
        if (editingPlane && !airframe) {
            if (action!=Action::buildLaunch && action!=Action::practiceLanding && parkedChase) chase=*parkedChase;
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
        if (selected==int(solar::earthIndex)) return perform(Action::mapBase);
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
            retainStation();
            time.removeFlight();
            mapVehicle.reset();
            mapPilot.reset();
            shipId=0;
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
            const auto& a=mapBodies()[lunarView::earth];
            const auto& m=mapBodies()[lunarView::moon];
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
            if (lunar) { relativeToEarth=true; relativeToSun=false; details=mapPanel=true; }
            break;
        case Action::ssb: relativeToEarth=false; relativeToSun=false; details=mapPanel=true; break;
        case Action::panel: mapPanel=!mapPanel; break;
        case Action::vectors: details=!mapPanel || !details; mapPanel=true; break;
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
            station.reset();
            fleet.clear();
            nextShip=1;
            kept={};
            mapVehicle.reset();
            mapPilot.reset();
            shipId=0;
            mapStage=0;
            if (lunar) time.changeSpeed(-2); // 2 d/s on the local scale
            break;
        case Action::sun: relativeToEarth=false; relativeToSun=true; details=mapPanel=true; break;
        case Action::zoomIn: viewer::tracking::zoom(*this,-.17); break;
        case Action::zoomOut: viewer::tracking::zoom(*this,.17); break;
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
    if (controlOpen) return missionControl::pick(*this,point,size);
    if (flyingView() && !cinematic) {
        const auto command=history::pick(*this,point,size.width,size.height);
        if (command!=Action::none) return command;
    }
    if (atCenter()) return spaceport::pick(point,size,this);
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
    if (mapPanel && !details && !craftView)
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
    if (controlOpen) return missionControl::draw(*this,size,hovered);
    drawScene(size,hovered);
    if (flyingView() && !cinematic) history::draw(*this,size.width,size.height);
}

void Atlas::drawMap(const View& view,NSSize size) const {
    skyDome(view,size);
    const auto distance=mapCamera().distance;
    if ((flightMap?flightGuides:guides) && distance>.02*au) {
        CGContextSaveGState(context());
        CGContextSetAlpha(context(),std::clamp((distance/au-.02)/.05,0.,1.));
        orbitGuides(*this,view);
        CGContextRestoreGState(context());
    }
    viewer::tracking::draw(*this,view,size);
}

void Atlas::drawScene(NSSize size, Action hovered) const {
    if (atCenter()) {
        landscape::draw(*this,size);
        return spaceport::draw(size,hovered,this);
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
            hud::surface(b.rect,18);
            hud::control(b.rect,{.hot=hovered==b.action,.selected=b.action==Action::flightData && flightData});
            text(b.title,NSMidX(b.rect),NSMidY(b.rect),12,white,.5,false,0,true);
        }
        return;
    }
    const auto view=projection(size);
    if (!plan && !draft) drawMap(view,size);
    if (plan) maneuver::draw(*this,view,size,hovered);
    else if (local()) spacecraft::draw(*this,view,size,hovered);
    const double w=size.width,h=size.height;
    if (editing()) {
        text(plan?@"Maneuver":@"Earth orbit",29,h-82,25,white,0,false,0,true);
        text(calendar(time.flightSeconds()),w-30,h-62,w<850?13:16,white,1,true,0,true);
    } else if (!craftView) {
        const double seconds=time.flightSeconds();
        hud::surface(NSMakeRect(20,71,243,54));
        text(calendar(seconds),34,109,12,white,0,true,0,true);
        text(time.paused()?@"Paused":time.reversing()?@"Rewinding":@"Running",34,92,12,hud::mint,0,false,0,true);
        if (details && mapPanel) text([NSString stringWithFormat:@"JD %.5f",solar::jdTDB+seconds/solar::day],250,92,11,dim,1,true);
        else {
            const auto metres=28.*camera.distance/view.focal;
            NSString* label=metres>1.e10?[NSString stringWithFormat:@"%.2g AU",metres/au]:
                metres>1000?[NSString stringWithFormat:@"%.3g km",metres/1000]:
                [NSString stringWithFormat:@"%.1f m",metres];
            line(123,92,151,92,dim,.92,1.3);
            for (double x:{123.,151.}) line(x,88,x,96,dim,.92);
            text(label,250,92,11,dim,1,true);
        }
    }
    if (!local() && mapPanel) {
        const auto bottom=details?std::max(145.,h-427.):NSMinY(rowRect(9,size))-7;
        hud::surface(NSMakeRect(28,bottom,235,h-112-bottom));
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
                const auto distance=norm(mapBodies()[i].position-mapBodies()[satellite?lunarView::earth:0].position);
                text([NSString stringWithFormat:satellite?@"%.0f km":@"%.3f AU",distance/(satellite?1000.:au)],241,y,11.5,active?white:dim,1,true);
            }
        }
    }
    if (!editing()) transport(time,size,hovered);
    for (auto b : buttons(*this,size)) {
        const bool active=(b.action==Action::lookSun && sunFacing) || (b.action==Action::labels && tracking.labels) ||
                          (b.action==Action::panel && mapPanel) || (b.action==Action::trails && guides) ||
                          b.action==(relativeToEarth?Action::earthOrigin:relativeToSun?Action::sun:Action::ssb);
        const auto x=NSMidX(b.rect),y=NSMidY(b.rect);
        hud::surface(b.rect,NSHeight(b.rect)*.5);
        const auto ink=hud::control(b.rect,{.hot=hovered==b.action,.selected=active,.primary=b.action==Action::spacecraft});
        if (b.action==Action::fit && !editing()) {
            symbol(@"scope",NSMinX(b.rect)+19,y,14,hud::mint);
            text(b.title,x+10,y,12,white,.5,false,0,true);
        } else text(b.title,x,y,12,ink,.5,false,0,true);
    }
}
} // namespace viewer
