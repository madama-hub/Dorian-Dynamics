#include "flight_map.hpp"
#include "drawing.hpp"
#include "lunar.hpp"
#include "tracking.hpp"
#include "earth.hpp"
#include "fleet.hpp"
#include "hud.hpp"

namespace viewer::flightMap {
using namespace drawing;
namespace {
using lunarView::unit;
constexpr double R=solar::earthRadius;
constexpr Color panel=0x0b1626,mint=0x71edbf,gold=0xffc674,coral=0xff917d;

struct Sample {
    perihelion::Tracer state;
    NSString* phase;
    double seconds,rate;
    bool ready,paused,done,local=false;
};

// Use the same substep playhead for the launch frame, map bodies and markers.
// The fractional drawing sample never changes which flight actions are legal.
double ascentTime(const Atlas& a) {
    return a.ascentElapsed()+a.ascent->displayRemainder();
}
double entryTime(const solar::EntryFlight& f) {
    return f.done() || f.phase==solar::EntryFlight::Phase::ready?f.seconds():f.elapsedNs()*1.e-9;
}

// Ground hops start at the rocket pad and point east. The runway has a
// separate surveyed origin and points north.
Sample hop(const solar::Ground& f) {
    const Vec3 base{R,f.x,-f.z},horizontal{0,f.vx,-f.vz};
    const auto up=unit(base);
    const auto v=f.vy*up+((R+f.y)/norm(base))*(horizontal-dot(horizontal,up)*up);
    return {{(R+f.y)*up,v},@"Hop range",f.seconds(),f.rates[f.rate],
            f.phase==solar::Ground::Phase::ready,f.paused,f.done(),true};
}

Sample read(const Atlas& a) {
    if (a.ascent) {
        const auto& f=*a.ascent;
        using Phase=solar::Ascent::Phase;
        const bool ready=f.phase==Phase::ready;
        if (const auto* part=a.followedPiece()) {
            const auto index=part-f.debris.pieces.data();
            const auto state=!part->landed && f.displayRemainder()>0. ?
                f.displayDebris().pieces[index].state:part->state;
            return {solar::earth::inertial(state,earthTime(a),a.launchInclination),
                    part->landed?@"Debris on ground":@"Detached body",ascentTime(a),
                    double(f.rates[f.rate]),false,f.paused,f.done() && !a.debrisRunning()};
        }
        NSString* title=ready?@"Launchpad":f.done()?@"Ascent ended":f.phase==Phase::coast?@"Coasting":
            [NSString stringWithFormat:@"Ascent   /   Stage %d",f.stage()];
        return {solar::earth::inertial(f.displayPose().state,earthTime(a),a.launchInclination),title,ascentTime(a),
                double(f.rates[f.rate]),ready,f.paused,f.done() && !a.debrisRunning()};
    }
    if (a.entry) {
        const auto& f=*a.entry;
        const bool ready=f.phase==solar::EntryFlight::Phase::ready;
        const auto displayed=f.displaySample();
        return {displayed.state,ready?@"Deorbit ready":f.done()?@"Descent ended":@"Capsule return",
                displayed.seconds(),double(f.rate),ready,f.paused,f.done()};
    }
    if (a.orbital) {
        const auto& f=*a.orbital;
        return {f.time.displayCraft(),@"Orbital coast",f.seconds(),double(f.rate()),false,f.paused,
                f.time.run().flight()->landed()};
    }
    if (a.plane) {
        const auto& f=*a.plane;
        return {solar::earth::inertial(f.earthFixed(),earthTime(a)),@"Aircraft",f.seconds(),
                f.rates[f.rate],f.phase==solar::PlaneFlight::Phase::ready,f.paused,f.done(),true};
    }
    auto projected=hop(*a.ground);
    projected.state=solar::earth::inertial(projected.state,earthTime(a));
    return projected;
}

// Clip each segment before projection. A close camera can straddle the
// orbital plane, where projecting both endpoints would produce infinities.
bool behind(const View& v,Vec3 p) {
    const auto d=p-v.eye;
    const auto t=std::clamp(-dot(v.eye,d)/std::max(1.,dot(d,d)),0.,1.);
    return norm(v.eye+t*d)<R-.001;
}

void curve(const View& v,const Points& points,Color color,NSSize size) {
    if (points.size()<2) return;
    auto front=[NSBezierPath bezierPath],back=[NSBezierPath bezierPath];
    auto p=v.project(points.front());
    for (size_t i=1;i<points.size();++i) {
        const auto q=v.project(points[i]);
        if (p.depth>.25 && q.depth>.25) {
            double lo=0,hi=1;
            const auto dx=q.x-p.x,dy=q.y-p.y;
            auto clip=[&](double u,double d,double edge) {
                if (!d) return u>=0 && u<=edge;
                const auto a=-u/d,b=(edge-u)/d;
                lo=std::max(lo,std::min(a,b));
                hi=std::min(hi,std::max(a,b));
                return lo<hi;
            };
            if (clip(p.x,dx,size.width) && clip(p.y,dy,size.height)) {
                auto path=behind(v,points[i])?back:front;
                [path moveToPoint:{p.x+lo*dx,p.y+lo*dy}];
                [path lineToPoint:{p.x+hi*dx,p.y+hi*dy}];
            }
        }
        p=q;
    }
    const CGFloat dash[]={4,4};
    [back setLineDash:dash count:2 phase:0];
    for (auto path:{back,front}) {
        path.lineWidth=path==front?3.5:2.5;
        [ink(sky,.48) setStroke]; [path stroke];
        path.lineWidth=path==front?1.9:1.15;
        [ink(color,path==front?.95:.53) setStroke]; [path stroke];
    }
}

NSString* distance(double m) {
    if (std::abs(m)<1000) return [NSString stringWithFormat:@"%.0f m",m];
    if (std::abs(m)>=1.e10) return [NSString stringWithFormat:@"%.3g AU",m/solar::auMeters];
    return [NSString stringWithFormat:std::abs(m)>1e8?@"%.3g km":@"%.1f km",m/1000];
}
using Button=tracking::MapButton;
std::vector<Button> buttons(const Atlas& a,const Sample& s,NSSize size) {
    const auto w=size.width,h=size.height;
    const double y=h-64;
    std::vector<Button> list{
        {Action::spacecraft,NSMakeRect(155,y,95,38),
         a.flightTracking.target==tracking::vehicleId && (a.orbitalPilot() || a.plane)?@"Inspect":@"Vehicle"},
        {Action::orbitalMap,NSMakeRect(256,y,104,38),@"Flight   M"},
        {Action::fit,NSMakeRect(23,24,76,34),@"Earth"},
        {a.flightTracking.target==tracking::siteId?Action::mapEarth:Action::mapBase,
            NSMakeRect(w>=910?366:20,w>=910?y:y-43,110,38),
            a.flightTracking.target==tracking::siteId?@"Earth orbit":@"Sage Flats"}
    };
    for (auto item:tracking::tools(size)) list.push_back(item);
    if (!s.done) {
        list.push_back({Action::slower,NSMakeRect(w*.5-95,24,36,34),@"−"});
        list.push_back({s.ready?Action::groundLaunch:Action::play,NSMakeRect(w*.5-55,24,110,34),
            s.ready?(a.entry?@"Deorbit":a.plane?@"Take off":@"Launch"):
                [NSString stringWithFormat:@"%@   %g×",s.paused?@"Resume":@"Menu",s.rate]});
        list.push_back({Action::faster,NSMakeRect(w*.5+59,24,36,34),@"+"});
    }
    if (a.recoveryStage() && !a.transferActive()) {
        list.push_back({Action::switchStage,NSMakeRect(w-165,66,141,34),a.pilotingBooster()?@"Upper stage":@"Pilot booster"});
    } else if (a.ascent && !a.ascent->debris.pieces.empty()) {
        list.push_back({Action::cycleDebris,NSMakeRect(w-165,66,141,34),@"Cycle debris"});
    }
    if (a.orbital && !a.entry && !a.pilotingBooster()) {
        if (a.orbitalPilot())
            list.push_back({Action::missionControl,NSMakeRect(23,110,142,34),@"Mission Control"});
        if (a.transferActive()) {
            list.push_back({Action::cancelTransfer,NSMakeRect(w-177,24,153,34),@"Abort transfer"});
            return list;
        }
        if (a.orbitalPilot() && a.orbital->pilot.dock.active) {
            const auto& d=a.orbital->pilot.dock;
            list.push_back({Action::serviceModule,NSMakeRect(w-177,24,153,34),
                            d.joined?@"Undock":d.assist?@"Cancel approach":@"Auto approach"});
            if (d.station && d.joined && !d.release && !a.tape.play && a.tape.now>=a.tape.end &&
                a.orbital->vehicle->module) {
                const auto name=solar::Assembly::label(a.orbital->vehicle->module);
                list.push_back({Action::installModule,NSMakeRect(w-177,a.recoveryStage()?108:66,153,34),
                                [NSString stringWithFormat:@"Install %s",name]});
            }
            return list;
        }
        if (!s.done && a.orbitalPilot() && a.stationState()) {
            const auto row=a.recoveryStage()?108:66;
            const auto port=a.station->selected;
            if (port>=0) {
                list.push_back({Action::stationTransfer,NSMakeRect(w-177,row,153,34),@"Rendezvous   O"});
                if (a.freePorts()>1) {
                    list.push_back({Action::previousPort,NSMakeRect(w-177,row+42,34,34),@"‹"});
                    list.push_back({Action::nextPort,NSMakeRect(w-58,row+42,34,34),@"›"});
                }
            }
            list.push_back({Action::panel,NSMakeRect(w-139,row+42,77,34),
                            port>=0?[NSString stringWithUTF8String:solar::Assembly::name(port)]:@"Full"});
        }
        if (!s.done) list.push_back({Action::planBurn,NSMakeRect(w-236,24,101,34),@"Plan burn"});
        const auto deploy=a.carryingStation() && !a.station;
        if (!deploy || !s.done)
            list.push_back({deploy?Action::deployStation:Action::keepOrbit,NSMakeRect(w-129,24,105,34),
                            deploy?@"Deploy station":@"Keep orbit"});
    }
    return list;
}
} // namespace

const solar::Timeline& clock(const Atlas& a) { return a.orbital?a.orbital->time:a.time; }

double earthTime(const Atlas& a) {
    const auto& t=clock(a);
    if (a.ascent && !a.orbital && !a.entry) return t.run().state().steps()*t.run().state().step_seconds()+ascentTime(a);
    return t.flightSeconds()+(a.entry?entryTime(*a.entry):a.orbital?0.:
        a.plane?a.plane->seconds():a.ground?a.ground->seconds():0.);
}

const Bodies& bodies(const Atlas& a) {
    // This is a read-only sample from the authoritative solar integrator.
    // Carry only the Verlet force cache between frames. Seeking backwards
    // or crossing insertion replaces the anchor from the actual timeline.
    const auto& t=clock(a);
    const auto& initial=t.run().state();
    const double dt=initial.step_seconds();
    const double fraction=(t.currentTicks()%solar::Timeline::ticksPerStep)*
                           (dt/solar::Timeline::ticksPerStep);
    const double elapsed=a.entry?fraction+entryTime(*a.entry):a.orbital?fraction:
                         a.ascent?ascentTime(a):a.plane?fraction+a.plane->seconds():
                         a.ground?fraction+a.ground->seconds():fraction;
    if (elapsed<=0.) return initial.bodies();
    struct SampleCache {
        std::optional<perihelion::Simulation> whole;
        std::uint64_t anchor=0;
        Bodies start,partial;
        double last=-1;
    };
    static thread_local SampleCache cache;
    const auto steps=std::uint64_t(elapsed/dt);
    const auto goal=initial.steps()+steps;
    if (!cache.whole || initial.steps()!=cache.anchor || initial.bodies()!=cache.start ||
        goal<cache.whole->steps()) {
        cache.anchor=initial.steps();
        cache.start=initial.bodies();
        cache.whole=initial;
        cache.last=-1;
    }
    while (cache.whole->steps()<goal) cache.whole->step();
    const double sub=elapsed-steps*dt;
    if (sub<=1.e-10) return cache.whole->bodies();
    if (elapsed!=cache.last) {
        perihelion::Simulation tail(cache.whole->bodies(),sub);
        tail.step();
        cache.partial=tail.bodies();
        cache.last=elapsed;
    }
    return cache.partial;
}

perihelion::Tracer vehicle(const Atlas& a) { return read(a).state; }
perihelion::Tracer booster(const Atlas& a) {
    if (const auto* b=a.recoveryStage()) {
        const auto state=a.ascent?a.ascent->displayBooster().state:b->state;
        return solar::earth::inertial(state,earthTime(a),a.launchInclination);
    }
    return vehicle(a);
}

void paths(const Atlas& a,const View& view,NSSize size,std::vector<NSRect> occupied) {
    auto v=view;
    const auto& earth=a.mapBodies()[solar::earthIndex];
    v.eye=v.eye-earth.position;
    if (norm(v.eye)>v.focal*R*.4) return;
    // Both paths share the Earth-relative frame. A parked station may be
    // the only vehicle in the system between launches.
    if (!a.stationJoined() && a.stationState())
        curve(v,a.stationArc().path,tracking::stationColor,size);
    // A parked craft has no future control inputs. Its coast samples on
    // fixed world boundaries are identical until the next boundary. Cache
    // those vertices while still starting each polyline at the live fix.
    struct Track {
        int id=0;
        std::uint64_t since=0,step=0;
        perihelion::Tracer anchor{};
        std::optional<solar::Burn> burn;
        bool zonal=false;
        Points path;
    };
    static thread_local std::vector<Track> cache;
    cache.resize(a.fleet.size());
    for (int i=0;i<int(a.fleet.size());++i) {
        const auto& ship=a.fleet[i];
        if (ship.flight.pilot.dock.joined) continue;
        const auto state=fleet::sample(a,ship);
        if (!state) continue;
        const auto& time=ship.flight.time;
        const auto& flight=*time.run().flight();
        const auto step=time.run().state().steps();
        const auto last=flight.burns.empty()?std::optional<solar::Burn>{}:flight.burns.back();
        auto& t=cache[i];
        if (t.id!=ship.id || t.anchor!=flight.state || t.since!=ship.since ||
            t.step!=step || t.burn!=last || t.zonal!=flight.zonal) {
            t={ship.id,ship.since,step,flight.state,last,flight.zonal,time.forecast().path};
        }
        if (!t.path.empty()) t.path[0]=state->position;
        const bool focus=a.mapTracking().target==tracking::fleetBase+i;
        CGContextSaveGState(context());
        CGContextSetAlpha(context(),focus?.98:.44);
        curve(v,t.path,focus?mint:tracking::parkedColor,size);
        CGContextRestoreGState(context());
    }
    if (!a.flightMap && !a.time.run().inFlight()) return;
    const auto sample=a.flightMap?read(a):Sample{a.time.displayCraft(),@"Spacecraft",0,1,false,
                                                 a.time.paused(),a.time.run().flight()->landed()};
    auto track=[&](Sample s,Color color,bool active,bool orbital) {
        if (s.local || s.done || s.ready) return;
        // A live orbit resumes from its exact timeline anchor. During thrust
        // or descent, show the gravity-only continuation from the current fix.
        const auto g=orbital?clock(a).forecast():solar::coastArc(s.state,a.mapBodies());
        curve(v,g.path,color,size);
        if (!active || !a.mapTracking().labels || norm(v.eye)>v.focal*R/85.) return;
        auto mark=[&](const std::optional<Vec3>& p,NSString* title) {
            if (!p) return;
            const auto k=v.project(*p);
            if (k.depth<=1. || k.x<55 || k.x>size.width-55 || k.y<111 || k.y>size.height-99) return;
            // Stage names, body labels and the vehicle marker always have
            // priority, especially when both vehicles are near apogee.
            const auto used=[&](NSRect r) {
                return std::any_of(occupied.begin(),occupied.end(),
                    [&](NSRect other){return bool(NSIntersectsRect(r,other));});
            };
            if (used(NSMakeRect(k.x-5,k.y-5,10,10))) return;
            const auto margin=a.mapPanel?278.:12.;
            const auto field=a.flightMap?NSMakeRect(12,109,size.width-24,size.height-204):
                                         NSMakeRect(margin,146,size.width-margin-12,size.height-226);
            for (NSPoint delta:{NSPoint{0,18},NSPoint{0,-18},NSPoint{68,0},NSPoint{-68,0}}) {
                const auto badge=NSMakeRect(k.x+delta.x-53,k.y+delta.y-10,106,20);
                if (!NSContainsRect(field,badge) || used(badge)) continue;
                occupied.push_back(NSInsetRect(badge,-4,-4));
                dotAt(k.x,k.y,3.8,color,.95);
                box(badge,9,panel,.86);
                text([NSString stringWithFormat:@"%@  %@",title,distance(norm(*p)-R)],
                     NSMidX(badge),NSMidY(badge),11,color,.5,true);
                break;
            }
        };
        mark(g.ap,@"Ap"); mark(g.pe,@"Pe");
    };
    if (a.flightMap && a.ascent && !a.followedPiece()) {
        Points history;
        const auto start=earthTime(a)-ascentTime(a);
        for (auto p:a.ascent->path) {
            const auto time=start+std::min(double(history.size()),a.ascent->seconds());
            history.push_back(solar::earth::rotate(solar::launchFrame(p,a.launchInclination),time));
        }
        history.push_back(sample.state.position);
        curve(v,history,gold,size);
    }
    if (a.flightMap && a.recoveryStage()) {
        auto other=sample;
        other.state=booster(a);
        other.done=a.recoveryStage()->done();
        track(other,coral,a.pilotingBooster(),false);
    }
    track(sample,mint,!a.pilotingBooster(),!a.flightMap || (a.orbital && !a.entry));
}

void draw(const Atlas& a,NSSize size,Action hovered) {
    const auto view=a.projection(size);
    a.drawMap(view,size);
    const auto s=read(a);
    const auto [r,v]=a.pilotingBooster()?booster(a):s.state;
    const auto w=size.width,h=size.height;
    const auto focus=a.flightTracking.target;
    NSString* followed=tracking::title(a,focus);
    hud::surface(NSMakeRect(20,h-64,129,38));
    symbol(@"scope",39,h-45,14,hud::mint);
    text(followed,95,h-45,12,white,.5,false,0,true);
    const auto seconds=static_cast<long long>(s.seconds+1.e-7);
    text([NSString stringWithFormat:@"T+%02lld:%02lld",seconds/60,seconds%60],111,41,12,dim,0,true);
    NSString* proximity=nil;
    auto proximityColor=tracking::stationColor;
    if (a.orbitalPilot() && a.orbital->pilot.dock.active && !a.orbital->pilot.dock.station && !a.pilotingBooster()) {
        const auto& d=a.orbital->pilot.dock;
        const auto earth=a.mapBodies()[solar::earthIndex].position;
        const auto bus=view.project(earth+s.state.position);
        const auto module=view.project(earth+s.state.position+d.d);
        if (!d.joined && module.depth>0 && bus.depth>0 &&
            std::hypot(module.x-bus.x,module.y-bus.y)>16) {
            dotAt(module.x,module.y,4,gold,.95);
            if (a.flightTracking.labels) text(@"Module",module.x,module.y+14,11,gold,.5);
        }
        proximity=d.joined?@"Docked":[NSString stringWithFormat:@"Module   ·   %@",distance(norm(d.d))];
        proximityColor=gold;
    } else if (a.stationJoined() && !a.pilotingBooster()) {
        proximity=hovered==Action::installModule?@"Permanent · carrier retires":
            [NSString stringWithFormat:@"Docked   ·   %s",solar::Assembly::name(a.orbital->pilot.dock.socket)];
    } else if (const auto station=a.stationState()) {
        const auto range=distance(norm(station->position-r));
        if (a.transferActive()) {
            const auto time=(a.orbital->pilot.transfer.remaining+999999999)/1000000000;
            proximity=[NSString stringWithFormat:@"%s  %@  ·  %02llu:%02llu:%02llu",
                       solar::Assembly::name(a.orbital->pilot.dock.socket),range,time/3600,time/60%60,time%60];
        } else proximity=[NSString stringWithFormat:@"Station   ·   %@",range];
    }
    if (proximity) {
        box(NSMakeRect(w*.5-127,110,254,27),13,panel,.96,.14);
        text(proximity,w*.5,123,12,proximityColor,.5,true);
    }
    const auto scale=a.flightCamera.distance/view.focal;
    const auto decade=std::pow(10.,std::floor(std::log10(114*scale)));
    const auto length=decade*(114*scale>=5*decade?5:114*scale>=2*decade?2:1);
    line(30,85,30+length/scale,85,dim,.9,1.4);
    for (auto x:{30.,30.+length/scale}) line(x,81,x,89,dim,.9,1.4);
    text(distance(length),42+length/scale,85,11,white,0,true);
    box(NSMakeRect(w*.5-127,70,254,31),15,panel,.85,.14);
    text([NSString stringWithFormat:@"%@   ·   %.1f m/s",distance(a.plane?a.plane->height():norm(r)-R),
         a.plane?a.plane->speed():norm(v)],w*.5,85,12,
         a.pilotingBooster()?coral:mint,.5,true,0,true);
    for (auto& b:buttons(a,s,size)) {
        const auto& rect=b.rect;
        const bool active=(b.action==Action::labels && a.flightTracking.labels) ||
            (b.action==Action::trails && a.flightGuides) || b.action==Action::orbitalMap ||
            b.action==Action::installModule;
        const bool arrow=b.action==Action::nextPort || b.action==Action::previousPort;
        hud::surface(rect,NSHeight(rect)*.5);
        const auto color=hud::control(rect,{.hot=b.action==hovered && b.action!=Action::panel,
            .selected=active,.primary=b.action==Action::installModule || b.action==Action::stationTransfer});
        text(b.title,NSMidX(rect),NSMidY(rect),arrow?21:12,color,.5,false,0,true);
    }
}

Action pick(const Atlas& a,NSPoint location,NSSize size) {
    for (auto& b:buttons(a,read(a),size))
        if (NSPointInRect(location,b.rect)) return b.action;
    return tracking::pick(a,a.projection(size),size,location);
}
} // namespace viewer::flightMap
