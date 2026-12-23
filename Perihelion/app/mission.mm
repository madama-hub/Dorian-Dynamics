#include "mission.hpp"
#include "drawing.hpp"
#include "landscape.hpp"
#include "orbital_flight.hpp"
#include "world.hpp"
#include "lab.hpp"

#include <numbers>

namespace viewer::missionView {
using namespace drawing;
namespace {
using Up=solar::Ascent::Phase;
using Down=solar::EntryFlight::Phase;
constexpr Color mint=0x75edc1, gold=0xffc882, danger=0xff886e, panel=0x091626;

struct Presentation {
    bool ready, done, success, paused;
    int rate;
    double seconds, altitude, speed, vertical, pressure, load, peakQ;
    NSString* phase;
};

Presentation read(const Atlas& a) {
    if (a.ascent) {
        const auto& f=*a.ascent;
        NSString* name=@[@"On the pad",@"First stage",@"Upper stage",@"Coast to apogee",@"Orbit achieved",@"Ascent failed"][int(f.phase)];
        if (f.phase==Up::booster || f.phase==Up::upper)
            name=f.waiting?@"Coasting  ·  Stage empty":[NSString stringWithFormat:@"Stage %d of %zu",f.stage(),f.design.stages.size()];
        return {f.phase==Up::ready,f.done(),f.success(),f.paused,f.rates[f.rate],f.seconds(),f.altitude(),
                f.speed(),f.radialSpeed(),f.dynamicPressure,f.load,f.peakQ,name};
    }
    const auto& f=*a.entry;
    NSString* name=@[@"Deorbit plan",@"Coast to entry",@"Atmospheric entry",@"Parachute descent",@"Touchdown",@"Hard landing"][int(f.phase)];
    return {f.phase==Down::ready,f.done(),f.success(),f.paused,f.rate,f.seconds(),f.height(),
            f.speed(),f.radialSpeed(),f.dynamicPressure,f.load,f.peakQ,name};
}

bool allowed(const Atlas& a) {
    const auto& clock=a.orbital?a.orbital->time:a.time;
    const auto remaining=solar::Timeline::limit/solar::Timeline::ticksPerStep-clock.run().state().steps();
    if (a.ascent) return a.ascent->done() ? remaining>=a.ascent->worldSteps() : remaining>=128;
    return a.entry->valid && remaining>=solar::Timeline::perDay;
}

struct Button { Action action; NSRect rect; NSString* title; };
std::vector<Button> buttons(const Atlas& a, NSSize size,const Presentation& p) {
    const double w=size.width;
    const bool running=!p.ready && !p.done;
    std::vector<Button> result{
        {Action::exitGround,NSMakeRect(w-147,size.height-65,120,36),@"Back   Esc"},
        {Action::reset,NSMakeRect(42,40,96,40),@"Reset   R"},
        {Action::slower,NSMakeRect(152,40,40,40),@"−"},
        {Action::faster,NSMakeRect(272,40,40,40),@"+"}
    };
    if (a.ascent && !running)
        result.push_back({Action::buildRocket,NSMakeRect(w-423,size.height-65,135,36),@"Build rocket   W"});
    if (a.ascent && !p.done)
        result.push_back({Action::toggleGimbal,NSMakeRect(w-213,120,174,29),
                          a.ascent->gimbalEnabled?@"Gimbal on    G":@"Gimbal locked    G"});
    if (a.ascent && p.ready && size.height>=605) {
        result.push_back({Action::bankLeft,NSMakeRect(43,size.height-474,38,28),@"Q −"});
        result.push_back({Action::bankRight,NSMakeRect(192,size.height-474,38,28),@"+ E"});
    } else if (a.ascent && running && a.ascent->stage()<int(a.ascent->design.stages.size()))
        result.push_back({Action::separate,NSMakeRect(w-423,size.height-65,135,36),@"Separate   J"});
    if (a.ascent && running && w>=980)
        result.push_back({Action::groundAuto,NSMakeRect(w-562,size.height-65,128,36),
            a.ascent->autopilot?@"Guidance   A":@"Manual   A"});
    if (running || allowed(a)) {
        const auto label=p.ready?(a.ascent?@"Launch    ↵":@"Deorbit    ↵"):
            p.done?(a.ascent?(p.success?@"Enter orbit   ↵":@"Retry   ↵"):@"Finish   ↵"):
            p.paused?@"Resume   Space":@"Pause   Space";
        result.push_back({running?Action::play:Action::groundLaunch,NSMakeRect(w-206,40,162,40),label});
    }
    return result;
}

void instruments(const Atlas& a, const Presentation& p, NSSize size) {
    double h=size.height, w=size.width;
    const auto color=p.done&&!p.success?danger:mint;
    const auto cx=(w+232)*.5;
    const bool tall=h>655;
    text(@"P E R I H E L I O N",29,h-39,11,cyan,0,false,.65,true);
    text(a.ascent?@"Orbital launch":@"Capsule return",27,h-74,25,white,0,false,0,true);
    text([NSString stringWithFormat:@"T+%02d:%02d:%02d",int(p.seconds)/3600,int(p.seconds)/60%60,int(p.seconds)%60],
         w-167,h-47,15,white,1,true,1,true);
    box(NSMakeRect(26,h-414,221,308),15,panel,.92,.17);
    text(a.entry?@"ABOVE TERRAIN":@"ALTITUDE",43,h-129,10,dim,0,true,1,true);
    auto height=p.altitude>=10000?[NSString stringWithFormat:@"%.2f km",p.altitude/1000]:
                                  [NSString stringWithFormat:@"%.1f m",p.altitude];
    text(height,42,h-158,23,color,0,true,0,true);
    auto row=[&](int i, NSString* name, NSString* value, Color c=white) {
        const double y=h-196-i*29.;
        text(name,43,y,12,dim);
        text(value,231,y,12,c,1,true);
    };
    row(0,@"Speed",[NSString stringWithFormat:@"%.1f m/s",p.speed]);
    row(1,@"Climb rate",[NSString stringWithFormat:@"%+.1f m/s",p.vertical]);
    row(2,@"Load",[NSString stringWithFormat:@"%.2f g",p.load],p.load>5?gold:white);
    row(3,@"Dynamic q",[NSString stringWithFormat:@"%.2f kPa",p.pressure*.001]);
    row(4,@"Peak q",[NSString stringWithFormat:@"%.2f kPa",p.peakQ*.001]);
    if (a.ascent) {
        const auto& f=*a.ascent;
        row(5,@"Stage fuel",[NSString stringWithFormat:@"%.2f t",f.stageFuel()*.001],cyan);
        row(6,@"Thrust",[NSString stringWithFormat:@"%.0f kN",f.thrust*.001]);
        row(7,f.success()?@"Insertion Δv":@"Pitch from up",f.success()?
            [NSString stringWithFormat:@"%.1f m/s",f.insertionDv]:
            [NSString stringWithFormat:@"%.1f°",f.tilt],gold);
        if (p.ready && h>=605) {
            box(NSMakeRect(26,h-487,221,61),12,panel,.92,.17);
            text([NSString stringWithFormat:@"Plane %d°",a.launchInclination],136,h-460,12,white,.5,true);
        } else if (tall) {
            // Trace real height against mission time, including the coast.
            const double b=h-531;
            box(NSMakeRect(26,b,221,105),14,panel,.92,.17);
            text(@"ALTITUDE   /   TIME",42,b+84,10,dim,0,true,1,true);
            line(43,b+18,230,b+18,dim,.4);
            line(43,b+18,43,b+66,dim,.4);
            auto trace=[NSBezierPath bezierPath];
            [trace moveToPoint:{43,b+18}];
            NSPoint end{43,b+18};
            for (std::size_t k=1;k<f.path.size();++k) {
                end={43.+187*k/std::max(1000.,double(f.path.size())),
                    b+18+49*std::clamp((norm(f.path[k])-solar::earthRadius)/320000.,0.,1.)};
                [trace lineToPoint:end];
            }
            [ink(color) setStroke];
            trace.lineWidth=1.6;
            [trace stroke];
            dotAt(end.x,end.y,3.8,color,1);
        }
    } else {
        const auto& f=*a.entry;
        row(5,@"Peak load",[NSString stringWithFormat:@"%.2f g",f.peakLoad],gold);
        row(6,@"Deorbit Δv",f.valid?[NSString stringWithFormat:@"%.1f m/s",std::hypot(f.burn.prograde,f.burn.radial)]:@"—",gold);
        row(7,@"Chute",f.phase==Down::chute || f.success()?@"Open":@"Packed",cyan);
    }
    if (w>=1030 && (a.entry || (a.ascent && !p.ready))) {
        const double heat=a.ascent?a.ascent->heatRate:a.entry->heatRate;
        const double peak=a.ascent?a.ascent->peakHeatRate:a.entry->peakHeatRate;
        const double heatLoad=a.ascent?a.ascent->heatLoad:a.entry->heatLoad;
        box(NSMakeRect(w-226,h-(a.ascent?355:216),200,a.ascent?249:110),14,panel,.90,.16);
        text(@"THERMAL ESTIMATE",w-211,h-129,10,dim,0,true,1,true);
        text([NSString stringWithFormat:@"%.1f kW/m²",heat*.001],w-211,h-157,20,heat>1e5?gold:mint,0,true,0,true);
        text([NSString stringWithFormat:@"Peak   %.1f kW/m²",peak*.001],w-211,h-181,12,white,0,true);
        text([NSString stringWithFormat:@"Load   %.2f MJ/m²",heatLoad*1e-6],w-211,h-200,12,white,0,true);
        if (a.ascent) {
            const auto& f=*a.ascent;
            line(w-211,h-218,w-41,h-218,dim,.4);
            text(f.autopilot?@"GUIDANCE":@"MANUAL",w-211,h-237,10,cyan,0,true,1,true);
            text([NSString stringWithFormat:@"↑ ↓  Throttle  %3.0f%%",100*f.throttle],w-211,h-259,12,white,0,true);
            text([NSString stringWithFormat:@"← →  Pitch  %+6.1f°",f.tilt],w-211,h-280,12,white,0,true);
            text([NSString stringWithFormat:@"Q E  Yaw    %+6.1f°",f.yaw],w-211,h-301,12,white,0,true);
            text([NSString stringWithFormat:@"Z X  Roll   %+6.1f°",f.roll],w-211,h-322,12,white,0,true);
            text([NSString stringWithFormat:@"Rate  %.2f°/s",f.angularRate()],w-211,h-341,11,dim,0,true);
        }
    }
    box(NSMakeRect(cx-197,h-151,394,72),13,panel,.86,.14);
    text(p.phase,cx,h-103,w<900?21:25,color,.5,false,0,true);
    NSString *info=nil;
    if (!allowed(a)) info=a.entry && !a.entry->valid?@"Requires a low orbit suitable for a retrograde burn":@"Too close to the timeline limit";
    else if (a.ascent) {
        const auto& f=*a.ascent;
        switch (f.phase) {
            case Up::ready:
                info=[NSString stringWithFormat:@"Sage Flats   /   %zu stage%@   /   %@   /   %d°",
                      f.design.stages.size(),f.design.stages.size()==1?@"":@"s",f.design.automatic?@"Auto":@"Manual",a.launchInclination];
                break;
            case Up::booster: case Up::upper:
                info=f.waiting?@"Fuel depleted   ·   Press J for the next stage":
                    [NSString stringWithFormat:@"%@   /   %@ staging   /   %d° plane",f.autopilot?@"Guided":@"Manual",
                     f.design.automatic?@"Automatic":@"Manual",a.launchInclination];
                break;
            case Up::coast: info=@"Engines off   ·   Waiting for circularization"; break;
            case Up::orbit: info=@"Transfer position and velocity to the Solar System"; break;
            case Up::failed: info=[NSString stringWithUTF8String:f.reason]; break;
        }
    } else {
        switch (a.entry->phase) {
            case Down::ready: info=@"Target perigee 20 km   ·   Automatic parachute"; break;
            case Down::coast: info=@"Coasting toward the 120 km entry interface"; break;
            case Down::entry: info=@"Drag slows the capsule in the lower atmosphere"; break;
            case Down::chute: info=@"Canopy deployed   ·   Target 10 m/s or less"; break;
            case Down::landed: info=@"Capsule recovered   ·   Finish to retire the flight"; break;
            case Down::crashed: info=@"Touchdown above limits   ·   Reset to retry"; break;
        }
    }
    if (a.ascent && a.ascent->stress.failed())
        info=[NSString stringWithFormat:@"%@ exceeded its load limit",lab::member(a.ascent->stress)];
    text(info,cx,h-133,w<960?12:14,white,.5);
    if (a.ascent) {
        const auto& f=*a.ascent;
        const double left=w-226;
        const bool condensed=w>=1030 && h<611 && !p.ready;
        // On short windows leave room for the manual control legend above.
        const auto x=condensed?left-213:left;
        const auto y=condensed?118.:154.;
        box(NSMakeRect(x,y,200,101),12,panel,.95,.15);
        const double cx=x+36,cy=y+69;
        dotAt(cx,cy,22,dim,.48);
        dotAt(cx,cy,21,sky,1);
        line(cx-21,cy,cx+21,cy,dim,.45);
        line(cx,cy-21,cx,cy+21,dim,.45);
        const auto& d=f.deflection;
        dotAt(cx+21*d.gimbalY/f.gimbalLimit,cy+21*d.gimbalZ/f.gimbalLimit,3.8,
              f.gimbalEnabled?mint:gold,1.);
        text([NSString stringWithFormat:@"Y  %+.2f°",d.gimbalY],x+79,cy+9,12,white,0,true);
        text([NSString stringWithFormat:@"Z  %+.2f°",d.gimbalZ],x+79,cy-10,12,white,0,true);
        lab::stressGauge(f.stress,x+14,y+13,172);
    }
}

} // namespace

void draw(const Atlas& a, NSSize size, Action hovered) {
    if (a.orbital && !a.entry) return orbitalFlight::draw(a,size,hovered);
    const auto p=read(a);
    landscape::draw(a,size);
    instruments(a,p,size);
    const auto w=size.width;
    box(NSMakeRect(26,21,w-52,79),15,panel,.97,.18);
    text([NSString stringWithFormat:@"%d×",p.rate],232,60,15,white,.5,true,0,true);
    const auto info=p.done?
        (a.entry?@"Finish removes this flight":!p.success?@"Orbit missed":
         a.time.run().flight()?@"Replaces existing flight":
         a.time.currentTicks()<a.time.latestTicks()?@"Clears later history":@"Keep the insertion state"):
        p.ready?(a.ascent?@"Guided ascent":@"Guided return"):p.paused?@"Paused":@"In flight";
    if (a.ascent && !p.ready && !p.done) {
        const auto loads=a.ascent->loads();
        text([NSString stringWithFormat:@"Thrust torque  %.2f kN·m",norm(loads.thrustMoment)*.001],
             333,70,12,cyan,0,true);
        text([NSString stringWithFormat:@"Aero torque    %.2f kN·m",norm(loads.aeroMoment)*.001],
             333,49,12,white,0,true);
    } else {
        text(info,333,70,w<880?11:13,p.done?gold:white,0,false,0,true);
        text(@"S / F   Change speed",333,49,11,dim);
    }
    if (w>=955 && a.ascent) {
        auto& f=*a.ascent;
        auto& s=f.design.stages[f.stage()-1];
        const auto stage=f.stage()-1;
        const double fraction=f.stageFuel()/f.design.stageCapacity(stage);
        const bool extra=f.design.stageThrust(stage)>s.thrust();
        NSString* label=extra?[NSString stringWithFormat:@"Stage %d fuel   ·   %.0f%%",stage+1,100*fraction]:
            [NSString stringWithFormat:@"%d × %s   ·   %.0f%%",s.engines,solar::engines[s.engine].name,100*fraction];
        text(label,
             w-235,71,12,white,1,true);
        box(NSMakeRect(w-399,46,164,6),3,dim,.32);
        if (fraction>0) box(NSMakeRect(w-399,46,164*fraction,6),3,fraction>.1?mint:gold,1.);
    }
    if (w>=1270) text(@"Drag · Scroll · C  Center · H  HUD",w*.5+22,60,12,dim,.5);
    for (const auto& b:buttons(a,size,p)) {
        const bool primary=b.action==Action::groundLaunch || b.action==Action::play;
        box(b.rect,8,primary?mint:b.action==hovered?0x39516c:0x18283d,1,.17);
        text(b.title,NSMidX(b.rect),NSMidY(b.rect),13,primary?sky:white,.5,false,0,true);
    }
}

Action pick(const Atlas& a, NSPoint point, NSSize size) {
    if (a.orbital && !a.entry) return orbitalFlight::pick(a,point,size);
    for (const auto& b:buttons(a,size,read(a))) if (NSPointInRect(point,b.rect)) return b.action;
    return Action::none;
}

void advance(Atlas& a, std::chrono::nanoseconds elapsed) {
    if (a.ascent) {
        a.ascent->advance(elapsed);
        if (a.ascent->success()) orbitalFlight::insert(a);
        else if (a.ascent->done()) a.cinematic=false;
    } else if (a.entry) {
        a.entry->advance(elapsed);
        if (a.entry->done()) a.cinematic=false;
    }
    else if (a.orbital) orbitalFlight::advance(a,elapsed);
}

void perform(Atlas& a, Action action) {
    if (a.orbital && !a.entry) return orbitalFlight::perform(a,action);
    if (action==Action::reset) a.cinematic=false;
    // Surface missions are provisional. Back restores the exact original
    // orbit and playhead, even after a complete ascent or descent.
    if (action==Action::exitGround) {
        a.entry.reset();
        a.ascent.reset();
        return;
    }
    const auto p=read(a);
    if (a.ascent && action==Action::toggleGimbal) {
        a.ascent->setGimbal(!a.ascent->gimbalEnabled);
        return;
    }
    if (a.ascent && action==Action::separate) {
        a.ascent->separate();
        return;
    }
    if (a.ascent && p.ready && (action==Action::bankLeft || action==Action::bankRight)) {
        a.launchInclination=std::clamp(a.launchInclination+(action==Action::bankLeft?-5:5),0,180);
        return;
    }
    if (a.ascent && !p.ready && !p.done) {
        auto& f=*a.ascent;
        switch (action) {
            case Action::steerLeft:  return f.adjust(0,-2);
            case Action::steerRight: return f.adjust(0,2);
            case Action::bankLeft:   return f.adjust(0,0,-2);
            case Action::bankRight:  return f.adjust(0,0,2);
            case Action::rollLeft:   return f.adjust(0,0,0,-5);
            case Action::rollRight:  return f.adjust(0,0,0,5);
            case Action::throttleUp: return f.adjust(.05,0);
            case Action::throttleDown: return f.adjust(-.05,0);
            case Action::groundAuto: return f.setAutopilot(!f.autopilot);
            case Action::abortAscent: return f.abort();
            default: break;
        }
    }
    if (action==Action::reset) {
        if (a.ascent) a.ascent.emplace(a.design);
        else orbitalFlight::beginEntry(a);
        return;
    }
    if (action==Action::slower || action==Action::faster) {
        const int sign=action==Action::faster?1:-1;
        if (a.ascent) {
            auto& f=*a.ascent;
            f.rate=std::clamp(f.rate+sign,0,int(f.rates.size()-1));
        } else {
            auto& f=*a.entry;
            f.rate=std::clamp(sign==1?f.rate*2:f.rate/2,f.rates.front(),f.rates.back());
        }
        return;
    }
    if (action==Action::play && !p.ready && !p.done) {
        if (a.ascent) a.ascent->paused=!p.paused;
        else a.entry->paused=!p.paused;
        return;
    }
    if (action!=Action::groundLaunch || !allowed(a)) return;
    if (p.ready) {
        if (a.ascent) {
            a.ascent->planeDegrees=a.launchInclination;
            a.ascent->terrain=[](perihelion::Vec3 up) { return world::height(solar::earthIndex,up); };
            a.ascent->launch();
        } else {
            const auto state=solar::burnNow(a.entry->state,a.entry->burn);
            if (state) a.entry->launch(*state);
        }
    } else if (p.done && a.ascent) {
        if (!p.success) { a.ascent.emplace(a.design); return; }
        if (orbitalFlight::insert(a)) orbitalFlight::perform(a,Action::keepOrbit);
    } else if (p.done && a.entry) {
        auto& world=a.orbital?a.orbital->time:a.time;
        if (!world.finishReturn(p.seconds)) return;
        if (a.orbital) a.time=std::move(a.orbital->time);
        a.orbital.reset();
        a.mapVehicle.reset();
        a.ground.reset();
        a.entry.reset();
        a.perform(Action::lunar);
    }
}

NSString* description(const Atlas& a) {
    if (a.orbital && !a.entry) return orbitalFlight::description(a);
    const auto p=read(a);
    return [NSString stringWithFormat:@"%@, %@, altitude %.1f m, speed %.1f m/s, %.1f seconds, %d times speed",
            a.ascent?@"Launch":@"Return",p.phase,p.altitude,p.speed,p.seconds,p.rate];
}
} // namespace viewer::missionView
