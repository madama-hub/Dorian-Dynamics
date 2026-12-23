#include "mission.hpp"
#include "drawing.hpp"
#include "landscape.hpp"
#include "orbital_flight.hpp"
#include "world.hpp"
#include "lab.hpp"
#include "atmosphere.hpp"

#include <numbers>

namespace viewer::missionView {
using namespace drawing;
namespace {
using Up=solar::Ascent::Phase;
using SAS=solar::Ascent::SAS;
using Down=solar::EntryFlight::Phase;
constexpr Color mint=0x75edc1, gold=0xffc882, danger=0xff886e, panel=0x091626;

NSString* steering(const solar::Ascent& f) {
    if (f.autopilot) return @"SAS · Guided";
    if (f.sas==SAS::direct) return @"SAS off · Direct";
    if (f.sas==SAS::free) return @"Rate control";
    return f.sas==SAS::hold?@"SAS · Hold":@"SAS · Prograde";
}

NSString* partName(const solar::Fragment& piece) {
    using K=solar::Fragment::Kind;
    switch (piece.kind) {
        case K::spent: return [NSString stringWithFormat:@"Spent stage %d",piece.stage+1];
        case K::attachment: return [NSString stringWithFormat:@"Part %d.%d",piece.group+1,piece.copy+1];
        case K::engines: return @"Engine cluster";
        case K::upper: return @"Upper stack";
        case K::core: return @"Broken core";
    }
}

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
        if (const auto* part=a.followedPiece()) {
            const auto v=part->state.velocity,r=part->state.position;
            const double vertical=(r.x*v.x+r.y*v.y+r.z*v.z)/norm(r);
            return {false,f.done(),f.success(),f.paused,f.rates[f.rate],f.seconds()+f.debris.elapsed,
                    part->altitude(),part->speed(),vertical,solar::atmosphere::pressure(part->altitude(),part->speed()),
                    0,0,partName(*part)};
        }
        return {f.phase==Up::ready,f.done(),f.success(),f.paused,f.rates[f.rate],f.seconds()+f.debris.elapsed,f.altitude(),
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
    result.push_back({Action::flightData,NSMakeRect(143,size.height-142,91,26),
                      a.flightData?@"Flight   I":@"Air data   I"});
    if (a.ascent && !p.done) {
        result.push_back({Action::toggleGimbal,NSMakeRect(w-226,117,200,29),
                          a.ascent->gimbalEnabled?@"Gimbal on    G":@"Gimbal locked    G"});
        result.push_back({Action::cycleSas,NSMakeRect(w-226,152,200,29),
                          [NSString stringWithFormat:@"%@    T",steering(*a.ascent)]});
    }
    if (a.ascent && !a.ascent->debris.pieces.empty()) {
        result.push_back({Action::cycleDebris,NSMakeRect(w-226,p.done?117:326,200,29),
                          [NSString stringWithFormat:@"Cycle bodies  ·  %zu    ⇥",
                           a.ascent->debris.pieces.size()+!a.ascent->debris.broken()]});
    }
    if (a.ascent && p.ready && size.height>=605) {
        result.push_back({Action::bankLeft,NSMakeRect(43,size.height-474,38,28),@"Q −"});
        result.push_back({Action::bankRight,NSMakeRect(192,size.height-474,38,28),@"+ E"});
    } else if (a.ascent && running && a.ascent->stage()<int(a.ascent->design.stages.size()))
        result.push_back({Action::separate,NSMakeRect(w-423,size.height-65,135,36),@"Separate   J"});
    if (a.ascent && running && w>=980)
        result.push_back({Action::groundAuto,NSMakeRect(w-562,size.height-65,128,36),
            a.ascent->autopilot?@"Guidance   A":@"Manual   A"});
    if (a.debrisRunning() && p.done)
        result.push_back({Action::play,NSMakeRect(w-206,40,162,40),p.paused?@"Resume   Space":@"Pause   Space"});
    else if (running || allowed(a)) {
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
    const auto cx=w>=1030?w*.5+10:(w+232)*.5;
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
    const auto* part=a.followedPiece();
    const double z=a.entry?a.entry->altitude():p.altitude;
    const auto air=solar::atmosphere::sample(z);
    const bool continuum=z<=86000.;
    const double mach=p.speed/air.soundSpeed;
    const auto machLabel=continuum?[NSString stringWithFormat:@"Mach %.2f",mach]:@"Speed";
    row(0,machLabel,[NSString stringWithFormat:@"%.1f m/s",p.speed],continuum && mach>=.8 && mach<=1.2?gold:white);
    if (!a.flightData) row(1,@"Climb rate",[NSString stringWithFormat:@"%+.1f m/s",p.vertical]);
    if (a.flightData) {
        row(1,@"Temperature",continuum?[NSString stringWithFormat:@"%.1f K",air.temperature]:@"—");
        row(2,@"Sound speed",continuum?[NSString stringWithFormat:@"%.1f m/s",air.soundSpeed]:@"—");
        row(3,@"Air density",[NSString stringWithFormat:@"%.3g kg/m³",air.density]);
        row(4,@"Static p",air.pressure>=1000?[NSString stringWithFormat:@"%.2f kPa",air.pressure*.001]:
                                           [NSString stringWithFormat:@"%.3g Pa",air.pressure]);
        row(5,@"Dynamic q",[NSString stringWithFormat:@"%.3f kPa",p.pressure*.001],cyan);
        if (a.ascent && !part) {
            row(6,@"Drag factor",continuum?[NSString stringWithFormat:@"%.3f×",solar::atmosphere::dragFactor(mach)]:@"—");
            row(7,@"Engine Isp",[NSString stringWithFormat:@"%.1f s",a.ascent->isp()],gold);
        } else {
            row(6,@"Climb rate",[NSString stringWithFormat:@"%+.1f m/s",p.vertical]);
            row(7,@"Model",continuum?@"Layered":air.density>0?@"Thin air":@"Vacuum",gold);
        }
    } else if (part) {
        row(2,@"Mass",[NSString stringWithFormat:@"%.1f kg",part->mass]);
        row(3,@"Dynamic q",[NSString stringWithFormat:@"%.2f kPa",p.pressure*.001]);
        row(4,@"Spin",[NSString stringWithFormat:@"%.1f°/s",norm(part->omega)*180/std::numbers::pi]);
        row(5,@"Time detached",[NSString stringWithFormat:@"%.2f s",part->age],cyan);
        row(6,@"Bodies",[NSString stringWithFormat:@"%zu",a.ascent->debris.pieces.size()+!a.ascent->debris.broken()]);
        row(7,part->landed?@"Impact speed":@"Status",part->landed?
            [NSString stringWithFormat:@"%.1f m/s",part->impactSpeed]:@"Free flight",gold);
    } else {
        row(2,@"Load",[NSString stringWithFormat:@"%.2f g",p.load],p.load>5?gold:white);
        row(3,@"Dynamic q",[NSString stringWithFormat:@"%.2f kPa",p.pressure*.001]);
        row(4,@"Peak q",[NSString stringWithFormat:@"%.2f kPa",p.peakQ*.001]);
    }
    if (a.ascent) {
        const auto& f=*a.ascent;
        if (!a.flightData && !part) {
            row(5,@"Stage fuel",[NSString stringWithFormat:@"%.2f t",f.stageFuel()*.001],cyan);
            row(6,@"Thrust",[NSString stringWithFormat:@"%.0f kN",f.thrust*.001]);
            row(7,f.success()?@"Insertion Δv":@"Pitch from up",f.success()?
                [NSString stringWithFormat:@"%.1f m/s",f.insertionDv]:
                [NSString stringWithFormat:@"%.1f°",f.tilt],gold);
        }
        if (p.ready && h>=605) {
            box(NSMakeRect(26,h-487,221,61),12,panel,.92,.17);
            text([NSString stringWithFormat:@"Plane %d°",a.launchInclination],136,h-460,12,white,.5,true);
        } else if (tall && !part) {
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
    } else if (!a.flightData) {
        const auto& f=*a.entry;
        row(5,@"Peak load",[NSString stringWithFormat:@"%.2f g",f.peakLoad],gold);
        row(6,@"Deorbit Δv",f.valid?[NSString stringWithFormat:@"%.1f m/s",std::hypot(f.burn.prograde,f.burn.radial)]:@"—",gold);
        row(7,@"Chute",f.phase==Down::chute || f.success()?@"Open":@"Packed",cyan);
    }
    if (w>=1030 && (a.entry || (a.ascent && !part && !p.ready && h>=585))) {
        const double heat=a.ascent?a.ascent->heatRate:a.entry->heatRate;
        const double peak=a.ascent?a.ascent->peakHeatRate:a.entry->peakHeatRate;
        const double heatLoad=a.ascent?a.ascent->heatLoad:a.entry->heatLoad;
        const bool legend=a.ascent && h>=725;
        box(NSMakeRect(w-226,h-(legend?355:216),200,legend?249:110),14,panel,.90,.16);
        text(@"THERMAL ESTIMATE",w-211,h-129,10,dim,0,true,1,true);
        text([NSString stringWithFormat:@"%.1f kW/m²",heat*.001],w-211,h-157,20,heat>1e5?gold:mint,0,true,0,true);
        text([NSString stringWithFormat:@"Peak   %.1f kW/m²",peak*.001],w-211,h-181,12,white,0,true);
        text([NSString stringWithFormat:@"Load   %.2f MJ/m²",heatLoad*1e-6],w-211,h-200,12,white,0,true);
        if (legend) {
            const auto& f=*a.ascent;
            line(w-211,h-218,w-41,h-218,dim,.4);
            text(steering(f).uppercaseString,w-211,h-237,10,cyan,0,true,1,true);
            text([NSString stringWithFormat:@"↑ ↓  Throttle  %3.0f%%",100*f.throttle],w-211,h-259,12,white,0,true);
            text([NSString stringWithFormat:@"← →  Pitch  %+6.1f°",f.tilt],w-211,h-280,12,white,0,true);
            text([NSString stringWithFormat:@"Q E  Yaw    %+6.1f°",f.yaw],w-211,h-301,12,white,0,true);
            text([NSString stringWithFormat:@"Z X  Roll   %+6.1f°",f.roll],w-211,h-322,12,white,0,true);
            text(f.sas==SAS::direct?[NSString stringWithFormat:@"Stick %+.0f %+.0f %+.0f %%",100*f.stick.z,-100*f.stick.y,100*f.stick.x]:
                 f.sas==SAS::free?[NSString stringWithFormat:@"Cmd  %+.0f  %+.0f  %+.0f °/s",f.pitchRate,f.yawRate,f.rollRate]:
                 [NSString stringWithFormat:@"Rate  %.2f°/s",f.angularRate()],w-211,h-341,11,dim,0,true);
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
    if (a.ascent && !p.done && !p.ready && !a.ascent->waiting && !a.ascent->autopilot &&
        (a.ascent->sas==SAS::direct || a.ascent->sas==SAS::free))
        info=a.ascent->sas==SAS::direct?@"Direct stick   ·   0 centers   ·   A for guidance":
                                        @"Rate commands   ·   0 stops rotation   ·   A for guidance";
    if (a.ascent && a.ascent->stress.failed())
        info=[NSString stringWithFormat:@"%@ exceeded its load limit",
              a.ascent->joint.failed()?@"Stage joint":lab::member(a.ascent->stress)];
    if (part) {
        if (!p.done) info=[NSString stringWithFormat:@"%@   ·   Flying stage %d still active",part->landed?@"Landed":@"Detached",a.ascent->stage()];
        else if (part->landed) info=[NSString stringWithFormat:@"Ground contact   ·   %.1f m/s",part->impactSpeed];
    }
    text(info,cx,h-133,w<960?12:14,white,.5);
    if (a.ascent) {
        const auto& f=*a.ascent;
        const auto x=w-226,y=p.done?155.:188.;
        box(NSMakeRect(x,y,200,131),12,panel,.95,.15);
        const bool joint=f.stage()<int(f.design.stages.size());
        text(p.done?@"FAILURE FLEX":part?@"ACTIVE FLEX":@"JOINT FLEX",x+14,y+112,10,dim,0,true,.4,true);
        text(joint?[NSString stringWithFormat:@"%.3f°",f.joint.angle()*180/std::numbers::pi]:@"—",
             x+186,y+112,12,f.joint.ratio()>.8?danger:cyan,1,true,0,true);
        line(x+14,y+98,x+186,y+98,dim,.23);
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
        lab::stressGauge(f.stress,x+14,y+13,172,
                         f.stress.member==solar::Member::stage && f.joint.ratio()==f.stress.ratio);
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
    if (a.ascent && p.done && !a.ascent->debris.pieces.empty()) {
        text(a.debrisRunning()?p.paused?@"Debris paused":@"Debris in motion":@"Debris at rest",333,70,13,gold,0,false,0,true);
        text([NSString stringWithFormat:a.ascent->debris.broken()?@"Breakup at %.3f s":@"Flight ended at %.3f s",
              a.ascent->seconds()],333,49,11,dim,0,true);
    } else if (a.ascent && !p.ready && !p.done) {
        const auto loads=a.ascent->loads();
        text([NSString stringWithFormat:@"Thrust torque  %.2f kN·m",norm(loads.thrustMoment)*.001],
             333,70,12,cyan,0,true);
        text([NSString stringWithFormat:@"Aero torque    %.2f kN·m",norm(loads.aeroMoment)*.001],
             333,49,12,white,0,true);
    } else {
        text(info,333,70,w<880?11:13,p.done?gold:white,0,false,0,true);
        text(@"S / F   Change speed",333,49,11,dim);
    }
    if (w>=955 && a.ascent && p.done && a.ascent->debris.broken()) {
        auto& bodies=a.ascent->debris.pieces;
        const auto landed=std::count_if(bodies.begin(),bodies.end(),[](const auto& b){return b.landed;});
        text([NSString stringWithFormat:@"%zu bodies   ·   %td landed",bodies.size(),landed],w-235,60,12,white,1,true);
    } else if (w>=955 && a.ascent) {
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
        const bool highlight=b.action==Action::cycleSas || b.action==Action::cycleDebris || b.action==Action::flightData;
        box(b.rect,8,primary?mint:b.action==hovered?0x39516c:highlight?0x154354:0x18283d,1,.17);
        text(b.title,NSMidX(b.rect),NSMidY(b.rect),highlight?12:13,primary?sky:highlight?cyan:white,.5,false,0,true);
    }
}

Action pick(const Atlas& a, NSPoint point, NSSize size) {
    if (a.orbital && !a.entry) return orbitalFlight::pick(a,point,size);
    for (const auto& b:buttons(a,size,read(a))) if (NSPointInRect(point,b.rect)) return b.action;
    return Action::none;
}

void advance(Atlas& a, std::chrono::nanoseconds elapsed) {
    if (a.ascent) {
        const bool failed=a.ascent->done();
        a.ascent->advance(elapsed);
        if (a.ascent->success()) { a.resetInstruments(); orbitalFlight::insert(a); }
        else if (a.ascent->done() && !failed) {
            a.debrisFocus=-1;
            a.cinematic=false;
        }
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
        a.resetInstruments();
        a.entry.reset();
        a.ascent.reset();
        return;
    }
    const auto p=read(a);
    if (action==Action::flightData) { a.flightData=!a.flightData; return; }
    if (a.ascent && action==Action::cycleDebris) {
        const auto& d=a.ascent->debris;
        if (!d.pieces.empty()) {
            const int count=int(d.pieces.size());
            const int current=a.debrisFocus<0?d.coreIndex():a.debrisFocus;
            a.debrisFocus=d.broken()?(current+1)%count:current+1<count?current+1:-1;
        }
        return;
    }
    if (a.ascent && action==Action::cycleSas && !p.done) {
        auto& f=*a.ascent;
        f.setSAS(f.autopilot?SAS::hold:f.sas==SAS::hold?SAS::prograde:f.sas==SAS::prograde?SAS::free:
                 f.sas==SAS::free?SAS::direct:SAS::hold);
        return;
    }
    if (a.ascent && action==Action::centerStick) {
        auto& f=*a.ascent;
        if (f.sas==SAS::free || f.sas==SAS::direct) f.setSAS(f.sas);
        return;
    }
    if (a.ascent && p.ready && action==Action::groundAuto) {
        a.ascent->setAutopilot(!a.ascent->autopilot);
        return;
    }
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
        a.resetInstruments();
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
    if (action==Action::play && !p.ready && (!p.done || a.debrisRunning())) {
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
        if (!p.success) { a.resetInstruments(); a.ascent.emplace(a.design); return; }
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
