#include "orbital_flight.hpp"
#include "drawing.hpp"
#include "landscape.hpp"
#include "spacecraft.hpp"
#include "world.hpp"

#include <numbers>

namespace viewer::orbitalFlight {
namespace {
using namespace drawing;
constexpr Color mint=0x75edc1, amber=0xffc882, panel=0x081627;
struct Button { Action action; NSRect rect; NSString* label; };
std::vector<Button> buttons(const Atlas& a, NSSize s) {
    const auto& flight=*a.orbital;
    const auto w=s.width,h=s.height;
    const bool wide=w>=970;
    std::vector<Button> list{
        {Action::exitGround,NSMakeRect(w-167,h-63,142,36),flight.provisional?@"Discard    Esc":@"Back    Esc"},
        {Action::slower,NSMakeRect(42,40,40,40),@"−"},
        {Action::faster,NSMakeRect(162,40,40,40),@"+"},
        {Action::play,NSMakeRect(215,40,wide?147:113,40),flight.paused?@"Resume":@"Pause"},
        {Action::orbitalMap,NSMakeRect(w-207,40,164,40),flight.provisional?@"Keep & map   M":@"Orbit map   M"},
        {Action::returnMission,NSMakeRect(w-360,40,143,40),@"Deorbit   D"},
        {Action::planBurn,NSMakeRect(w-317,h-63,140,36),@"Maneuver   B"}
    };
    return list;
}
void accept(Atlas& a) {
    auto& flight=*a.orbital;
    a.mapVehicle=std::move(flight.vehicle);
    a.mapStage=flight.active;
    a.time=std::move(flight.time);
    if (!a.time.paused()) a.time.toggle();
    a.orbital.reset();
    a.ground.reset();
    a.guides=true;
    spacecraft::focus(a);
}
}

bool insert(Atlas& a) {
    const auto& s=*a.ascent;
    if (!s.success()) return false;
    auto& o=a.orbital.emplace(a.time);
    if (!o.time.insertLaunch(s.state,s.worldSteps(),a.launchInclination)) {
        a.orbital.reset();
        return false;
    }
    o.vehicle=s.design;
    o.active=s.stage()-1;
    o.provisional=true;
    o.startTime=o.time.flightSeconds()-s.seconds();
    o.rateIndex=s.rate;
    o.time.advanceFlight(s.coastRemainder(),o.fraction);
    a.ascent.reset();
    return true;
}

void resume(Atlas& a) {
    if (!a.time.run().inFlight() || a.time.run().flight()->landed()) return;
    auto& o=a.orbital.emplace(a.time);
    o.startTime=o.time.run().flight()->insertion*o.time.run().state().step_seconds();
    if (o.time.run().flight()->launched) {
        o.vehicle=a.mapVehicle;
        o.active=a.mapStage;
    }
    if (!o.time.paused()) o.time.toggle();
    o.paused=a.time.paused();
}

void beginEntry(Atlas& a) {
    const auto& t=a.orbital?a.orbital->time:a.time;
    auto& entry=a.entry.emplace(t.displayCraft());
    entry.terrain=[](perihelion::Vec3 up) { return world::height(solar::earthIndex,up); };
}

void advance(Atlas& a,std::chrono::nanoseconds elapsed) {
    auto& o=*a.orbital;
    if (o.paused || elapsed.count()<=0) return;
    o.time.advanceFlight(elapsed*o.rate(),o.fraction);
    if (o.time.finished() || o.time.run().flight()->landed()) o.paused=true;
}

void perform(Atlas& a, Action action) {
    auto& o=*a.orbital;
    switch (action) {
        case Action::exitGround: a.orbital.reset(); break;
        case Action::returnMission: beginEntry(a); break;
        case Action::planBurn: accept(a); a.perform(Action::planBurn); break;
        case Action::groundLaunch: case Action::orbitalMap: accept(a); break;
        case Action::faster: o.rateIndex=std::min(int(o.rates.size()-1),o.rateIndex+1); break;
        case Action::slower: o.rateIndex=std::max(0,o.rateIndex-1); break;
        case Action::play: o.paused=!o.paused; break;
        case Action::insertionTime: o.time.seekInsertion(); o.fraction=0; o.paused=true; break;
        default: break;
    }
}

Action pick(const Atlas& a,NSPoint p,NSSize s) {
    for (const auto& b:buttons(a,s)) if (NSPointInRect(p,b.rect)) return b.action;
    return Action::none;
}

void draw(const Atlas& a, NSSize size,Action hover) {
    landscape::draw(a,size);
    const auto& o=*a.orbital;
    const auto [r,v]=o.time.displayCraft();
    const auto h=size.height,w=size.width;
    const double radius=norm(r), speed=norm(v);
    const double climb=(r.x*v.x+r.y*v.y+r.z*v.z)/radius;
    const double mu=solar::initial[solar::earthIndex].state.mu;
    const double inverse=2/radius-speed*speed/mu;
    const double p=radius*radius*(speed*speed-climb*climb)/mu;
    const double e=std::sqrt(std::max(0.,1-p*inverse));
    text(@"P E R I H E L I O N",29,h-39,11,cyan,0,false,.65,true);
    text(@"Earth orbit",27,h-73,25,white,0,false,0,true);
    const auto c=(w+222)*.5;
    box(NSMakeRect(c-183,h-149,366,68),12,panel,.86,.12);
    NSString *status=o.time.run().flight()->landed()?@"Surface contact":o.paused?@"Flight paused":
        (o.provisional && o.seconds()<1100?@"Orbit achieved":@"Orbital coast");
    text(status,c,h-104,22,mint,.5,false,0,true);
    text(o.provisional?@"M or B keeps this flight    ·    Esc discards it":@"Earth-relative   /   Ten-body gravity",c,h-131,12,white,.5);
    box(NSMakeRect(26,h-369,221,264),15,panel,.93,.14);
    text(@"ALTITUDE",43,h-129,10,dim,0,true,1,true);
    auto km=[](double metres){return [NSString stringWithFormat:@"%.2f km",metres/1000];};
    text(km(radius-solar::earthRadius),42,h-158,22,mint,0,true,0,true);
    auto row=[&](int i, NSString* name, NSString* value, Color color=white) {
        const double y=h-196-i*29.;
        text(name,43,y,12,dim);
        text(value,231,y,12,color,1,true);
    };
    row(0,@"Speed",[NSString stringWithFormat:@"%.1f m/s",speed]);
    row(1,@"Climb rate",[NSString stringWithFormat:@"%+.1f m/s",climb]);
    row(2,@"Perigee",km(p/(1+e)-solar::earthRadius),cyan);
    row(3,@"Apogee",inverse>0?km((1+e)/inverse-solar::earthRadius):@"Escape",cyan);
    row(4,@"Period",inverse>0?[NSString stringWithFormat:@"%.2f min",2*std::numbers::pi/(60*std::sqrt(mu*inverse*inverse*inverse))]:@"—");
    row(5,@"Flight time",[NSString stringWithFormat:@"%.1f s",o.seconds()]);
    box(NSMakeRect(26,21,w-52,79),15,panel,.96,.16);
    text([NSString stringWithFormat:@"%d×",o.rate()],122,60,15,white,.5,true,0,true);
    if (w>994) text(@"S / F  Warp   ·   C  Center   ·   H  HUD",w*.5,60,12,dim,.5);
    if (o.provisional && (a.time.run().flight() || a.time.latestTicks()>a.time.currentTicks())) {
        box(NSMakeRect(c-165,h-184,330,28),7,panel,.92);
        text(@"Keeping this flight replaces prior flight and future history",c,h-170,11,amber,.5);
    }
    for (auto& b:buttons(a,size)) {
        bool primary=b.action==Action::orbitalMap;
        box(b.rect,8,primary?mint:b.action==hover?0x39516c:0x18283d,1,.17);
        text(b.label,NSMidX(b.rect),NSMidY(b.rect),13,primary?sky:white,.5,false,0,true);
    }
}

NSString* description(const Atlas& a) {
    const auto [r,v]=a.orbital->time.displayCraft();
    return [NSString stringWithFormat:@"Orbital flight, %.1f km, %.1f m/s, %d times speed",
            (norm(r)-solar::earthRadius)/1000,norm(v),a.orbital->rate()];
}
} // namespace viewer::orbitalFlight
