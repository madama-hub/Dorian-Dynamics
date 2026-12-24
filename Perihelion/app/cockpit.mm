#include <bit>
#include "cockpit.hpp"
#include "aviation.hpp"
#include "fleet.hpp"
#include "hud.hpp"
#include "atmosphere.hpp"
#include "world.hpp"
#include "lab.hpp"
#include <numbers>

namespace viewer::cockpit {
namespace {
using namespace drawing;
using V=perihelion::Vec3;
using solar::rotation::cross;
using Plane=solar::PlaneFlight;
using Rocket=solar::Ascent;
using A=Action;
constexpr double rad=std::numbers::pi/180.;
using hud::panel, hud::muted, hud::mint, hud::gold, hud::danger;
double scalar(V u,V v) { return u.x*v.x+u.y*v.y+u.z*v.z; }
V unit(V v,V fallback={1,0,0}) { return norm(v)>1.e-9?(1./norm(v))*v:fallback; }
NSString* value(NSString* format,double n) { return [NSString stringWithFormat:format,n]; }
NSString* height(double h) { return h>=10000?value(@"%.1f km",h/1000):value(@"%.0f m",h); }

// All instruments observe a single instant. Nose, top and right form a
// right-handed basis in the same frame as the velocity and local vertical.
struct Sample {
    V nose{1,0,0},top{0,1,0},right{0,0,1},up{0,1,0},north{0,0,-1},v{};
    double altitude=0,climb=0,time=0,rate=1,throttle=0,fuel=0;
    bool ready=false,done=false,paused=false;
    NSString* status=nil;
    NSString* alert=nil;
    void planet(V r,V velocity) {
        up=unit(r);
        north=unit(V{0,0,1}-up.z*up,{0,1,0});
        v=velocity;
        climb=scalar(up,v);
        altitude=norm(r)-solar::earthRadius;
    }
    void level() {
        right=unit(cross(v,up),unit(cross(north,up)));
        nose=cross(up,right);
        top=up;
    }
};
Sample sample(const Atlas& a) {
    Sample s;
    if (a.plane) {
        const auto& f=*a.plane;
        s.nose=f.orientation.rotate({1,0,0}); s.top=f.orientation.rotate({0,1,0});
        s.right=f.orientation.rotate({0,0,1});
        s.v={f.vx,f.vy,f.vz}; s.north={1,0,0}; s.altitude=f.height(); s.climb=f.vy;
        s.time=f.seconds(); s.rate=f.rates[f.rate]; s.ready=f.phase==Plane::Phase::ready;
        s.done=f.done(); s.paused=f.paused; s.throttle=f.throttle; s.fuel=f.fuel/f.design.capacity();
        s.status=s.ready?@"Runway":s.done?(f.success()?@"Landed":@"Impact"):
                 f.phase==Plane::Phase::rollout?@"Rollout":f.phase==Plane::Phase::roll?@"Takeoff roll":
                 f.automatic?(f.landingGuide?@"Final 36":@"Guided"):f.sas?@"SAS":@"Manual";
        if (f.stress.failed()) s.alert=[lab::member(f.stress) stringByAppendingString:@" failure"];
        else if (f.strike==Plane::Strike::gear) s.alert=@"Landing gear strike";
        else if (f.strike!=Plane::Strike::none)
            s.alert=@[@"",@"Wing strike",@"Jet strike",@"Tank strike",@"Tail strike"][int(f.strike)];
        else if (f.phase==Plane::Phase::flying && f.height()<45 && f.vy<-.5 && f.gearExtension<.999)
            s.alert=f.gearDown?@"Landing gear in transit":@"Lower landing gear    G";
        else if (f.phase==Plane::Phase::flying && f.stalled) s.alert=@"Stall";
        else if (f.phase==Plane::Phase::rollout && !f.automatic && !f.brakes)
            s.alert=@"Hold B to brake";
    } else if (a.pilotingBooster()) {
        const auto& b=*a.recoveryStage();
        const auto q=b.orientation();
        auto frame=[&](V v){ return solar::launchFrame(v,a.launchInclination); };
        s.planet(frame(b.state.position),frame(b.state.velocity));
        s.nose=frame(q.rotate({1,0,0})); s.top=frame(q.rotate({0,-1,0})); s.right=frame(q.rotate({0,0,-1}));
        s.time=b.seconds();
        s.paused=a.ascent?a.ascent->paused:a.orbital->paused;
        s.rate=a.ascent?a.ascent->rates[a.ascent->rate]:a.orbital->rate();
        s.done=b.done(); s.throttle=b.throttle;
        const auto& vehicle=a.ascent?a.ascent->design:*a.orbital->vehicle;
        s.fuel=b.fuel/std::max(1.,vehicle.stageCapacity(0));
        s.status=@[@"Stowed",@"Booster coast",@"Braking",@"Landing",@"Touchdown",@"Impact"][int(b.phase)];
        if (b.active() && b.touchTime>=0) s.status=@"Settling";
        if (b.success() && world::padDistance(frame(b.state.position))<=world::apronRadius-b.legRadius)
            s.status=@"On pad 02";
        if (b.done() && !b.success()) s.alert=[NSString stringWithUTF8String:b.reason];
        else if (b.active() && !b.legs && b.clearance()<250 && s.climb<0) s.alert=@"Deploy landing legs";
        else if (b.active() && b.fuel<=0) s.alert=@"Booster fuel depleted";
    } else if (a.ascent) {
        const auto& f=*a.ascent;
        const auto* part=a.followedPiece();
        auto pose=f.displayPose();
        if (part) {
            const auto debris=f.displayDebris();
            const auto& fragment=debris.pieces[part-f.debris.pieces.data()];
            pose={fragment.state,fragment.orientation};
        }
        const auto& state=pose.state;
        const auto q=pose.orientation;
        auto frame=[&](V v){ return solar::launchFrame(v,a.launchInclination); };
        s.planet(frame(state.position),frame(state.velocity));
        s.nose=frame(q.rotate({1,0,0})); s.top=frame(q.rotate({0,-1,0})); s.right=frame(q.rotate({0,0,-1}));
        s.time=a.ascentElapsed()+f.displayRemainder(); s.rate=f.rates[f.rate]; s.ready=f.phase==Rocket::Phase::ready;
        s.done=f.done() && !a.debrisRunning(); s.paused=f.paused;
        s.throttle=f.throttle; s.fuel=f.stageFuel()/f.design.stageCapacity(f.stage()-1);
        s.status=part?(part->landed?@"At rest":@"Debris"):s.ready?@"Launchpad":f.done()?@"Flight ended":
                f.waiting?@"Stage empty":f.phase==Rocket::Phase::coast?@"Coasting":
                [NSString stringWithFormat:@"Stage %d",f.stage()];
        if (!f.done() && !f.resources.power.online()) s.alert=@"Battery depleted";
        else if (!f.done() && !f.resources.valve) s.alert=@"Main valve closed";
        else if (!f.done() && !f.resources.crossfeed && f.availableFuel()<=1.e-7) s.alert=@"Isolated tank empty";
        else if (f.done() && !f.success()) {
            s.alert=[NSString stringWithUTF8String:f.reason];
            if (const auto* p=f.parts.critical(); p && p->usage()>=1.)
                s.alert=[NSString stringWithFormat:@"%s · %@",p->name().c_str(),
                         p->temperature>=p->limit?@"Overheated":@"Overloaded"];
        }
        else if (f.stress.ratio>.85) s.alert=[lab::member(f.stress) stringByAppendingString:@" load"];
        else if (f.jets.rcs && !f.jets.propellant) s.alert=@"RCS empty";
        else if (f.jets.saturation()>.999) s.alert=@"Wheel saturated";
    } else if (a.entry) {
        const auto f=a.entry->displaySample();
        s.planet(f.state.position,f.airVelocity()); s.level(); s.altitude=f.height();
        s.ready=f.phase==solar::EntryFlight::Phase::ready; s.done=f.done(); s.paused=f.paused;
        s.time=f.seconds(); s.rate=f.rate;
        s.status=@[@"Return",@"Deorbit",@"Entry",@"Canopy",@"Landed",@"Impact"][int(f.phase)];
        if (f.shield.failed) s.alert=@"Heat shield failed";
        if (s.ready && !f.valid) s.alert=@"Return unavailable";
    } else {
        const auto& f=*a.orbital;
        const auto [r,v]=f.time.displayCraft();
        s.planet(r,v); s.level(); s.time=f.seconds(); s.rate=f.rate(); s.paused=f.paused;
        s.status=f.time.run().flight()->landed()?@"Surface":@"Earth orbit";
        if (f.vehicle) {
            const auto q=f.pilot.displayOrientation();
            s.nose=q.rotate({1,0,0}); s.top=q.rotate({0,-1,0}); s.right=q.rotate({0,0,-1});
            const auto& d=f.pilot.dock;
            if (a.shipId || !a.fleet.empty()) s.status=fleet::activeName(a);
            if (a.carryingStation() && !a.station) s.status=@"Station";
            if (a.transferActive()) s.status=@"Transfer";
            if (d.active) s.status=d.joined?@"Docked":d.flyModule?(d.station?@"Station":@"Module"):@"Upper stage";
            if (d.flyModule) {
                s.nose=d.target.orientation.rotate({1,0,0}); s.top=d.target.orientation.rotate({0,-1,0});
                s.right=d.target.orientation.rotate({0,0,-1});
            }
            if (a.stationNotice) s.alert=a.stationNotice;
            else if (!f.pilot.resources.power.online()) s.alert=@"Battery depleted";
            else if (f.pilot.jets.rcs && !f.pilot.jets.propellant) s.alert=@"RCS empty";
            else if (f.pilot.jets.saturation()>.999) s.alert=@"Wheel saturated";
        }
    }
    return s;
}

void navball(const Sample& s,double x,double y,double r) {
    auto g=context();
    dotAt(x,y,r+5,panel,.94);
    dotAt(x,y,r+1,white,.6);
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,x,y);
    CGContextAddEllipseInRect(g,CGRectMake(-r,-r,2*r,2*r)); CGContextClip(g);
    // Orthographic horizon. After rotating the screen to align projected
    // local up with +Y, the near limb satisfies y = -sin(pitch) sqrt(1-x²).
    const double pitch=std::clamp(scalar(s.nose,s.up),-1.,1.);
    const double roll=std::atan2(scalar(s.up,s.right),scalar(s.up,s.top));
    dotAt(0,0,r,0x966143,1);
    CGContextSaveGState(g);
    CGContextRotateCTM(g,-roll);
    CGContextBeginPath(g); CGContextMoveToPoint(g,-r,r);
    for (int i=-48;i<=48;i++) {
        const double a=i*(std::numbers::pi/96);
        CGContextAddLineToPoint(g,r*std::sin(a),-r*pitch*std::cos(a));
    }
    CGContextAddLineToPoint(g,r,r);
    CGContextSetFillColorWithColor(g,ink(0x287cc1).CGColor); CGContextFillPath(g);
    CGContextRestoreGState(g);
    const V east=cross(s.north,s.up);
    auto point=[&](double lat,double lon) {
        return std::sin(lat)*s.up+std::cos(lat)*(std::cos(lon)*s.north+std::sin(lon)*east);
    };
    auto project=[&](V v) { return V{r*scalar(v,s.right),r*scalar(v,s.top),scalar(v,s.nose)}; };
    auto arc=[&](int count,auto curve,double alpha,double width) {
        CGContextBeginPath(g);
        bool visible=false;
        for (int j=0;j<=count;++j) {
            const V p=project(curve(j));
            if (p.z>=-1.e-9) {
                if (visible) CGContextAddLineToPoint(g,p.x,p.y);
                else CGContextMoveToPoint(g,p.x,p.y);
            }
            visible=p.z>=-1.e-9;
        }
        CGContextSetStrokeColorWithColor(g,ink(white,alpha).CGColor);
        CGContextSetLineWidth(g,width); CGContextStrokePath(g);
    };
    for (int lon=0;lon<360;lon+=30)
        arc(60,[&](int j){return point((3*j-90)*rad,lon*rad);},lon%90?.18:.38,.75);
    for (int lat=-75;lat<=75;lat+=15)
        arc(120,[&](int j){return point(lat*rad,3*j*rad);},lat==0?1:lat%30?.24:.5,lat==0?1.8:.75);
    for (int i=0;i<4;i++) {
        const auto p=project(point(11*rad,i*90*rad));
        if (p.z>.55 && std::hypot(p.x,p.y)>12)
            text(@[@"N",@"E",@"S",@"W"][i],p.x,p.y,10,white,.5,false,0,true);
    }
    NSGradient* shade=[[NSGradient alloc] initWithStartingColor:ink(0x051321,0) endingColor:ink(0x051321,.53)];
    [shade drawFromCenter:{0,0} radius:r*.54 toCenter:{0,0} radius:r options:0];
    if (norm(s.v)>.2) {
        auto p=project(unit(s.v));
        const bool retro=p.z<0;
        if (retro) p=(-1.)*p;
        const Color color=retro?gold:0x96ff9b;
        const double k=(r-9)/r, a=k*p.x,b=k*p.y;
        CGContextSetStrokeColorWithColor(g,ink(color).CGColor); CGContextSetLineWidth(g,1.8);
        CGContextStrokeEllipseInRect(g,NSMakeRect(a-5,b-5,10,10));
        if (retro) {
            line(a-4,b-4,a+4,b+4,color,1,1.4); line(a-4,b+4,a+4,b-4,color,1,1.4);
        }
        for (int i=0;i<3;i++) {
            double c=std::cos(i*120*rad),d=std::sin(i*120*rad);
            line(a+5*d,b+5*c,a+10*d,b+10*c,color,1,1.6);
        }
    }
    for (int i:{-1,1}) {
        line(i*9,0,i*22,0,panel,.8,4); line(i*9,0,i*22,0,gold,1,2.4);
        line(i*9,0,i*6,-4,gold,1,2.4);
    }
    dotAt(0,0,2.3,gold,1);
    CGContextRestoreGState(g);
    const double h=std::atan2(scalar(s.nose,east),scalar(s.nose,s.north))/rad;
    NSString* heading=std::abs(pitch)>.999999?@"—":[NSString stringWithFormat:@"%03d°",(int(std::round(h))+360)%360];
    box(NSMakeRect(x-24,y+r-9,48,20),9,panel,.99,.24);
    text(heading,x,y+r+1,11,white,.5,true,0,true);
    box(NSMakeRect(x-24,y-r-8,48,19),9,panel,.99,.24);
    text(value(@"%+.0f°",std::asin(pitch)/rad),x,y-r+1,11,white,.5,true,0,true);
}

struct HUD {
    NSSize size;
    Action hover;
    bool paint;
    NSPoint location{};
    Action hit=A::none;
    void card(NSRect r,double corner=16) {
        if (paint) hud::surface(r,corner);
    }
    void button(A action,NSRect rect,NSString* title,bool chosen=false,bool primary=false,NSString* icon=nil) {
        if (!paint) { if (NSPointInRect(location,rect)) hit=action; return; }
        const double x=NSMidX(rect),y=NSMidY(rect);
        const auto color=hud::control(rect,{.hot=hover==action,.selected=chosen,.primary=primary});
        if (icon) symbol(icon,x,y,18,color);
        else text(title,x,y,primary?14:12,color,.5,false,0,true);
    }
    void menu(const Atlas& a,const Sample& s) {
        const double w=size.width,h=size.height;
        const double x=w-242,y=h-78;
        const bool craft=a.ascent || a.plane;
        const auto* booster=a.pilotingBooster()?a.recoveryStage():nullptr;
        if (!booster && a.showFuel && (craft || a.orbitalPilot())) {
            const bool edit=a.plane && s.ready;
            const bool ascent=a.ascent && !s.done;
            const bool connected=a.orbitalPilot() && a.orbital->pilot.dock.joined;
            const double bottom=y-(edit?214:a.plane && !s.done?176:ascent || connected?250:a.orbitalPilot()?206:132);
            card(NSMakeRect(x,bottom,224,y-bottom));
            const auto levels=a.ascent?a.ascent->tanks():a.orbitalPilot()?
                a.orbital->pilot.body(*a.orbital->vehicle,a.orbital->active).propellant:std::vector<solar::TankState>{};
            const int count=int(a.plane?a.plane->tanks.size():levels.size());
            if (!count) return;
            const int i=a.fuelTank%count;
            const double kg=a.plane?a.plane->tanks[i].kg:levels[i].fuel;
            const double capacity=a.plane?a.plane->tanks[i].capacity:levels[i].capacity;
            button(A::tankPrevious,NSMakeRect(x+8,y-42,34,32),nil,false,false,@"chevron.left");
            button(A::tankNext,NSMakeRect(x+182,y-42,34,32),nil,false,false,@"chevron.right");
            if (paint) {
                NSString* name=a.plane?(i==0?@"Right wing":i==1?@"Left wing":@"External"):
                    [NSString stringWithFormat:@"Stage %d",levels[i].stage+1];
                text([NSString stringWithFormat:@"%@   %d/%d",name,i+1,count],x+112,y-26,13,white,.5,false,0,true);
                text([NSString stringWithFormat:@"%.1f / %.0f kg",kg,capacity],x+112,y-59,14,white,.5,true);
                box(NSMakeRect(x+19,y-87,186,6),3,muted,.25);
                if (kg>0.) box(NSMakeRect(x+19,y-87,186*kg/capacity,6),3,mint,1);
                const auto offset=a.plane?a.plane->slosh.offset(i):levels[i].offset;
                text(@"Fuel shift",x+19,y-107,12,muted);
                text(kg>0?value(@"%.1f mm",1000*norm(offset)):@"Empty",x+205,y-107,12,kg>0?gold:muted,1,true);
            }
            if (ascent || a.orbitalPilot()) {
                const auto& grid=ascent?a.ascent->resources:a.orbital->pilot.resources;
                if (paint) {
                    text(@"Battery",x+19,y-136,12,muted);
                    text(value(@"%.1f kJ",grid.power.charge*.001),x+205,y-136,12,grid.power.online()?mint:danger,1,true);
                }
                button(A::generator,NSMakeRect(x+10,y-182,204,30),
                       grid.power.generator?@"Generator on":@"Generator off",grid.power.generator);
                if (ascent) {
                    button(A::openFeed,NSMakeRect(x+9,y-218,102,31),grid.valve?@"Valve open":@"Closed",grid.valve);
                    button(A::crossfeed,NSMakeRect(x+113,y-218,102,31),grid.crossfeed?@"Crossfeed":@"Isolated",grid.crossfeed);
                    if (paint) text(value(@"Available   %.1f kg",a.ascent->availableFuel()),x+112,y-233,11,muted,.5,true);
                } else if (connected) {
                    const auto& d=a.orbital->pilot.dock;
                    button(A::serviceLink,NSMakeRect(x+10,y-218,204,31),d.link?@"Sharing power + RCS":@"Connect services",d.link);
                    if (paint) text(value(@"Received   %.2f kg",d.transferred),x+112,y-233,11,muted,.5,true);
                }
            }
            if (edit) {
                button(A::tankLess,NSMakeRect(x+9,y-156,102,31),@"−10%",true);
                button(A::tankMore,NSMakeRect(x+113,y-156,102,31),@"+10%",true);
            }
            if (a.plane && !s.done) {
                button(A::transferLeft,NSMakeRect(x+9,bottom+11,102,31),@"Pump left",true);
                button(A::transferRight,NSMakeRect(x+113,bottom+11,102,31),@"Pump right",true);
            }
            return;
        }
        if (a.flightSettings) {
            double top=y-26;
            auto item=[&](A action,NSString* name,NSString* shortcut,bool selected=false) {
                button(action,NSMakeRect(x+7,top-16,210,32),@"",selected);
                if (paint) {
                    text(name,x+20,top,13,white,0,false,0,true);
                    text(shortcut,x+202,top,12,selected?mint:muted,1);
                }
                top-=35;
            };
            const int count=booster?4:craft?9:a.orbitalPilot()?7:3;
            card(NSMakeRect(x,y-count*35-18,224,count*35.+18));
            if (booster) {
                item(A::switchStage,@"Upper stage",@"Tab");
            } else if (craft) {
                const bool plane=bool(a.plane);
                const auto& jets=plane?a.plane->jets:a.ascent->jets;
                item(A::groundAuto,@"Guidance",@"⌥G",plane?a.plane->automatic:a.ascent->autopilot);
                if (plane) item(A::cycleSas,@"Stabilization",@"T",a.plane->sas);
                else {
                    auto& f=*a.ascent;
                    item(A::cycleSas,@[@"Hold",@"Rate control",@"Prograde",@"Direct"][int(f.sas)],@"⌥T",!f.autopilot);
                    item(A::toggleGimbal,@"Gimbal",@"⌥V",f.gimbalEnabled);
                }
                item(A::toggleWheels,@"Reaction wheels",@"Y",jets.wheels);
                if (plane) {
                    item(A::cycleFlaps,[NSString stringWithFormat:@"Flaps   %d°",a.plane->flapTarget],@"⌥F");
                    item(A::toggleGear,@"Landing gear",@"G",a.plane->gearDown);
                }
                else if (s.ready) {
                    button(A::bankLeft,NSMakeRect(x+8,top-15,37,30),@"−");
                    button(A::bankRight,NSMakeRect(x+179,top-15,37,30),@"+");
                    if (paint) text(value(@"Launch plane   %.0f°",a.launchInclination),x+112,top,12,white,.5);
                    top-=35;
                } else item(A::toggleRcs,@"RCS",@"R",jets.rcs);
                item(A::reset,@"Restart",@"");
            } else if (a.orbitalPilot()) {
                auto& p=a.orbital->pilot;
                item(A::cycleSas,@"Stabilization",@"T",p.sas);
                item(A::toggleWheels,@"Reaction wheels",@"Y",p.jets.wheels);
                item(A::toggleRcs,@"RCS",@"R",p.jets.rcs);
                item(A::fuelPanel,@"Systems",@"⌥U");
            }
            item(A::resetView,@"Center camera",@"`");
            item(A::hide,@"Hide instruments",@"F2");
            item(A::save,@"Save flight",@"⌘S");
        }
        if (!a.flightData || !paint) return;
        // The entire instrument panel is optional, including its hit area.
        const bool station=a.orbitalPilot() && a.orbital->pilot.dock.active && a.orbital->pilot.dock.station;
        const double ht=std::min(h-192.,booster?352.:a.plane?390.:craft?389.:station?390.:a.orbitalPilot() || a.entry?300.:110.);
        card(NSMakeRect(x,y-ht,224,ht));
        double rowY=y-22;
        auto row=[&](NSString* key,NSString* val, Color c=white) {
            if (rowY<y-ht+12) return;
            text(key,x+15,rowY,12,muted);
            text(val,x+209,rowY,12,c,1,true,0,true);
            rowY-=booster?std::min(22.,(ht-32)/15.):craft?std::min(22.,(ht-54)/15.):
                station?std::min(22.,(ht-36)/16.):22.;
        };
        auto number=[&](NSString* name,NSString* fmt,double n) { row(name,value(fmt,n)); };
        if (booster) {
            const auto& b=*booster;
            const double range=world::padDistance(solar::launchFrame(b.state.position,a.launchInclination));
            row(@"Pad 02",range<1000?value(@"%.1f m",range):height(range));
            row(@"Clearance",height(b.clearance()));
            number(@"Vertical",@"%+.1f m/s",b.done()?b.contactVertical:s.climb);
            number(@"Lateral",@"%.1f m/s",b.done()?b.contactHorizontal:b.horizontalSpeed());
            number(@"Tilt",@"%+.1f°",b.tilt); number(@"Yaw",@"%+.1f°",b.yaw);
            number(@"Body rate",@"%.1f°/s",norm(b.attitude.omega)/rad);
            number(@"Gimbal",@"%.1f°",std::asin(std::min(1.,norm(b.gimbal)))/rad);
            number(@"Fin angle",@"%.1f°",norm(b.fins)/rad);
            number(@"Thrust",@"%.1f kN",b.thrust*.001);
            number(@"Mass",@"%.0f kg",b.mass());
            number(@"Fuel",@"%.0f kg",b.fuel);
            number(@"Max travel",@"%.0f mm",b.peakStroke*1000);
            number(@"Foot load",@"%.1f kN",*std::max_element(b.normalLoad.begin(),b.normalLoad.end())*.001);
            number(@"Fins lost",@"%.0f",std::popcount(unsigned(b.damage.lost)));
            row(@"Landing legs",b.legs?@"Down":@"Up",b.legs?mint:muted);
            return;
        }
        if (a.orbital && !a.entry) {
            const double r=s.altitude+solar::earthRadius,v=norm(s.v),mu=solar::initial[solar::earthIndex].state.mu;
            const double inv=2/r-v*v/mu,p=r*r*(v*v-s.climb*s.climb)/mu;
            const double e=std::sqrt(std::max(0.,1-p*inv));
            row(@"Perigee",height(p/(1+e)-solar::earthRadius));
            row(@"Apogee",inv>0?height((1+e)/inv-solar::earthRadius):@"Escape");
            if (inv>0) number(@"Period",@"%.1f min",2*std::numbers::pi/(60*std::sqrt(mu*inv*inv*inv)));
            number(@"Eccentricity",@"%.5f",e);
            if (a.orbitalPilot()) {
                const auto& p=a.orbital->pilot;
                number(@"Body rate",@"%.1f°/s",norm(p.attitude.omega)/rad);
                number(@"Battery",@"%.1f kJ",p.resources.power.charge*.001);
                number(@"Shield",@"%.0f K",p.shield.temperature);
                if (p.dock.active) {
                    if (station) {
                        // The flight solver uses the visiting ship's axes
                        // after latch. Mission Control keeps the core axes.
                        const auto b=p.dock.joined?p.dock.combined(p.body(*a.orbital->vehicle,a.orbital->active)):
                            p.dock.targetBody();
                        number(p.dock.joined?@"Joined mass":@"Station mass",@"%.1f kg",b.mass);
                        number(@"Ixx",@"%.0f kg·m²",b.diagonal.x);
                        number(@"Iyy",@"%.0f kg·m²",b.diagonal.y);
                        number(@"Izz",@"%.0f kg·m²",b.diagonal.z);
                    }
                    number(station?@"Station RCS":@"Module RCS",@"%.2f kg",p.dock.jets.propellant);
                    number(station?@"Station charge":@"Module charge",@"%.1f kJ",p.dock.bus.charge*.001);
                    if (p.dock.joined) number(@"Capture loss",@"%.2f J",p.dock.lostEnergy);
                }
                number(@"Fuel",@"%.0f kg",p.fuel);
                number(@"RCS",@"%.2f kg",p.jets.propellant);
                row(@"Wheels",p.jets.wheels?value(@"%.0f%%",p.jets.saturation()*100):@"Off");
            }
        } else {
            auto air=solar::atmosphere::sample(s.altitude);
            number(@"Mach",@"%.2f",norm(s.v)/air.soundSpeed);
            number(@"Pressure",@"%.2f kPa",air.pressure/1000);
            number(@"Dynamic q",@"%.2f kPa",.0005*air.density*scalar(s.v,s.v));
            number(@"Air temp.",@"%.1f K",air.temperature);
        }
        if (a.entry) {
            auto& f=*a.entry;
            number(@"Load",@"%.1f g",f.load);
            number(@"Shield",@"%.0f K",f.shield.temperature);
            number(@"Ablator",@"%.2f kg/m²",f.shield.ablator);
            number(@"Heating",@"%.1f kW/m²",f.heatRate*.001);
            number(@"Peak q",@"%.1f kPa",f.peakQ*.001);
            number(@"Heat load",@"%.2f MJ/m²",f.heatLoad*1.e-6);
        }
        if (!craft) return;
        const auto& jets=a.plane?a.plane->jets:a.ascent->jets;
        if (a.plane) {
            auto& f=*a.plane;
            number(@"Attack",@"%+.1f°",f.alpha); number(@"Bank",@"%+.1f°",f.bank);
            number(@"Thrust",@"%.1f kN",f.thrust/1000);
            number(@"Lift",@"%.1f kN",f.lift/1000); number(@"Drag",@"%.1f kN",f.drag/1000);
            number(@"Structure",@"%.0f%%",100*f.stress.ratio);
            number(@"Fuel",@"%.1f kg",f.fuel);
            number(@"Lateral CG",@"%+.3f m",f.centers().mass.z);
            number(@"Gear extension",@"%.0f%%",100*f.gearExtension);
            number(@"Gear load",@"%.0f%%",100*f.gearLoad);
            number(@"Touchdown",@"%.2f m/s",f.touchdownSpeed);
        } else {
            auto& f=*a.ascent;
            number(@"Load",@"%.1f g",f.load);
            number(@"Heating",@"%.1f kW/m²",f.heatRate*.001);
            if (const auto* p=f.parts.hottest())
                row([NSString stringWithUTF8String:p->name().c_str()],value(@"%.0f K",p->temperature),
                    p->temperature>.85*p->limit?gold:white);
            if (const auto* p=f.parts.critical())
                row([NSString stringWithUTF8String:p->name().c_str()],value(@"%.0f%% load",100*p->ratio),
                    p->ratio>.85?gold:white);
            number(@"Thrust",@"%.1f kN",f.thrust*.001);
            number(@"Isp",@"%.0f s",f.isp()); number(@"Structure",@"%.0f%%",100*f.stress.ratio);
            NSMutableString* angles=[NSMutableString string];
            for (int i=f.stage()-1;i+1<int(f.design.stages.size());++i) [angles appendFormat:@" %.2f°",f.joints[i].angle()/rad];
            if (angles.length) row(@"Flex",angles);
            number(@"RCS",@"%.2f kg",jets.propellant);
            number(@"Fuel",@"%.0f kg",f.fuel);
        }
        row(@"Wheels",jets.wheels?value(@"%.0f%%",jets.saturation()*100):@"Off",jets.saturation()>.9?gold:mint);
        const double bottom=y-ht+12;
        std::vector<double> levels;
        if (a.plane) {
            for (auto& t:a.plane->tanks) levels.push_back(t.capacity>0?t.kg/t.capacity:0.);
        } else {
            for (auto& t:a.ascent->tanks()) levels.push_back(t.capacity>0?t.fuel/t.capacity:0.);
        }
        if (levels.empty()) return;
        const double step=194./levels.size(),gap=std::min(3.,step*.14);
        if (rowY>bottom+14) text(@"Tank levels",x+15,rowY,12,muted);
        for (size_t i=0;i<levels.size();++i) {
            const double length=step-gap,fill=length*std::clamp(levels[i],0.,1.);
            box(NSMakeRect(x+15+i*step,bottom,length,6),2,muted,.25);
            if (fill>0.) box(NSMakeRect(x+15+i*step,bottom,fill,6),2,mint,1);
        }
    }

    void layout(const Atlas& a) {
        const auto s=sample(a);
        const double w=size.width,h=size.height,c=w*.5,bar=h-39;
        const auto* recovery=a.recoveryStage();
        const auto* booster=a.pilotingBooster()?recovery:nullptr;
        const bool craft=a.ascent || a.plane || booster;
        const bool orbit=a.orbital && !a.entry && !booster;
        const auto* dock=orbit && a.orbitalPilot() && a.orbital->pilot.dock.active?&a.orbital->pilot.dock:nullptr;
        const bool landed=s.done && craft;
        const auto r=std::clamp(h*.094,50.,79.);
        const auto y=r+20;
        // Three small tool groups leave the horizon and the vehicle clear.
        card(NSMakeRect(18,bar-20,210,40),20);
        button(A::exitGround,NSMakeRect(22,bar-16,32,32),nil,false,false,@"chevron.left");
        if (paint) {
            text(s.status,61,bar,13,white,0,false,0,true);
            NSString* clock=s.ready && a.ascent?value(@"%.0f°",a.launchInclination):
                [NSString stringWithFormat:@"%02lld:%02lld",static_cast<long long>(s.time)/60,static_cast<long long>(s.time)%60];
            text(clock,212,bar,12,muted,1,true);
        }
        if (orbit && a.orbitalPilot()) {
            const bool compact=w<930;
            const auto mc=NSMakeRect(238,bar-20,compact?76:137,40);
            card(mc,20);
            button(A::missionControl,NSInsetRect(mc,3,3),compact?@"Fleet":@"Mission Control");
        }
        card(NSMakeRect(c-76,bar-20,152,40),20);
        button(A::slower,NSMakeRect(c-72,bar-16,32,32),nil,false,false,@"minus");
        button(A::faster,NSMakeRect(c+40,bar-16,32,32),nil,false,false,@"plus");
        if (paint) text(value(@"%g×",s.rate),c,bar,14,white,.5,true,0,true);
        card(NSMakeRect(w-159,bar-20,141,40),20);
        button(A::orbitalMap,NSMakeRect(w-153,bar-17,41,34),nil,false,false,@"map");
        button(A::flightData,NSMakeRect(w-109,bar-17,41,34),nil,a.flightData,false,@"chart.xyaxis.line");
        button(A::flightSettings,NSMakeRect(w-65,bar-17,41,34),nil,a.flightSettings,false,@"ellipsis");
        if (paint) {
            if (a.tempGauges || a.thermalOverlay || a.forceOverlay) {
                double lineY=bar-(a.tape.visible?144:50);
                auto read=[&](NSString* title,NSString* value,Color color) {
                    card(NSMakeRect(18,lineY-14,214,28),12);
                    text(title,30,lineY,12,muted);
                    text(value,220,lineY,12,color,1,true);
                    lineY-=32;
                };
                if (a.tempGauges) {
                    if (booster) read(@"Hottest fin",value(@"%.0f K",*std::max_element(
                        booster->damage.temperature.begin(),booster->damage.temperature.end())),gold);
                    else if (a.entry) read(@"Shield",value(@"%.0f K",a.entry->shield.temperature),gold);
                    else if (a.ascent && a.ascent->parts.hottest()) read(@"Hottest part",value(@"%.0f K",a.ascent->parts.hottest()->temperature),gold);
                    else if (a.orbitalPilot()) read(@"Shield",value(@"%.0f K",a.orbital->pilot.shield.temperature),gold);
                    else read(@"Part temperature",@"—",muted);
                }
                if (a.thermalOverlay) {
                    if (a.entry || (a.ascent && !booster)) {
                        read(@"Heat flux",value(@"%.1f kW/m²",.001*(a.entry?a.entry->heatRate:a.ascent->heatRate)),gold);
                        read(@"Exposure",value(@"%.2f MJ/m²",1.e-6*(a.entry?a.entry->heatLoad:a.ascent->heatLoad)),gold);
                    } else read(@"Heat flux",@"—",muted);
                }
                if (a.forceOverlay) {
                    if (a.plane) {
                        read(@"Thrust",value(@"%.1f kN",.001*a.plane->thrust),mint);
                        read(@"Lift",value(@"%.1f kN",.001*a.plane->lift),mint);
                        read(@"Drag",value(@"%.1f kN",.001*a.plane->drag),mint);
                    } else if (booster) read(@"Thrust",value(@"%.1f kN",.001*booster->thrust),mint);
                    else if (a.entry) read(@"Load",value(@"%.2f g",a.entry->load),mint);
                    else if (a.ascent) {
                        read(@"Thrust",value(@"%.1f kN",.001*a.ascent->thrust),mint);
                        read(@"Load",value(@"%.2f g",a.ascent->load),mint);
                    } else if (a.orbitalPilot()) read(@"RCS force",value(@"%.1f N",norm(a.orbital->pilot.jets.force)),mint);
                }
            }
            const double alertY=bar-(a.tape.visible?141:49);
            if (s.alert.length) {
                card(NSMakeRect(c-142,alertY-16,284,32));
                text(s.alert,c,alertY,13,danger,.5,false,0,true);
            } else if (a.transferActive()) {
                const auto& transfer=a.orbital->pilot.transfer;
                const auto sec=(transfer.remaining+999999999)/1000000000;
                const auto readout=[NSString stringWithFormat:@"%s   ·   %02llu:%02llu:%02llu   ·   %.1f m/s",
                    solar::Assembly::name(a.orbital->pilot.dock.socket),sec/3600,(sec/60)%60,sec%60,norm(transfer.arrival)];
                card(NSMakeRect(c-149,alertY-16,298,32));
                text(readout,c,alertY,12,mint,.5,true);
            } else if (dock && dock->joined && hover==A::installModule) {
                card(NSMakeRect(c-149,alertY-16,298,32));
                text(@"Permanent module   ·   Carrier retires",c,alertY,12,gold,.5);
            } else if (dock && !a.showFuel && !a.flightSettings && !a.flightData) {
                const auto& p=a.orbital->pilot;
                const auto& rocket=*a.orbital->vehicle;
                const auto body=p.body(rocket,a.orbital->active);
                const auto length=rocket.height(a.orbital->active);
                NSString* port=dock->station?[NSString stringWithUTF8String:solar::Assembly::name(dock->socket)]:
                    dock->joined?@"Docked":dock->assist?@"Approach":@"Ports";
                NSString* readout=dock->joined?
                    [NSString stringWithFormat:@"%@    ·    %.0f kg    ·    %@",port,body.mass+dock->mass(),dock->link?@"Linked":@"Isolated"]:
                    [NSString stringWithFormat:@"%@   %.2f m     %.2f m/s     %.1f°",dock->rejected?@"Miss":port,
                        norm(dock->gap(p.attitude,body,length)),norm(dock->portSpeed(p.attitude,body,length)),dock->angle(p.attitude)/rad];
                card(NSMakeRect(c-149,alertY-16,298,32));
                text(readout,c,alertY,12,dock->rejected?gold:mint,.5,true);
            } else if (orbit && a.orbital->provisional && (a.time.run().flight() || a.time.latestTicks()>a.time.currentTicks())) {
                card(NSMakeRect(c-170,alertY-16,340,32));
                text(@"Keeping this orbit replaces the previous flight history",c,alertY,12,gold,.5);
            }
            const double span=r+110;
            card(NSMakeRect(c-span,y-31,span*2,62),20);
            // The navigation sphere always follows the true velocity vector.
            // On final approach, split horizontal drift from the sink rate.
            const auto speed=booster?(landed?booster->contactHorizontal:booster->horizontalSpeed()):norm(s.v);
            const auto climb=booster && landed?booster->contactVertical:s.climb;
            const bool final=booster && booster->clearance()<100;
            const auto drift=final && speed>solar::Booster::maxHorizontal?gold:white;
            const auto sink=final?(std::abs(climb)>solar::Booster::maxVertical?gold:mint):climb< -10?gold:muted;
            text(value(speed>=1000?@"%.0f m/s":@"%.1f m/s",speed),c-r-56,y+8,16,drift,.5,false,0,true);
            text(booster?@"Lateral":a.plane?@"Airspeed":@"Speed",c-r-56,y-12,11,muted,.5);
            NSString* altitude=booster?[height(booster->clearance()) stringByAppendingString:@" AGL"]:height(s.altitude);
            text(altitude,c+r+56,y+8,booster?13:16,white,.5,false,0,true);
            text(value(@"%+.1f m/s",climb),c+r+56,y-12,11,sink,.5,true);
            if (a.showNavball) navball(s,c,y,r);
        }
        if (craft) {
            if (paint) {
                card(NSMakeRect(18,20,155,68));
                auto meter=[&](NSString* name,double k,double y,Color color,NSString* reading=nil) {
                    k=std::clamp(k,0.,1.);
                    text(name,32,y,11,white,0,false,0,true);
                    text(reading?reading:value(@"%.0f%%",k*100),159,y,11,muted,1,true);
                    box(NSMakeRect(32,y-12,127,4),2,white,.21);
                    if (k>0.) box(NSMakeRect(32,y-12,127*k,4),2,color,1.);
                };
                meter(@"Throttle",s.throttle,72,cyan);
                meter(booster?@"Fuel":@"Fuel   ›",s.fuel,45,s.fuel<(booster?.01:.10)?gold:mint,
                      booster?value(@"%.0f kg",booster->fuel):nil);
            }
            if (!paint && !booster && NSPointInRect(location,NSMakeRect(18,20,155,68))) hit=A::fuelPanel;
            if (a.ascent && s.ready && a.ascent->design.stages.size()>1) {
                const bool enabled=a.ascent->recovery;
                card(NSMakeRect(18,136,155,36),18);
                button(A::recovery,NSMakeRect(21,139,149,30),enabled?
                    value(@"Recovery · %.1f t",a.ascent->recoveryReserve()*.001):@"Recovery off",enabled);
            }
            if (a.plane) {
                const auto& p=*a.plane;
                const bool braking=p.brakes || (p.automatic && p.phase==Plane::Phase::rollout);
                const bool down=p.gearExtension>=.999,up=p.gearExtension<.001;
                const bool strike=p.strike==Plane::Strike::gear;
                const double base=landed?96:136;
                card(NSMakeRect(18,base,155,36),17);
                button(A::toggleGear,NSMakeRect(21,base+3,88,30),@"");
                if (paint) {
                    const Color c=strike?danger:down?mint:up?muted:gold;
                    const auto title=strike?@"Strike":down?@"Gear ↓ G":up?@"Gear ↑ G":
                        value(@"%.0f%%",p.gearExtension*100);
                    for (int i=0;i<3;++i) {
                        const double x=38+(i==1?5:i==2?-5:0);
                        const double y=base+(i?14:23);
                        dotAt(x,y,3.35,c,1.);
                        if (!p.wheels[i].contact) dotAt(x,y,1.9,panel,1.);
                    }
                    text(title,76,base+18,11,c,.5,false,0,true);
                    box(NSMakeRect(106,base+4,62,28),14,braking?gold:white,braking?1.:.09);
                    text(braking?@"Braking":@"Brake B",137,base+18,11,braking?panel:muted,.5,false,0,true);
                }
            }
            if (booster && !landed) {
                card(NSMakeRect(18,96,155,32));
                button(A::groundAuto,NSMakeRect(21,99,74,26),booster->automatic?@"Guided":@"Manual",booster->automatic);
                button(A::toggleLegs,NSMakeRect(95,99,75,26),booster->legs?@"Legs ↓":@"Legs ↑",booster->legs);
            } else if (!landed && !a.followedPiece()) {
                card(NSMakeRect(18,96,155,32));
                NSString* mode;
                if (a.plane) mode=a.plane->sas?@"SAS":@"Direct";
                else mode=a.ascent->autopilot?@"Guided":@[@"Hold",@"Rate",@"Prograde",@"Direct"][int(a.ascent->sas)];
                button(A::cycleSas,NSMakeRect(21,99,74,26),mode,a.plane?a.plane->sas:a.ascent->sas!=Rocket::SAS::direct);
                if (a.plane) button(A::cycleFlaps,NSMakeRect(95,99,75,26),[NSString stringWithFormat:@"Flaps %d°",a.plane->flapTarget],a.plane->flapTarget);
                else button(A::toggleRcs,NSMakeRect(95,99,75,26),@"RCS",a.ascent->jets.rcs);
            }
        } else if (orbit) {
            if (a.orbitalPilot() && !a.transferActive()) {
                const auto& pilot=a.orbital->pilot;
                card(NSMakeRect(18,68,180,36),18);
                button(A::cycleSas,NSMakeRect(21,71,82,30),pilot.sas?@"SAS":@"Direct",pilot.sas);
                button(A::toggleRcs,NSMakeRect(106,71,89,30),@"RCS",pilot.jets.rcs);
                card(NSMakeRect(18,112,180,34),17);
                button(A::fuelPanel,NSMakeRect(21,115,174,28),@"Systems",a.showFuel);
            }
            card(NSMakeRect(18,20,180,40),20);
            if (a.transferActive()) {
                button(A::cancelTransfer,NSMakeRect(22,24,172,32),@"Abort transfer");
            } else if (dock) {
                button(A::serviceModule,NSMakeRect(22,24,172,32),dock->joined?@"Undock":dock->assist?@"Cancel approach":@"Auto approach",dock->assist);
            } else {
                button(A::planBurn,NSMakeRect(22,24,90,32),@"Maneuver");
                button(A::returnMission,NSMakeRect(113,24,81,32),@"Deorbit");
            }
        }
        auto right=[&](A action,NSString* title,double y,bool primary=false) {
            card(NSMakeRect(w-150,y,132,40),20);
            button(action,NSMakeRect(w-147,y+3,126,34),title,false,primary);
        };
        const bool reviewing=a.tape.play || a.tape.now<a.tape.end;
        if (reviewing) right(A::play,a.tape.play?@"Menu":@"Replay",20,!a.tape.play);
        else if (booster && landed) right(A::switchStage,@"Upper stage",20,true);
        else if (s.ready) {
            if (!a.entry || a.entry->valid) right(A::groundLaunch,a.plane?@"Take off":a.ascent?@"Launch":@"Deorbit",20,true);
        } else if (s.done) right(craft?A::reset:A::groundLaunch,craft?@"Fly again":@"Finish",20,true);
        else right(A::play,s.paused?@"Resume":@"Menu",20,s.paused);
        if (booster) {
            if (!landed || reviewing) right(A::switchStage,@"Upper stage",68);
        } else if (craft && (s.ready || s.done))
            right(a.plane?A::buildPlane:A::buildRocket,@"Hangar",68);
        else if (a.plane && !reviewing && a.plane->phase==Plane::Phase::flying &&
                 ((a.plane->automatic && a.plane->landingGuide) || aviation::canCapture(*a.plane)))
            right(A::landRunway,a.plane->automatic && a.plane->landingGuide?@"Manual   L":@"Land 36   L",68);
        else if (dock && !dock->joined) right(A::flyModule,dock->flyModule?@"Fly rocket":dock->station?@"Fly station":@"Fly module",68);
        else if (dock && dock->station && !dock->release && !reviewing && a.orbital->vehicle->module) {
            const auto name=solar::Assembly::label(a.orbital->vehicle->module);
            right(A::installModule,[NSString stringWithFormat:@"Install %s",name],68,true);
        }
        else if (a.transferActive()) right(A::orbitalMap,@"Track on map",68);
        else if (a.carryingStation() && !a.station && !dock) right(A::deployStation,@"Deploy station",68,true);
        else if (orbit && !dock) right(A::keepOrbit,@"Keep orbit",68);
        else if (a.ascent && !a.ascent->done() && a.ascent->stage()<int(a.ascent->design.stages.size()))
            right(A::separate,@"Separate",68,a.ascent->waiting);
        if (!booster && !a.flightData && !a.flightSettings && !a.showFuel) {
            if (recovery && !a.transferActive()) right(A::switchStage,recovery->done()?@"View booster":@"Fly booster",116);
            if (orbit && a.orbitalPilot() && !a.transferActive() && (!a.carryingStation() || a.station) &&
                (!dock || !dock->joined)) {
                const double row=recovery?164:116;
                if (dock) right(A::endService,@"End encounter",row);
                else if (!a.station) right(A::serviceModule,@"Practice dock",row);
                else if (a.station->selected<0) {
                    card(NSMakeRect(w-150,row,132,40),20);
                    if (paint) text(@"All ports full",w-84,row+20,12,muted,.5);
                } else {
                    right(A::stationTransfer,@"Rendezvous",row,true);
                    const double cy=row+68;
                    card(NSMakeRect(w-150,cy-20,132,40),20);
                    if (a.freePorts()>1) {
                        button(A::previousPort,NSMakeRect(w-147,cy-17,34,34),nil,false,false,@"chevron.left");
                        button(A::nextPort,NSMakeRect(w-55,cy-17,34,34),nil,false,false,@"chevron.right");
                    }
                    if (paint) text([NSString stringWithUTF8String:solar::Assembly::name(a.station->selected)],
                                    w-84,cy,12,mint,.5,false,0,true);
                }
            }
            if (a.ascent && !a.ascent->debris.pieces.empty())
                right(A::cycleDebris,@"Cycle view",recovery?164:116);
        }
        menu(a,s);
    }
};
}
void draw(const Atlas& a,NSSize size,Action hover) { HUD{size,hover,true}.layout(a); }
Action pick(const Atlas& a,NSPoint p,NSSize size) {
    HUD hud{size,A::none,false,p};
    hud.layout(a);
    return hud.hit;
}
}

