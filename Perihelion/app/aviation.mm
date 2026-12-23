#include "aviation.hpp"
#include "clearance.hpp"
#include "lab.hpp"
#include "display.hpp"
#include "drawing.hpp"

namespace viewer::aviation {
namespace {
using namespace drawing;
using Flight=solar::PlaneFlight;
using Aircraft=solar::Aircraft;
constexpr Color panel=0x091525, cell=0x152a41, mint=0x73edc0, amber=0xffc878, danger=0xff927d;
constexpr std::array fields{&Aircraft::airframe,&Aircraft::wing,&Aircraft::engine,
                            &Aircraft::gear,&Aircraft::tank,&Aircraft::tail};

NSString* number(NSString* format,double value) { return [NSString stringWithFormat:format,value]; }
NSString* label(const char* s) { return [NSString stringWithUTF8String:s]; }

struct UI {
    NSSize size;
    Action hovered;
    NSPoint location;
    bool painting;
    Action hit=Action::none;

    void button(Action action,double x,double y,double w,double h,NSString* title,
                bool primary=false,bool chosen=false) {
        const auto rect=NSMakeRect(x,y,w,h);
        if (!painting) {
            if (NSPointInRect(location,rect)) hit=action;
            return;
        }
        const bool hot=hovered==action;
        const Color color=primary?(hot?0x9cffdb:mint):chosen?(hot?0x295a6c:0x194456):hot?0x2a4664:cell;
        box(rect,7,color,.99,chosen?.35:.14);
        text(title,NSMidX(rect),NSMidY(rect),primary?13:w<76?11:12,
             primary?sky:chosen?cyan:white,.5,false,0,true);
        if (chosen) line(x+8,y+1,x+w-8,y+1,cyan,.95,1.8);
    }
    void metric(double x,double y,NSString* title,NSString* value,Color c=white) {
        text(title,x,y+11,10,dim,0,false,.45,true);
        text(value,x,y-9,14,c,0,true,0,true);
    }
};

void editor(const Aircraft& d,UI& ui) {
    const auto [w,h]=ui.size;
    const auto side=std::clamp(w*.233,198.,248.);
    const double height=std::min(h-180,450.), top=h*.5+height*.5;
    const auto& frame=solar::airframes[d.airframe];
    const auto& wing=solar::wings[d.wing];
    if (ui.painting) {
        box(NSMakeRect(14,h-67,w-28,53),12,panel,.96,.16);
        text(@"Aircraft hangar",32,h-40,19,white,0,false,0,true);
        if (w>965) text(@"DRAG TO ORBIT   /   SCROLL TO ZOOM",202,h-41,10,dim,0,true,.5);
        box(NSMakeRect(14,14,w-28,61),12,panel,.96,.16);
        ui.metric(31,45,@"TAKEOFF MASS",number(@"%.0f kg",d.mass()));
        ui.metric(168,45,@"WING LOADING",number(@"%.0f kg/m²",d.mass()/d.area()));
        ui.metric(304,45,@"STALL AT SEA LEVEL",number(@"%.1f m/s",d.stallSpeed()),amber);
        if (w>=900) ui.metric(472,45,@"THRUST / WEIGHT",number(@"%.2f",d.thrust()/(9.81*d.mass())),mint);
    }
    ui.button(Action::open,w-445,h-57,84,33,@"Open  ⌘O");
    ui.button(Action::save,w-353,h-57,122,33,@"Save plane  ⌘S");
    ui.button(Action::defaultPlane,w-223,h-57,118,33,@"Restore default");
    ui.button(Action::resetView,w-97,h-57,69,33,@"Fit");
    ui.button(Action::buildCancel,w-272,26,94,37,@"Back   Esc");
    if (!clearance::check(d).empty()) ui.button(Action::partConflict,w-169,26,140,37,@"Review overlaps",true);
    else ui.button(Action::buildLaunch,w-169,26,140,37,@"Runway    ↵",true);
    for (int rail=0;rail<2;++rail) {
        const double x=rail?w-side-14:14;
        if (ui.painting) box(NSMakeRect(x,top-height,side,height),13,panel,.95,.18);
        for (int i=0;i<3;++i) {
            const int j=i+rail*3;
            const double y=top-i*height/3, row=height/3, width=(side-30)/3;
            const int k=d.*fields[j];
            if (ui.painting) {
                NSString* titles[]={@"Fuselage",@"Main wing",@"Jet power",@"Landing gear",@"Fuel tanks",@"Tail"};
                NSString* specs[]={
                    [NSString stringWithFormat:@"%.1f m   ·   %.0f kg",frame.length,frame.mass],
                    [NSString stringWithFormat:@"%.0f m span   ·   %.0f m²",wing.span,wing.area],
                    number(@"%.1f kN total thrust",d.thrust()/1000),
                    number(@"%.1f m/s sink limit",solar::landingGears[d.gear].maxSink),
                    number(@"%.0f kg fuel",d.capacity()),number(@"%.0f°/s pitch rate",solar::tails[d.tail].pitchRate)};
                if (i) line(x+13,y,x+side-13,y,dim,.21);
                text(titles[j],x+13,y-.19*row,14,white,0,false,0,true);
                text([NSString stringWithFormat:@"%02d",j+1],x+side-13,y-.19*row,11,dim,1,true);
                text(specs[j],x+13,y-.81*row,12,mint,0,true);
            }
            for (int n=0;n<3;++n) {
                const char* names[]={solar::airframes[n].name,solar::wings[n].name,solar::jets[n].name,
                                     solar::landingGears[n].name,solar::airTanks[n].name,solar::tails[n].name};
                ui.button(Action(int(Action::aircraftPart1)+3*j+n),x+10+n*(width+5),y-row*.66,
                          width,row*.32,label(names[j]),false,k==n);
            }
        }
    }
}

NSString* phase(const Flight& f) {
    if (f.phase==Flight::Phase::ready) return @"Ready for takeoff";
    if (f.stress.failed()) return [lab::member(f.stress) stringByAppendingString:@" failure"];
    if (f.strike!=Flight::Strike::none)
        return @[@"",@"Wing strike",@"Jet strike",@"Tank strike",@"Tail strike"][int(f.strike)];
    if (f.done()) return f.success()?@"Landed":f.onRunway()?@"Hard landing":@"Off runway";
    if (f.paused) return @"Paused";
    if (f.stalled) return @"Stall  ·  lower nose";
    return f.phase==Flight::Phase::roll?@"Takeoff roll":@"Airborne";
}

void hud(const Flight& f,UI& ui) {
    const auto [w,h]=ui.size;
    const bool ready=f.phase==Flight::Phase::ready,active=!ready && !f.done();
    const double x=(w-std::min(w-28,960.))*.5, width=w-2*x, step=(width-27)/8;
    if (ui.painting) {
        box(NSMakeRect(14,h-69,w-28,55),12,panel,.95,.18);
        text(phase(f),30,h-41,17,f.stalled||f.phase==Flight::Phase::crashed?danger:mint,0,false,0,true);
        if (w>=944) text(number(@"T+ %.1f s",f.seconds()),242,h-41,12,dim,0,true);
        box(NSMakeRect(14,h-247,159,168),12,panel,.90,.17);
        ui.metric(29,h-108,@"AIRSPEED",number(@"%.1f m/s",f.speed()),cyan);
        ui.metric(29,h-162,@"HEIGHT",number(@"%.1f m",f.y));
        ui.metric(29,h-215,@"CLIMB",number(@"%+.1f m/s",f.vy));
        box(NSMakeRect(w-173,h-247,159,168),12,panel,.90,.17);
        ui.metric(w-158,h-108,@"PITCH / BANK",[NSString stringWithFormat:@"%+.1f° %+.1f°",f.pitch,f.bank]);
        ui.metric(w-158,h-162,@"ANGLE OF ATTACK",number(@"%+.1f°",f.alpha),f.stalled?danger:white);
        ui.metric(w-158,h-215,@"FUEL",number(@"%.1f kg",f.fuel));
        box(NSMakeRect(14,h-338,159,81),12,panel,.90,.17);
        text(f.stress.failed()?@"OVERLOAD":@"STRUCTURAL LOAD",29,h-275,10,
             f.stress.failed()?danger:dim,0,true,.55,true);
        lab::stressGauge(f.stress,29,h-321,129);
        box(NSMakeRect(w-173,h-362,159,105),12,panel,.90,.17);
        auto surface=[&](int i,NSString* label,double angle,double maxAngle) {
            const auto y=h-274-23*i;
            text(label,w-161,y,11,white);
            text(number(@"%+.1f°",angle),w-27,y,11,cyan,1,true);
            const auto mid=w-87;
            line(mid-15,y,mid+15,y,dim,.4,2);
            dotAt(mid+15*angle/maxAngle,y,3,amber,1);
        };
        surface(0,@"Elevator",f.deflection.elevator,25);
        surface(1,@"Ailerons",f.deflection.aileron,20);
        surface(2,@"Rudder",f.deflection.rudder,25);
        surface(3,@"Flaps",f.deflection.flap,30);
        if (active) {
            box(NSMakeRect(w/2-172,h-139,344,60),9,panel,.9,.13);
            text([NSString stringWithFormat:@"Heading %03.0f°   ·   Runway offset %+.0f m",
                  std::fmod(f.heading+450.,360.),f.z],w/2,h-96,12,white,.5,true);
            text([NSString stringWithFormat:@"Roll %+.2f   Yaw %+.2f   Pitch %+.2f kN·m",
                  f.moment.x*.001,-f.moment.y*.001,f.moment.z*.001],w/2,h-121,11,cyan,.5,true);
        }
    }
    if (ui.painting && !f.done()) {
        box(NSMakeRect(x,14,width,153),13,panel,.95,.16);
        text(number(@"Throttle %.0f%%",100*f.throttle),x+12,109,12,mint,0,true);
        text(number(f.sas?@"Nose %+.0f°":@"Elevator %+.0f°",f.pitchTarget),x+12+2*step,109,12,cyan,0,true);
        text(number(f.sas?@"Bank %+.0f°":@"Ailerons %+.0f°",f.bankTarget),x+12+4*step,109,12,cyan,0,true);
        text(number(@"%.2g× time",Flight::rates[f.rate]),x+12+6*step,109,12,dim,0,true);
        if (ready) {
            box(NSMakeRect(w/2-206,177,412,39),10,panel,.93,.14);
            text(f.automatic?@"Guidance climbs to 250 m. Use pitch or bank to take over.":
                  number(@"Manual  ·  Pitch up above %.1f m/s",1.2*f.design.stallSpeed()),
                  w/2,196,12,white,.5);
        }
    }
    ui.button(Action::orbitalMap,w-370,h-58,86,33,@"Map   M");
    ui.button(Action::save,w-276,h-58,86,33,@"Save  ⌘S");
    ui.button(Action::hide,w-182,h-58,69,33,@"HUD  H");
    ui.button(Action::exitGround,w-105,h-58,78,33,@"Exit  Esc");
    if (!active) {
        ui.button(Action::spaceCenter,w-565,h-58,103,33,@"Space center");
        ui.button(Action::buildPlane,w-455,h-58,78,33,@"Hangar");
    }
    if (f.done()) {
        if (ui.painting) {
            box(NSMakeRect(x,14,width,76),13,panel,.95,.16);
            ui.metric(x+19,52,@"VERTICAL SPEED",number(@"%.1f m/s",f.vy));
            if (f.stress.failed()) ui.metric(x+2*step,52,@"OVERLOAD",number(@"%.1f%%",100*f.stress.ratio),danger);
            else ui.metric(x+2*step,52,@"GEAR LIMIT",number(@"%.1f m/s",solar::landingGears[f.design.gear].maxSink));
            ui.metric(x+3.8*step,52,@"LATERAL SPEED",number(@"%.1f m/s",f.vz));
        }
        ui.button(Action::reset,x+5.7*step,33,2.3*step,38,@"Fly again    R",true);
        return;
    }
    if (ui.painting) {
        text(number(@"Rudder bias %+.0f°",f.rudderTarget),x+13,142,12,white,0,true);
        text(number(@"Flap target %.0f°",f.flapTarget),x+13+4.4*step,142,12,white,0,true);
    }
    ui.button(Action::rudderLeft,x+13+1.6*step,128,.78*step-4,28,@"Left   Q");
    ui.button(Action::rudderCenter,x+13+2.38*step,128,.99*step-4,28,@"Center   V");
    ui.button(Action::rudderRight,x+13+3.37*step,128,.78*step-4,28,@"Right   E");
    ui.button(Action::cycleFlaps,x+13+6*step,128,2*step-5,28,@"Cycle flaps   F",false,f.flapTarget!=0);
    auto control=[&](Action action,int i,NSString* title,bool chosen=false) {
        ui.button(action,x+13+i*step,64,step-5,30,title,false,chosen);
    };
    control(Action::throttleDown,0,@"Less   ↓");
    control(Action::throttleUp,1,@"More   ↑");
    control(Action::pitchDown,2,@"Down   S");
    control(Action::pitchUp,3,@"Up   W");
    control(Action::steerLeft,4,@"Left   A");
    control(Action::steerRight,5,@"Right   D");
    control(Action::slower,6,@"Slower   −");
    control(Action::faster,7,@"Faster   +");
    ui.button(Action::reset,x+13,24,1.25*step-6,32,@"Reset    R");
    ui.button(Action::resetView,x+13+1.25*step,24,1.25*step-6,32,@"Fit camera");
    ui.button(Action::groundCut,x+13+2.5*step,24,1.4*step-6,32,@"Cut thrust   X");
    ui.button(Action::groundAuto,x+13+3.9*step,24,1.08*step-6,32,
              @"Guide  G",false,f.automatic);
    ui.button(Action::cycleSas,x+13+4.98*step,24,1.22*step-6,32,
              f.sas?@"SAS on  T":@"SAS off  T",false,f.sas);
    ui.button(ready?Action::groundLaunch:Action::play,
              x+13+6.2*step,24,1.8*step-5,32,ready?@"Take off     ↵":
              f.paused?@"Resume    Space":@"Pause    Space",true);
}

void controls(const Atlas& a,UI& ui) {
    if (a.airframe) editor(*a.airframe,ui);
    else if (a.plane && !a.cinematic) hud(*a.plane,ui);
}
} // namespace

void draw(const Atlas& a,NSSize size,Action hovered) {
    UI ui{size,hovered,{},true};
    controls(a,ui);
}

Action pick(const Atlas& a,NSPoint location,NSSize size) {
    UI ui{size,Action::none,location,false};
    controls(a,ui);
    return ui.hit;
}

void perform(Atlas& a,Action action) {
    if (a.airframe) {
        auto& d=*a.airframe;
        if (action>=Action::aircraftPart1 && action<=Action::aircraftPart18) {
            const int index=int(action)-int(Action::aircraftPart1);
            d.*fields[index/3]=index%3;
        } else if (action==Action::defaultPlane) d={};
        else if (action==Action::buildCancel || action==Action::exitGround) a.airframe.reset();
        else if (action==Action::buildLaunch && d.valid() && clearance::check(d).empty()) {
            a.planeDesign=d;
            a.plane.emplace(d);
            a.airframe.reset();
            a.chase={-1.19,.25,1,0};
            a.cinematic=false;
        }
        return;
    }
    if (!a.plane) return;
    auto& f=*a.plane;
    switch (action) {
        case Action::buildPlane:
            if (f.phase==Flight::Phase::ready || f.done()) {
                a.parkedChase=a.chase;
                a.chase={-.68,.31,1,0};
                a.airframe=a.planeDesign;
                a.cinematic=false;
            }
            return;
        case Action::exitGround: a.plane.reset(); return;
        case Action::groundLaunch: return f.launch();
        case Action::groundAuto: return f.setAutopilot(!f.automatic);
        case Action::cycleSas: return f.setSas(!f.sas);
        case Action::throttleUp: return f.adjust(.05,0);
        case Action::throttleDown: return f.adjust(-.05,0);
        case Action::groundCut: return f.adjust(-1,0);
        case Action::pitchUp: return f.adjust(0,1);
        case Action::pitchDown: return f.adjust(0,-1);
        case Action::steerLeft: return f.adjust(0,0,-5);
        case Action::steerRight: return f.adjust(0,0,5);
        case Action::rudderLeft: return f.rudder(-5);
        case Action::rudderRight: return f.rudder(5);
        case Action::rudderCenter: return f.rudder(-f.rudderTarget);
        case Action::cycleFlaps: return f.setFlaps((f.flapTarget+15)%45);
        case Action::slower: f.rate=std::max(0,f.rate-1); return;
        case Action::faster: f.rate=std::min(int(f.rates.size()-1),f.rate+1); return;
        case Action::play:
            if (!f.done() && f.phase!=Flight::Phase::ready) f.paused=!f.paused;
            return;
        case Action::reset: a.plane.emplace(a.planeDesign); a.cinematic=false; return;
        default: return;
    }
}

NSString* description(const Atlas& a) {
    if (a.airframe) return [NSString stringWithFormat:@"Aircraft hangar, takeoff mass %.0f kg, stall speed %.1f m/s",
                           a.airframe->mass(),a.airframe->stallSpeed()];
    const auto& f=*a.plane;
    return [NSString stringWithFormat:@"%@, airspeed %.1f m/s, height %.1f m, pitch %.1f°, bank %.1f°",
            phase(f),f.speed(),f.y,f.pitch,f.bank];
}
} // namespace viewer::aviation
