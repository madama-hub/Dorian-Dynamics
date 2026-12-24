#include "aviation.hpp"
#include "cockpit.hpp"
#include "clearance.hpp"
#include "lab.hpp"
#include "display.hpp"
#include "hud.hpp"
#include "fleet.hpp"
#include <numbers>

namespace viewer::aviation {
namespace {
using namespace drawing;
using Flight=solar::PlaneFlight;
using Aircraft=solar::Aircraft;
using hud::muted;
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
        const auto color=hud::control(rect,{.hot=hovered==action,.selected=chosen,.primary=primary,
                                            .radius=primary?h*.5:std::min(13.,h*.5)});
        text(title,NSMidX(rect),NSMidY(rect),primary?14:w<64?11:13,color,.5,false,0,true);
    }
    void metric(double x,double y,NSString* title,NSString* value,Color c=white) {
        text(title,x,y+10,11,muted);
        text(value,x,y-9,15,c,0,false,0,true);
    }
};

void editor(const Aircraft& d,UI& ui) {
    const auto [w,h]=ui.size;
    const auto side=std::clamp(w*.233,198.,248.);
    const double height=std::min(h-180,450.), top=h*.5+height*.5;
    // Only the hovered catalogue specification previews a different choice.
    // Summary metrics and the vehicle always describe the committed selection.
    const int preview=int(ui.hovered)-int(Action::aircraftPart1);
    auto compared=d;
    if (preview>=0 && preview<int(fields.size())*3) compared.*fields[preview/3]=preview%3;
    const auto& frame=solar::airframes[compared.airframe];
    const auto& wing=solar::wings[compared.wing];
    if (ui.painting) {
        hud::surface(NSMakeRect(14,h-62,176,44),22);
        text(@"Aircraft hangar",33,h-40,17,white,0,false,0,true);
        hud::surface(NSMakeRect(w-452,h-62,438,44),22);
        hud::surface(NSMakeRect(14,16,w>=960?585:423,57),21);
        hud::surface(NSMakeRect(w-340,21,326,47),23);
        ui.metric(31,45,@"Takeoff mass",number(@"%.0f kg",d.mass()));
        ui.metric(168,45,@"Wing loading",number(@"%.0f kg/m²",d.mass()/d.area()));
        ui.metric(304,45,@"Stall speed",number(@"%.1f m/s",d.stallSpeed()));
        if (w>=960) ui.metric(472,45,@"Thrust to weight",number(@"%.2f",d.thrust()/(9.81*d.mass())));
    }
    ui.button(Action::open,w-445,h-57,84,33,@"Open");
    ui.button(Action::save,w-353,h-57,122,33,@"Save");
    ui.button(Action::defaultPlane,w-223,h-57,118,33,@"Reset");
    ui.button(Action::resetView,w-97,h-57,69,33,@"Fit");
    ui.button(Action::buildCancel,w-334,26,65,37,@"Back");
    if (!clearance::check(d).empty()) ui.button(Action::partConflict,w-263,26,241,37,@"Review overlaps",true);
    else {
        ui.button(Action::practiceLanding,w-263,26,127,37,@"Final approach");
        ui.button(Action::buildLaunch,w-130,26,109,37,@"Runway",true);
    }
    for (int rail=0;rail<2;++rail) {
        const double x=rail?w-side-14:14;
        if (ui.painting) hud::surface(NSMakeRect(x,top-height,side,height),19);
        for (int i=0;i<3;++i) {
            const int j=i+rail*3;
            const double y=top-i*height/3, row=height/3, width=(side-30)/3;
            const int k=d.*fields[j];
            if (ui.painting) {
                NSString* titles[]={@"Fuselage",@"Main wing",@"Engine",@"Landing gear",@"Fuel tanks",@"Tail"};
                NSString* specs[]={
                    [NSString stringWithFormat:@"%.1f m   ·   %.0f kg",frame.length,frame.mass],
                    [NSString stringWithFormat:@"%.0f m span   ·   %.0f m²",wing.span,wing.area],
                    number(@"%.1f kN thrust",compared.thrust()/1000),
                    number(@"%.1f m/s sink limit",solar::landingGears[compared.gear].maxSink),
                    number(@"%.0f kg fuel",compared.capacity()),number(@"%.0f°/s pitch trim",solar::tails[compared.tail].pitchRate)};
                if (i) line(x+15,y,x+side-15,y,white,.1);
                text(titles[j],x+15,y-.19*row,14,white,0,false,0,true);
                box(NSMakeRect(x+8,y-row*.66-2,side-16,row*.32+4),15,white,.036);
                text(specs[j],x+15,y-.81*row,12,compared.*fields[j]==k?muted:hud::mint);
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
    if (f.strike==Flight::Strike::gear) return @"Landing gear strike";
    if (f.strike!=Flight::Strike::none)
        return @[@"",@"Wing strike",@"Jet strike",@"Tank strike",@"Tail strike"][int(f.strike)];
    if (f.done()) return f.success()?@"Landed":f.onRunway()?@"Hard landing":@"Off runway";
    if (f.paused) return @"Paused";
    if (f.phase==Flight::Phase::rollout) return f.brakes || f.automatic?@"Rollout, braking":@"Rollout";
    if (f.landingGuide && f.automatic) return @"Final approach";
    if (f.stalled) return @"Stall  ·  lower nose";
    return f.phase==Flight::Phase::roll?@"Takeoff roll":@"Airborne";
}

void controls(const Atlas& a,UI& ui) {
    if (a.airframe) editor(*a.airframe,ui);
    else if (a.plane && !a.cinematic) {
        if (ui.painting) cockpit::draw(a,ui.size,ui.hovered);
        else ui.hit=cockpit::pick(a,ui.location,ui.size);
    }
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

static void depart(Atlas& a,bool approach) {
    if (a.airframe) a.planeDesign=*a.airframe;
    fleet::prepareLaunch(a,false);
    a.resetInstruments();
    if (approach) a.plane=Flight::finalApproach(a.planeDesign);
    else a.plane.emplace(a.planeDesign);
    a.airframe.reset();
    a.centerOpen=a.flightMap=a.cinematic=false;
    a.chase={-.5*std::numbers::pi,approach?.16:.23,approach?1.26:1.,0};
}

void practiceLanding(Atlas& a) { depart(a,true); }

void perform(Atlas& a,Action action) {
    if (a.airframe) {
        auto& d=*a.airframe;
        if (action>=Action::aircraftPart1 && action<=Action::aircraftPart18) {
            const int index=int(action)-int(Action::aircraftPart1);
            d.*fields[index/3]=index%3;
        } else if (action==Action::defaultPlane) d={};
        else if (action==Action::buildCancel || action==Action::exitGround) a.airframe.reset();
        else if ((action==Action::buildLaunch || action==Action::practiceLanding)
                 && d.valid() && clearance::check(d).empty())
            depart(a,action==Action::practiceLanding);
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
        case Action::landRunway:
            if (f.landingGuide && f.automatic) {
                f.setAutopilot(false);
                f.landingGuide=false;
            } else if (canCapture(f)) {
                f.landingGuide=true;
                f.setFlaps(15);
                f.setAutopilot(true);
            }
            return;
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
        case Action::reset:
            if (f.fromApproach) a.plane=Flight::finalApproach(a.planeDesign);
            else a.plane.emplace(a.planeDesign);
            a.cinematic=false;
            return;
        default: return;
    }
}

NSString* description(const Atlas& a) {
    if (a.airframe) return [NSString stringWithFormat:@"Aircraft hangar, takeoff mass %.0f kg, stall speed %.1f m/s",
                           a.airframe->mass(),a.airframe->stallSpeed()];
    const auto& f=*a.plane;
    return [NSString stringWithFormat:@"%@, airspeed %.1f m/s, height %.1f m, pitch %.1f°, bank %.1f°, gear %.0f percent extended%@",
            phase(f),f.speed(),f.height(),f.pitch,f.bank,100*f.gearExtension,
            f.brakes || (f.automatic && f.phase==Flight::Phase::rollout)?@", braking":@""];
}
} // namespace viewer::aviation
