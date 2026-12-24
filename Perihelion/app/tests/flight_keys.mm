#define PERIHELION_VIEW_TEST
#include "../main.mm"
#include <iostream>
#include <stdexcept>

namespace {
using namespace viewer;
namespace keys=flightKeys;
using V=perihelion::Vec3;
void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

void axes() {
    keys::Input stick;
    check(!stick.engaged(),"Stick should start neutral");
    stick.held['w']=stick.held['d']=stick.held['q']=true;
    check(stick.rotation(false,false)==V{-1,-1,1},"Pitch, roll and yaw must be independent");
    stick.held['s']=true;
    check(stick.rotation(true,false)==V{0,-.25,.25},"Opposites should cancel only one axis");
    stick.held['w']=false;
    check(stick.rotation(true,false)==V{.25,-.25,.25},"Release one of two opposite keys");
    stick={};
    for (int i=0;i<70;++i) stick.trimKey('s');
    stick.trimKey('a');
    check(stick.rotation(false,false)==V{1,0,-.02},"Bounded trim");
    stick.trimKey('x');
    check(!stick.engaged(),"Reset trim");

    stick.held['i']=stick.held['j']=stick.held['h']=true;
    check(stick.jets(false,false)==V{1,1,1},"Translation uses forward, down, left body axes");
    stick.held['s']=stick.held['d']=stick.held[keys::backKey]=true;
    check(stick.jets(false,true)==V{} && stick.rotation(false,true)==V{},"Linear docking has independent aliases");
    stick.held['i']=stick.held['j']=stick.held['h']=false;
    check(stick.jets(true,true)==V{-.25,-.25,-.25},"Fine docking translation");
    check(stick.jets(true,false)==V{},"No modifier jets in staging mode");
}

void runway() {
    Atlas a{SolarSnapshot{}};
    auto& plane=a.plane.emplace();
    check(keys::space(a)==Action::groundLaunch,"Space starts a runway roll");
    a.stagingLocked=true;
    check(keys::space(a)==Action::none,"Launch lock");
    a.stagingLocked=false;
    plane.launch();
    check(keys::space(a)==Action::none && !plane.paused,"Space cannot pause a plane");
    auto hold=keys::Stabilization::read(a);
    hold.toggle(a);
    check(!plane.sas && !plane.automatic,"Momentary free flight");
    hold.restore(a);
    check(plane.sas && plane.automatic,"Release returns to guidance");
    keys::Input controls;
    controls.held['s']=controls.held['e']=controls.held['a']=true;
    controls.apply(a);
    check(plane.stick==V{1,1,-1} && !plane.automatic,"Independent runway controls");
    a.precisionControl=true;
    controls.apply(a);
    check(plane.stick==V{.25,.25,-.25},"Precision plane controls");
    keys::Input{}.apply(a);
    check(plane.stick==V{},"Release restores neutral controls");
    a.flightMap=true;
    plane.rate=5;
    keys::normalSpeed(a);
    check(plane.rates[plane.rate]==1 && a.flightMap,"Map exits warp on the same flight");
}

void ascent() {
    Atlas a{SolarSnapshot{}};
    auto& up=a.ascent.emplace();
    check(keys::space(a)==Action::groundLaunch,"Space launches from the pad");
    const auto initial=up.throttle;
    a.perform(Action::throttleDown);
    check(up.throttle==initial-.05 && !up.autopilot,"Throttle down on the pad");
    a.perform(Action::throttleUp);
    check(up.throttle==initial && up.phase==solar::Ascent::Phase::ready,"Throttle up keeps rocket on pad");
    up.phase=solar::Ascent::Phase::booster;
    check(keys::space(a)==Action::separate,"Space stages a flying rocket");
    a.stagingLocked=true;
    check(keys::space(a)==Action::none,"Separation lock");
    a.stagingLocked=false;
    a.dockingKeys=true;
    check(keys::space(a)==Action::none,"Docking cannot stage");
    up.setSAS(keys::SAS::prograde);
    auto hold=keys::Stabilization::read(a);
    hold.toggle(a);
    check(up.sas==keys::SAS::direct,"Temporary direct control");
    hold.restore(a);
    check(up.sas==keys::SAS::prograde,"Restore the previous SAS mode");
    keys::Input controls;
    controls.held['w']=controls.held['d']=controls.held['n']=true;
    up.jets.rcs=false;
    controls.apply(a);
    check(up.jets.translation==V{},"Inactive jets are gated");
    up.jets.rcs=true;
    controls.apply(a);
    check(up.jets.translation==V{-1,1,-1} && up.sas==keys::SAS::prograde,"Linear docking");
    a.dockingLinear=false;
    controls.apply(a);
    check(up.jets.translation==V{-1,0,0} && up.sas==keys::SAS::free,"Rotational docking");
    a.dockingKeys=false;
    a.tape.now=1;
    a.tape.end=3;
    a.tape.play=-1;
    up.rate=4;
    check(keys::space(a)==Action::none,"No separation during review");
    keys::normalSpeed(a);
    check(a.tape.reviewScale==4 && a.tape.play==-1 && up.rate==4,"Warp stop must preserve rewind direction and recorded rate");
}

void fleetFlight() {
    Atlas a{SolarSnapshot{}};
    fleet::practice(a);
    check(a.controlOpen && a.fleet.size()==3,"Fleet scenario should produce three parked ships");
    a.perform(Action::fleetFly);
    check(a.orbitalPilot(),"Enter orbit from Mission Control");
    const int first=a.shipId;
    a.orbital->paused=false;
    a.perform(Action::orbitalMap);
    check(keys::switchPilot(a,1) && a.shipId!=first,"Next flyable ship");
    check(a.flightMap && !a.orbital->paused,"Switch preserves map and running clock");
    check(keys::switchPilot(a,-1) && a.shipId==first,"Previous flyable ship");
    auto& p=a.orbital->pilot;
    p.jets.rcs=true;
    a.dockingKeys=a.dockingLinear=true;
    keys::Input controls;
    controls.held['a']=controls.held['s']=controls.held[keys::forwardKey]=true;
    controls.apply(a);
    check(p.jets.translation==V{1,-1,1} && p.stick==V{},"Docking translation into selected craft");
    keys::Input{}.apply(a);
    check(p.jets.translation==V{} && p.stick==V{},"Center selected craft");
}

void keyboard() {
    auto view=[[OrbitView alloc] initWithFrame:NSMakeRect(0,0,1024,768)];
    [view control:Action::atlas];
    [view control:Action::spaceCenter];
    auto& a=*[view testDisplay]->atlas;
    auto key=[&](unichar c,bool down=true,NSEventModifierFlags flags=0) {
        auto text=[NSString stringWithCharacters:&c length:1];
        auto event=[NSEvent keyEventWithType:down?NSEventTypeKeyDown:NSEventTypeKeyUp
            location:NSZeroPoint modifierFlags:flags timestamp:0 windowNumber:0 context:nil
            characters:text charactersIgnoringModifiers:text isARepeat:NO keyCode:0];
        if (down) [view keyDown:event];
        else [view keyUp:event];
    };
    key('a'); key('\r'); key(' ');
    check(a.plane && a.plane->phase==solar::PlaneFlight::Phase::roll,"Keyboard runway launch");
    auto& f=*a.plane;
    key('b'); key('s'); key('d');
    check(f.brakes && f.stick==V{1,0,1},"Simultaneous brakes, pitch, yaw");
    key('d',false);
    check(f.stick==V{1,0,0},"Release only yaw");
    key('b',false); key('s',false);
    check(!f.brakes && f.stick==V{},"Release brakes and pitch");
    key('f'); check(!f.sas,"Momentary SAS inversion");
    key('f',false); check(f.sas,"Key up restores SAS");
    key('s',true,NSEventModifierFlagOption);
    check(f.stick==V{.02,0,0},"Option trim");
    key(27); key(27); key('m'); key('m');
    check(f.stick==V{.02,0,0},"Esc and map preserve pilot trim");
    key('x',true,NSEventModifierFlagOption);
    check(f.stick==V{} && f.throttle>0,"Trim reset keeps engine power");
    key('x'); check(f.throttle==0,"Cutoff");
    key('z'); check(f.throttle==1,"Full power");
    key('m'); key('.');
    check(a.flightMap && f.rates[f.rate]==2,"Map warp increase");
    key(','); key(','); check(f.rates[f.rate]==.5,"Map warp decrease");
    key('/'); check(f.rates[f.rate]==1,"Map warp reset");
    key('m'); key('n',true,NSEventModifierFlagOption);
    check(!a.flightMap && !a.showNavball,"Mac navball shortcut");
    f=solar::PlaneFlight::finalApproach();
    key('l'); check(!f.automatic && !f.landingGuide,"Disengage runway guidance");
    key('l'); check(f.automatic && f.landingGuide,"Recapture a straight final");
}
}

int main() {
    @autoreleasepool {
        try {
            axes();
            runway();
            ascent();
            fleetFlight();
            keyboard();
            std::cout<<"Vehicle controls passed\n";
        } catch (const std::exception& e) {
            std::cerr<<e.what()<<'\n';
            return 1;
        }
    }
}
