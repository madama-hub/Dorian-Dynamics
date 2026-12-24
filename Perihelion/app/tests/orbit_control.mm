#include "orbital_flight.hpp"

#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace std::chrono_literals;
using viewer::Atlas;
using viewer::Action;
namespace flight=viewer::orbitalFlight;
using V=perihelion::Vec3;

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

Atlas insertion() {
    Atlas a{viewer::SolarSnapshot{}};
    a.launchInclination=53;
    auto& s=a.ascent.emplace();
    s.phase=solar::Ascent::Phase::orbit;
    s.state=solar::Orbit{400,0}.insert();
    s.state.velocity=s.state.velocity-solar::launchFrame(solar::earth::spin(s.state.position),-53);
    s.attitude.orientation=solar::Quaternion::fromRotation({0,0,std::numbers::pi/2});
    s.attitude.omega={.025,0,0};
    s.jets.momentum={284.,0,0};
    s.jets.propellant=51;
    s.fuel=s.design.fuel()-95000.;
    const auto mass=s.mass();
    check(flight::insert(a),"Insertion failed");
    auto& o=*a.orbital;
    o.rateIndex=0;
    const auto& p=o.pilot;
    const auto forward=p.attitude.orientation.rotate({1,0,0});
    check(norm(forward-solar::launchFrame({0,1,0},53))<1.e-12,"Incorrect launch plane");
    check(norm(p.attitude.omega-perihelion::Vec3{.025,0,0}-p.attitude.orientation.conjugate().rotate({0,0,solar::earth::omega}))<1e-14 && p.jets.momentum.x==284. && p.jets.propellant==51,"Lost hardware state");
    check(std::abs(mass-p.body(*o.vehicle,o.active).mass)<1.e-8,"Mass changed at insertion");
    auto legacy=flight::legacyPilot(o.time,*o.vehicle,o.active);
    check(norm(legacy.attitude.orientation.rotate({1,0,0})-forward)<1.e-12,"Legacy vehicle prograde");
    return a;
}

void coast() {
    auto a=insertion();
    auto& o=*a.orbital;
    auto reference=o.time;
    solar::Timeline::Ticks fraction=0;
    reference.advanceFlight(1024s,fraction);
    o.rateIndex=10;
    flight::advance(a,1s);
    check(o.time.displayCraft()==reference.displayCraft() && o.fraction==fraction,
          "Reaction wheels altered the gravitational coast");
    check(o.pilot.jets.propellant==51 && o.time.run().flight()->burns.empty(),"Disarmed jets fired");
    check(o.pilot.jets.saturation()<=1. && norm(o.pilot.attitude.omega)<=4.,"Unbounded angular motion");
}

void pulses() {
    auto a=insertion();
    auto& o=*a.orbital;
    auto& p=o.pilot;
    p.attitude.omega={};
    p.jets.rcs=true;
    p.jets.translation={1,0,0};
    const auto initial=p.mass(*o.vehicle,o.active);
    auto b=a;
    flight::advance(a,1s);
    for (auto part:{34ms,75ms,152ms,150ms,589ms}) flight::advance(b,part);
    const auto& events=o.time.run().flight()->burns;
    check(events.size()==8 && events==b.orbital->time.run().flight()->burns &&
          o.time.displayCraft()==b.orbital->time.displayCraft(),"Impulse timing depends on redraws");
    V total{};
    for (const auto& event:events) total=total+event.deltaV;
    const double ve=9.80665*solar::Actuators::isp(0.);
    const double expected=ve*std::log(initial/p.mass(*o.vehicle,o.active));
    check(norm(total-expected*solar::launchFrame({0,1,0},53))<1.e-10,"Vacuum delta-v or frame mismatch");
    p.jets.translation={};
    flight::advance(a,37ms);
    const auto before=o.time.displayCraft();
    const auto fraction=o.fraction;
    const double fuel=p.jets.propellant;
    flight::perform(a,Action::groundLaunch);
    check(!a.orbital && a.mapPilot && a.mapPilot->remainder==37'000'000,"Map lost pilot clock");
    flight::resume(a);
    check(a.orbital->time.displayCraft()==before && a.orbital->pilot.jets.propellant==fuel &&
          a.orbital->fraction==fraction,
          "Map resume changed orbit or propellant");
}

void rotationalExchange() {
    const solar::Rocket design;
    solar::OrbitControl p;
    p.fuel=13000;
    p.sas=false;
    p.setStick(.2,.8,-.25);
    double peak=0.;
    for (int i=0;i<32;++i) {
        // The fluid moves during every control interval. Use the same
        // current tensor and liquid angular momentum as the live flight.
        check(p.step(p.body(design,1))==V{},"Wheels generated a translation");
        const auto body=p.body(design,1);
        const auto net=body.momentum(p.attitude.omega)+body.liquidMomentum+p.jets.momentum;
        peak=std::max(peak,norm(net));
        check(norm(net)<1.e-7,"Wheel angular momentum exchange");
    }
    std::cout<<"Peak wheel + bus + liquid angular momentum "<<peak<<" kg m²/s\n";
    check(p.jets.saturation()>.999 && p.attitude.omega.x>0,"Wheel saturation or roll direction");
    p.jets.wheels=false;
    p.jets.rcs=true;
    p.jets.propellant=.001;
    p.jets.translation={0,1,0};
    check(norm(p.step(p.body(design,1)))>0 && p.jets.propellant==0 &&
          p.step(p.body(design,1))==V{},"Partial last pulse");
}
}

int main() {
    @autoreleasepool {
        try {
            coast();
            pulses();
            rotationalExchange();
            std::cout << "Inertial handoff, coast, pulse timing, mass, wheels and map resume passed\n";
        } catch (const std::exception& e) {
            std::cerr << "Orbit controls: " << e.what() << '\n';
            return 1;
        }
    }
}
