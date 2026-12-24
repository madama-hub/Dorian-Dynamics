#include "earth.hpp"
#include "ascent.hpp"
#include "attitude.hpp"
#include "solar_snapshot.hpp"

#include <chrono>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono_literals;
using perihelion::Vec3;
using perihelion::Tracer;
void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

void frames() {
    const Tracer pad{{earthRadius,0,0},{}};
    const auto atZero=earth::inertial(pad,0);
    check(std::abs(atZero.velocity.y-465.101085)<1e-6,"Equatorial pad speed");
    const double t=12345.6;
    const Tracer local{{earthRadius+400000,1e5,-3e5},{12,7400,-230}};
    const auto inertial=earth::inertial(local,t,53);
    const auto fixed=earth::fixed(inertial,t);
    check(norm(fixed.position-launchFrame(local.position,53))<3e-9 &&
          norm(fixed.velocity-launchFrame(local.velocity,53))<3e-12,"Frame inverse");
    const auto a=earth::rotatingAcceleration(local.position,local.velocity,53);
    const auto external=earth::rotate(launchFrame(a,53)+2*earth::spin(fixed.velocity)
                      +earth::spin(earth::spin(fixed.position)),t);
    check(norm(external-earth::gravity(inertial.position))<1e-13,"Coriolis / centrifugal force");
    std::cout<<"Equatorial pad speed "<<atZero.velocity.y<<" m/s\n";
}

void regression() {
    const auto mu=initial[earthIndex].state.mu;
    const perihelion::Bodies sources{{mu,{},{}}};
    const double r=earthRadius;
    const auto equator=earth::figure.correction(mu,{r,0,0});
    const auto pole=earth::figure.correction(mu,{0,0,r});
    check(equator.x<0 && std::abs(equator.x+1.5*earth::figure.j2*mu/(r*r))<1e-14 &&
          std::abs(pole.z+2*equator.x)<1e-14,"J2 field on symmetry axes");
    // A secular first-order rate ignores short-period terms and O(J2^2).
    const Orbit orbit{400,516};
    const double ratio=r/orbit.radius();
    const double expected=-1.5*earth::figure.j2*ratio*ratio*std::cos(51.6*std::numbers::pi/180)
                          *day*360/orbit.period();
    const auto node=[&](unsigned steps) {
        const auto s=coast(orbit.insert(),sources,0,day,steps,r,earth::figure);
        const auto h=rotation::cross(s.position,s.velocity);
        return std::atan2(h.x,-h.y)*180/std::numbers::pi;
    };
    const double app=node(Timeline::perDay*flightSubsteps),fine=node(Timeline::perDay*flightSubsteps*2);
    std::cout<<"Ascending node in 24 h, secular "<<expected<<" deg, RK4 "<<app
             <<" deg, step halving change "<<std::abs(app-fine)<<" deg\n";
    check(std::abs(app/expected-1)<.02 && std::abs(app-fine)<1e-6,"Nodal regression");
}

void westbound() {
    Ascent launch;
    launch.planeDegrees=180;
    launch.setRecovery(true);
    launch.rate=0;
    launch.launch();
    launch.advance(1800s);
    check(launch.success(),"Westbound insertion");
    const auto probe=earth::inertial(launch.state,launch.seconds(),launch.planeDegrees);
    const auto h=rotation::cross(probe.position,probe.velocity);
    check(h.z<0 && launch.altitude()>=200000 &&
          std::abs(norm(probe.velocity)-std::sqrt(initial[earthIndex].state.mu/norm(probe.position)))<1e-6,
          "Earth spin applied with the wrong sign on a retrograde launch");
    std::cout<<"Westbound launch reached "<<launch.altitude()*.001<<" km at T+"<<launch.seconds()<<" s\n";
}

void forecast(bool zonal) {
    Timeline t;
    t.place({400,516});
    if (!zonal) {
        auto old=*t.run().flight();
        old.zonal=false;
        t=Timeline::restore(0,0,t.rate(),{initialState()},old);
    }
    Timeline::Ticks remainder=0;
    t.advanceFlight(11250ms,remainder);
    check(t.pulse({.1,-.15,.05}),"Fractional impulse");
    t.advanceFlight(5000ms,remainder);
    const auto bytes=viewer::SolarSnapshot{}.encodeTimeline(t);
    const auto arc=t.forecast();
    check(arc.path.size()>180 && !arc.impact && arc.path.front()==t.displayCraft().position &&
          viewer::SolarSnapshot{}.encodeTimeline(t)==bytes,"Prediction modified flight");
    auto flown=viewer::SolarSnapshot::decode(bytes).time;
    check(flown.run().flight()->zonal==zonal && flown.displayCraft()==t.displayCraft(),"Save gravity model");
    for (std::size_t i=1;i<arc.path.size();++i) {
        flown.singleStep(1);
        check(flown.displayCraft().position==arc.path[i],"Live trajectory differs from map");
    }
    std::cout<<(zonal?"J2":"Legacy")<<" forecast matched "<<arc.path.size()-1<<" future positions exactly\n";
}
}
int main() {
    frames();
    regression();
    westbound();
    forecast(true);
    forecast(false);
}
