#include "ground.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace solar {
namespace {
constexpr double radians=std::numbers::pi/180;
constexpr double stepSeconds=1./Ground::hz;
}

double Ground::terrain(double x) {
    // Both concrete pads join the same smooth, repeatable terrain that is drawn.
    const double d=std::min(std::abs(x),std::abs(x-target));
    const double u=std::clamp((d-padRadius)/18.,0.,1.);
    return u*u*(3-2*u)*(3.1+1.55*std::sin(.093*x-2.8)+.5*std::sin(.33*x)+.21*std::cos(.64*x));
}

bool Ground::success() const {
    return phase==Phase::landed && std::abs(x-target)<=touchdownRadius;
}

void Ground::launch() {
    if (phase!=Phase::ready) return;
    if (automatic) guide();
    // Stay on the hold-downs until the vertical component can lift the craft.
    if (fuel>0 && maxThrust*throttle*std::cos(tilt*radians)>mass()*gravity)
        phase=Phase::flying;
}

void Ground::adjust(double power, double degrees) {
    if (done()) return;
    automatic=false;
    throttle=std::clamp(throttle+power,0.,1.);
    tilt=std::clamp(tilt+degrees,-35.,35.);
}

void Ground::guide() {
    // Feedback commands accelerations. Neither the trajectory nor touchdown
    // velocity is prescribed. Manual and guided flight use the same integrator.
    const double miss=target-x;
    if (y>=ceiling-1 && std::abs(miss)<1 && std::abs(vx)<1)
        approaching=true;
    const double wantX=(!approaching && y<18) ? 0 : std::clamp(.65*miss,-15.,15.);
    // Slow before reaching the target. Leave margin below the available
    // 5 m/s² braking acceleration for the response time of the controller.
    const double headroom=ceiling-y;
    const double brakingSpeed=std::sqrt(2*2.7*std::max(0.,headroom));
    const double wantY=approaching ? -std::clamp(.36*y+.55,.65,17.)
                                  : std::min(brakingSpeed,std::clamp(.75*headroom,-12.,23.));
    const double ax=std::clamp(1.5*(wantX-vx),-4.5,4.5);
    const double ay=gravity+std::clamp(1.8*(wantY-vy),-5.,8.);
    tilt=std::clamp(std::atan2(ax,ay)/radians,-35.,35.);
    throttle=std::clamp(mass()*std::hypot(ax,ay)/maxThrust,0.,1.);
}

void Ground::step() {
    if (automatic) guide();
    // T = mass flow * effective exhaust speed. Limit by remaining propellant
    // and integrate with mean mass and a midpoint estimate of quadratic drag.
    const double spent=std::min(fuel,thrust()*stepSeconds/exhaustSpeed);
    const double m=mass()-.5*spent;
    const double a=spent*exhaustSpeed/(m*stepSeconds);
    const double ax=a*std::sin(tilt*radians), ay=a*std::cos(tilt*radians)-gravity;
    const auto drag=[m](double u,double v,double altitude) {
        constexpr double cdArea=4.; // m², synthetic vehicle
        const double density=1.225*std::exp(-altitude/8500.);
        return .5*density*cdArea*std::hypot(u,v)/m;
    };
    const double first=drag(vx,vy,y);
    const double u=vx+.5*stepSeconds*(ax-first*vx);
    const double v=vy+.5*stepSeconds*(ay-first*vy);
    const double mid=drag(u,v,y+.5*stepSeconds*vy);
    x+=stepSeconds*u;
    y+=stepSeconds*v;
    vx+=stepSeconds*(ax-mid*u);
    vy+=stepSeconds*(ay-mid*v);
    peak=std::max(peak,y);
    fuel-=spent;
    ++steps;
    if (y<=terrain(x)) {
        // Retain the sampled arrival velocities for the flight report.
        y=terrain(x);
        const bool gentle=std::abs(vy)<=maxVertical && std::abs(vx)<=maxLateral && std::abs(tilt)<=maxTilt;
        phase=gentle ? Phase::landed : Phase::crashed;
        throttle=0;
    }
}

void Ground::advance(std::chrono::nanoseconds elapsed) {
    if (phase!=Phase::flying || paused || elapsed.count()<=0) return;
    // At every available rate an integer number of steps fits in one wall second.
    fraction+=std::uint64_t(elapsed.count())*std::uint64_t(hz*rates[rate]);
    while (fraction>=1'000'000'000 && !done()) {
        fraction-=1'000'000'000;
        step();
    }
}
} // namespace solar
