#include "ground.hpp"
#include "atmosphere.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace solar {
namespace {
constexpr double radians=std::numbers::pi/180;
constexpr double stepSeconds=1./Ground::hz;
double smooth(double t) {
    t=std::clamp(t,0.,1.);
    return t*t*(3-2*t);
}
}

double Ground::terrain(double x,double z) {
    // Both concrete pads and the apron are level. Keep the original ridge
    // along the eastward hop and taper it to ground level on either side.
    const double dx=x-std::clamp(x,-125.,170.);
    const double dz=z-std::clamp(z,-90.,12.);
    if (dx==0 && dz==0) {
        const double d=std::min(x,target-x);
        if (d<=padRadius || std::abs(z)>=padRadius) return 0;
        const double ridge=3.1+1.55*std::sin(.093*x-2.8)+.5*std::sin(.33*x)+.21*std::cos(.64*x);
        return ridge*smooth((d-padRadius)/18.)*smooth(1.-std::abs(z)/padRadius);
    }

    // A continuous height field in local meters for both rendering and contact.
    const double hills=25+12*std::sin(.013*x)*std::cos(.016*z)
        +5*std::sin(.041*x+.028*z)+3*std::sin(.063*z-.018*x);
    const double range=std::hypot(x,z);
    const double ridges=470+225*std::sin(.0017*x+.0008*z)*std::cos(.0013*z)
        +90*std::cos(.0033*x-.004*z)+60*std::sin(.006*x+.007*z);
    const double terrain=smooth(std::hypot(dx,dz)/75.)*hills+smooth((range-800)/2300.)*ridges;
    // The hangars, roads and runway occupy a graded parcel just west of
    // the launch site. The same ground height feeds contact and rendering.
    const double east=x-campusEast;
    const double campus=std::max(std::abs(east)/221.,std::abs(z)/154.);
    const double strip=std::max(std::abs(east-183.)/57.,std::abs(z)/760.);
    const double shoulder=std::min(campus,strip);
    if (shoulder>=1.55) return terrain;
    return std::lerp(-.12,terrain,smooth((shoulder-1.)/.55));
}

double Ground::horizontalSpeed() const { return std::hypot(vx,vz); }
double Ground::padDistance() const { return std::hypot(x-target,z); }
double Ground::attitude() const {
    const double vertical=std::cos(tilt*radians)*std::cos(bank*radians);
    return std::acos(std::clamp(vertical,-1.,1.))/radians;
}

bool Ground::success() const {
    return phase==Phase::landed && padDistance()<=touchdownRadius;
}

void Ground::launch() {
    if (phase!=Phase::ready) return;
    if (automatic) guide();
    // Stay on the hold-downs until the vertical component can lift the craft.
    if (fuel>0 && maxThrust*throttle*std::cos(tilt*radians)*std::cos(bank*radians)>mass()*gravity)
        phase=Phase::flying;
}

void Ground::adjust(double power, double degrees, double lateral) {
    if (done()) return;
    automatic=false;
    throttle=std::clamp(throttle+power,0.,1.);
    tilt=std::clamp(tilt+degrees,-35.,35.);
    bank=std::clamp(bank+lateral,-35.,35.);
}

void Ground::guide() {
    // Feedback commands accelerations. Neither the trajectory nor touchdown
    // velocity is prescribed. Manual and guided flight use the same integrator.
    const double miss=target-x;
    if (y>=ceiling-1 && padDistance()<1 && horizontalSpeed()<1)
        approaching=true;
    const double wantX=(!approaching && y<18) ? 0 : std::clamp(.65*miss,-15.,15.);
    const double wantZ=std::clamp(-.65*z,-15.,15.);
    // Slow before reaching the target. Leave margin below the available
    // 5 m/s² braking acceleration for the response time of the controller.
    const double headroom=ceiling-y;
    const double brakingSpeed=std::sqrt(2*2.7*std::max(0.,headroom));
    const double wantY=approaching ? -std::clamp(.36*y+.55,.65,17.)
                                  : std::min(brakingSpeed,std::clamp(.75*headroom,-12.,23.));
    const double ax=std::clamp(1.5*(wantX-vx),-4.5,4.5);
    const double ay=gravity+std::clamp(1.8*(wantY-vy),-5.,8.);
    const double az=std::clamp(1.5*(wantZ-vz),-4.5,4.5);
    // Invert the same tilt-then-bank rotation used to apply thrust below.
    const double yz=std::hypot(ay,az);
    tilt=std::clamp(std::atan2(ax,yz)/radians,-35.,35.);
    bank=std::clamp(std::atan2(az,ay)/radians,-35.,35.);
    throttle=std::clamp(mass()*std::hypot(ax,yz)/maxThrust,0.,1.);
}

void Ground::step() {
    if (automatic) guide();
    // T = mass flow * effective exhaust speed. Limit by remaining propellant
    // and integrate with mean mass and a midpoint estimate of quadratic drag.
    const double spent=std::min(fuel,thrust()*stepSeconds/exhaustSpeed);
    const double m=mass()-.5*spent;
    const double a=spent*exhaustSpeed/(m*stepSeconds);
    const double ax=a*std::sin(tilt*radians);
    const double ay=a*std::cos(tilt*radians)*std::cos(bank*radians)-gravity;
    const double az=a*std::cos(tilt*radians)*std::sin(bank*radians);
    const auto drag=[m](double u,double v,double w,double altitude) {
        constexpr double cdArea=4.; // m², synthetic vehicle
        return atmosphere::dragRate(altitude,std::hypot(std::hypot(u,w),v),m/cdArea);
    };
    const double first=drag(vx,vy,vz,y);
    const double u=vx+.5*stepSeconds*(ax-first*vx);
    const double v=vy+.5*stepSeconds*(ay-first*vy);
    const double w=vz+.5*stepSeconds*(az-first*vz);
    const double mid=drag(u,v,w,y+.5*stepSeconds*vy);
    x+=stepSeconds*u;
    y+=stepSeconds*v;
    z+=stepSeconds*w;
    vx+=stepSeconds*(ax-mid*u);
    vy+=stepSeconds*(ay-mid*v);
    vz+=stepSeconds*(az-mid*w);
    peak=std::max(peak,y);
    fuel-=spent;
    ++steps;
    const double surface=terrain(x,z);
    if (y<=surface) {
        // Retain the sampled arrival velocities for the flight report.
        y=surface;
        const bool gentle=std::abs(vy)<=maxVertical && horizontalSpeed()<=maxLateral &&
                          attitude()<=maxTilt+1e-10;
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
