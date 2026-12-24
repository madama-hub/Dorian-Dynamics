#include "aircraft.hpp"
#include "atmosphere.hpp"
#include "polar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace solar;

// Test the dynamic path as well as the polar in isolation. At t=0 no
// angular rate, incidence, control deflection or flap load is present.
// Each stock wing and one pair of add-on panels must give the analytic
// force even in sideslip. sl is the lateral fraction of the airspeed.
void flightCheck(int wingIndex,double sl,bool extra) {
    Aircraft d;
    d.wing=wingIndex;
    if (extra) d.parts.push_back({PartKind::wing,0,.5,0,.9,2});
    PlaneFlight f(d);
    f.phase=PlaneFlight::Phase::flying;
    f.automatic=false;
    f.throttle=0;
    f.y=250.;
    constexpr double speed=70;
    const double flow=1-sl*sl;
    f.vx=speed*std::sqrt(flow);
    f.vz=speed*sl;
    f.advance(std::chrono::nanoseconds(8333334));
    const auto& wing=wings[d.wing];
    const double tail=std::min(6.8*sl,3.8);
    auto panel=[&](double area,double span) {
        const double k=area/(std::numbers::pi*span*span)+aero::Polar::liftCost;
        return area*(.018+flow*k*.21*.21);
    };
    const double expected=atmosphere::pressure(250.,speed)*
        (.32+.09+.065+.028*tail*tail+panel(wing.area,wing.span)+
        (extra?.06+panel(12.,24./3.7):0.));
    if (std::abs(f.drag-expected)>1.e-8)
        throw std::runtime_error("Aircraft drag differs from the measured polar law");
}

// Johnson 1983, Figure 2. Weight and area come from the chart's test
// loading. Use the same law as the app, here for an entire clean glider.
constexpr double area=(1234./6.58)*.3048*.3048;
constexpr double weight=1234.*.45359237*9.80665;
constexpr aero::Polar glider{.010396,17.5*17.5/area};

// Positive sink speed w = V sin(gamma). Find the root of D-Wsin(gamma)
// with lift Wcos(gamma), in still air at the sea-level reference density.
double glide(double speed,int iterations) {
    const double qS=atmosphere::pressure(0.,speed)*area;
    auto residual=[&](double sine) {
        const double cl=weight*std::sqrt(1-sine*sine)/qS;
        return qS*glider.drag(cl)-weight*sine;
    };
    double lo=0.,hi=1.;
    if (!(residual(lo)>0 && residual(hi)<0)) throw std::runtime_error("No steady glide");
    for (int i=0;i<iterations;i++) {
        const double s=.5*(lo+hi);
        if (residual(s)>0) lo=s;
        else hi=s;
    }
    return speed*.5*(lo+hi);
}
}

int main() {
    for (int wing=0;wing<int(wings.size());wing++)
        for (double slip:{0.,.25,1.})
            for (bool extra:{false,true}) flightCheck(wing,slip,extra);
    std::cout<<std::setprecision(16);
    double speed;
    while (std::cin>>speed) {
        for (int steps:{12,24,48}) std::cout<<glide(speed,steps)<<' ';
        std::cout<<'\n';
    }
}
