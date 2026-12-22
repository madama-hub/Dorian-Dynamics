#include "ellipse.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>

using binary_orbit::Elements;
using perihelion::Vec3;
using perihelion::Bodies;

namespace {
constexpr double tau = 2*std::numbers::pi;
void check(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}

// The oracle has no gravity or numerical time stepping. M is mean anomaly.
Vec3 kepler(double M, double e, double i) {
    double lo = 0, hi = tau;
    for (int j=0;j<60;++j) {
        const double u = (lo+hi)/2;
        if (u-e*std::sin(u) < M) lo=u;
        else hi=u;
    }
    const double u = (lo+hi)/2;
    check(std::abs(u-e*std::sin(u)-M)<1e-13,"Kepler residual");
    const double y = 1e8*std::sqrt(1-e*e)*std::sin(u);
    return {1e8*(std::cos(u)-e),y*std::cos(i),y*std::sin(i)};
}

Vec3 relative(const Bodies& b) { return b[1].position-b[0].position; }

double measure(Elements settings, int n) {
    check(n%128==0,"Uneven phase sampling");
    const double i=settings.degrees*std::numbers::pi/180.;
    const double e=settings.hundredths/100.;
    perihelion::Simulation s(settings.initialState(),circle::period/n);
    double worst=0;
    for (int phase=1;phase<=128;phase++) {
        for (int k=0;k<n/128;k++) s.step();
        const auto exact = kepler(tau*phase/128,e,i);
        worst=std::max(worst,norm(relative(s.bodies())-exact));
    }
    std::cout << "e=" << e << " i=" << settings.degrees << " N=" << n
              << " max error " << worst << " m\n";
    return worst;
}

double energy(const Bodies& b) {
    const auto v = b[1].velocity-b[0].velocity;
    return .5*(v.x*v.x+v.y*v.y+v.z*v.z)-circle::mu/norm(relative(b));
}

void hundredOrbits(Elements settings) {
    const auto n = settings.stepsPerOrbit();
    const double i=settings.inclination();
    perihelion::Simulation s(settings.initialState(),circle::period/n);
    const double E0=energy(s.bodies());
    double peak=0;
    for (int k=0;k<100*n;k++) {
        s.step();
        peak=std::max(peak,std::abs((energy(s.bodies())-E0)/E0));
    }
    const auto q = relative(s.bodies());
    const double phase = std::atan2(q.y*std::cos(i)+q.z*std::sin(i),q.x);
    std::cout << "100 periods, peak |dE/E| " << peak << ", signed angle at return "
              << phase << " rad, position error "
              << norm(q-Vec3{settings.periapsis(),0,0}) << " m\n";
    check(peak<1e-5,"100-period energy budget");
}
} // namespace

int main() try {
    std::cout << std::setprecision(10);
    check(Elements{}.initialState()==circle::initial_state(),"Changed legacy input");
    for (auto bad : {Elements{-1,0},Elements{81,0},Elements{0,-1},Elements{0,181}}) {
        bool rejected=false;
        try { (void)bad.initialState(); } catch (const std::invalid_argument&) { rejected=true; }
        check(rejected,"Invalid input accepted");
    }
    const Elements standard{50,30};
    const auto b=standard.initialState();
    check(norm(relative(b)-Vec3{5e7,0,0})<1e-7,"Periapsis");
    check(norm(b[1].velocity-b[0].velocity-Vec3{0,1500,500*std::sqrt(3.)})<1e-10,"Velocity tilt");
    check(norm(4*b[0].velocity+b[1].velocity)==0 &&
          norm(4*b[0].position+b[1].position)==0,"Barycenter and momentum");
    double previous=0;
    for (int n : {4096,8192,16384}) {
        const double worst=measure(standard,n);
        if (previous>0) {
            double order=std::log2(previous/worst);
            std::cout << "  observed order " << order << '\n';
            check(order>=1.8 && order<=2.2,"Unexpected order");
        }
        previous=worst;
    }
    check(previous<1e4,"Kepler position budget");
    hundredOrbits(standard);
    for (auto settings : {Elements{65,90},Elements{80,147},Elements{80,180}}) {
        const double error=measure(settings,settings.stepsPerOrbit());
        check(error < 1e4,"Editor position budget");
    }
    hundredOrbits({80,147});
} catch(const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
