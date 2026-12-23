#include "actuators.hpp"
#include <iostream>
#include <stdexcept>

using namespace solar;
using V=perihelion::Vec3;
void check(bool ok,const char* why) { if (!ok) throw std::runtime_error(why); }
int main() {
    Actuators a;
    V spacecraft{};
    for (int i=0;i<192;++i) {
        a.advance({30000,0,0},{},0.,1./64);
        spacecraft=spacecraft+(1./64)*a.torque;
    }
    check(a.valid() && norm(a.momentum+spacecraft)<1.e-9 && a.torque==V{} &&
          a.saturation()==1. && spacecraft.x==30000.,"angular impulse conservation and saturation");
    a.wheels=false;
    a.advance({}, {0,0,1},0,.1);
    check(a.torque==V{0,30000,0},"coasting rotor angular momentum in body frame");
    a=Actuators{};
    a.rcs=true;
    a.wheels=false;
    a.translation={1,-1,1};
    a.propellant=.01;
    a.advance({4400,12000,-12000},{},0,1.);
    const double impulse=.01*240.*9.80665;
    check(norm(a.force-(impulse/6.)*V{1,-1,1})<1.e-12 && a.propellant==0. &&
          norm(a.torque-(impulse/6.)*V{2.2,6,-6})<1.e-12,"fractional last pulse");
    a.advance({1,1,1},{},0,1.);
    check(a.force==V{} && a.torque==V{},"empty jets");
    // Pure translation in vacuum, integrate acceleration using midpoint
    // mass. Compare against the ideal rocket equation at two resolutions.
    double previous=1.;
    for (int hz:{4,8,16}) {
        Actuators jets;
        jets.rcs=true;
        jets.translation={1,0,0};
        const double dry=880, ve=240.*9.80665;
        double v=0.;
        for (int i=0;i<100*hz;++i) {
            double before=jets.propellant;
            jets.advance({},{},0,1./hz);
            v+=jets.force.x/(hz*(dry+.5*(jets.propellant+before)));
        }
        const double error=std::abs(v-ve*std::log(1000./(1000.-200000./ve)));
        std::cout << hz << " Hz vacuum delta-v error " << error << " m/s\n";
        check(error<previous*.26 && error<1.e-6,"midpoint convergence");
        previous=error;
    }
}
