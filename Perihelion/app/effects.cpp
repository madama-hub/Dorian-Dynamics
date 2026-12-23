#include "effects.hpp"
#include "raster.hpp"

#include <algorithm>
#include <numbers>

namespace viewer::three {
namespace {
constexpr double tau=2*std::numbers::pi;
V radial(double distance,double y,double angle) {
    return {distance*std::cos(angle),y,distance*std::sin(angle)};
}
void puff(Mesh& m,V p,double r,Color color) {
    for (int k=0;k<7;++k) {
        V a=p+radial(r,0,tau*k/7), b=p+radial(r,0,tau*(k+1)/7);
        V c=p+radial(.71*r,.51*r,tau*(k+1)/7),d=p+radial(.71*r,.51*r,tau*k/7);
        m.quad(a,b,c,d,color);
        m.tri(p+V{0,r*.73,0},d,c,color);
        m.tri(p-V{0,r*.62,0},b,a,color);
    }
}
}

// Display effects are functions of simulation seconds. No frame-based
// randomness or particle system feeds forces back to the integrator.
void plume(Mesh& m,V nozzle,double radius,double t,double power,double h) {
    if (power<=0) return;
    const double length=radius*(6+12*power)*(.94+.06*std::sin(t*31+nozzle.x));
    const double expansion=1-std::exp(-std::max(0.,h)/22000.);
    auto at=[&](double u){return nozzle+V{0,-length*u,0};};
    m.cylinder(at(0),at(.16),radius*.91,radius*1.12,0xbdf1ff);
    m.cylinder(at(.16),at(.38),radius*1.12,radius*.84,0xfff9cb);
    m.cylinder(at(.38),at(.88),radius*.84,.01,0xffc054);
    for (int k=0;k<13;++k) {
        double angle=tau*k/13;
        const double flicker=.86+.14*std::sin(t*19+k*53);
        const auto tip=at(1.05*flicker)+radial(radius*(.16+1.6*expansion),0,angle);
        m.tri(at(.28)+radial(radius,0,angle),at(.28)+radial(radius,0,angle+.36),tip,
              fade(0xff8531,0x71b9ff,expansion));
    }
}

void padSmoke(Mesh& m,V foot,double t,double power) {
    if (power<=0 || foot.y>=82 || t<=0) return;
    const double force=std::min(1.,power*1.7)*std::min(1.,(82-foot.y)/58.);
    for (int i=0;i<54;++i) {
        const double age=std::fmod(.39*t+.61803399*i,1.);
        if (age>.39*t) continue;
        const double phase=i*2.39996;
        const double size=(.52+std::sin(age*3.14)*2.34)*force;
        const V p=V{foot.x,0,foot.z}+radial(1.+age*(18+3*std::sin(i)),size*.44+age*age*3,phase);
        puff(m,p,size,fade(0xfff0d7,0xb9c0c5,age));
    }
}
void plasma(Mesh& m,double heat,double t) {
    const double amount=std::clamp((heat-12000)/420000.,0.,1.);
    if (amount<=0) return;
    for (int i=0;i<38;++i) {
        const double u=i*tau/38;
        const V a=radial(2.18,-.05,u),b=radial(2.18,-.05,u+tau/38);
        const V c=radial(2.23+amount*.5,amount*(2+3.1*std::sin(15*t+i)*std::sin(15*t+i)),u);
        m.tri(a,b,c,fade(0xff612f,0xffd187,amount*(i%3)*.45));
    }
}
void separation(Mesh& m,double t) {
    if (t<0 || t>=1) return;
    for (int i=0;i<16;++i) {
        const V p=radial(2.3+t*4,-3*t,i*tau/16);
        puff(m,p,.41*(1-t),0xd6e0e9);
    }
}
} // namespace viewer::three
