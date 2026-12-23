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

Hinge::Hinge(V p,V direction,double degrees):pivot(p),axis(direction) {
    const double length=norm(direction);
    if (length>0) axis=(1./length)*direction;
    const double angle=length>0?degrees*tau/360.:0.;
    c=std::cos(angle);
    s=std::sin(angle);
}

V Hinge::rotate(V v) const {
    return c*v+s*cross3(axis,v)+((1-c)*dot3(axis,v))*axis;
}

Hinge gimbal(V origin,solar::Deflection def) {
    // Physics +Y is the mesh's +X, and physics +Z is mesh -Z. Rotate
    // +Y in the mesh toward the thrust vector about its perpendicular.
    return {origin+V{0,1.5,0},{-def.gimbalZ,0,-def.gimbalY},std::hypot(def.gimbalY,def.gimbalZ)};
}

void fracture(Mesh& m,std::size_t first,Hinge rotation,V delta,double scale) {
    for (auto k=first;k<m.faces.size();++k) {
        auto& f=m.faces[k];
        if (norm((1./3)*(f.a+f.b+f.c)-rotation.pivot)<scale) f.color=0x583f37;
        f.a=rotation.apply(f.a)+delta;
        f.b=rotation.apply(f.b)+delta;
        f.c=rotation.apply(f.c)+delta;
        if (k<m.normals.size()) m.normals[k]={}; // recompute flat normals in the rotated pose
    }
    for (int i=0;i<17;++i) {
        const double a=i*2.399963;
        const auto center=rotation.pivot+(i/16.)*delta+scale*radial(.29+.027*i,.52*std::sin(a*3),a);
        const auto chip=scale*radial(.18,.097,a+.8);
        m.tri(center-chip,center+chip,center+scale*V{.06,.12,-.07},i%3?0x433d40:0xfa8f38);
    }
    m.cylinder(rotation.pivot,rotation.pivot+.17*delta,.42*scale,.31*scale,0x42343a,7);
    m.cylinder(rotation.pivot+.17*delta,rotation.pivot+.19*delta,.32*scale,.32*scale,0xf27636,7);
}

// Display effects are functions of simulation seconds. No frame-based
// randomness or particle system feeds forces back to the integrator.
void plume(Mesh& m,V nozzle,double radius,double t,double power,double h,solar::Deflection def) {
    if (power<=0) return;
    const Hinge joint=gimbal(nozzle,def);
    // A family of nested translucent shells approximates an emissive
    // volume. Both faces contribute and the solid depth buffer occludes
    // them. The cone broadens at altitude as ambient pressure falls.
    const double expansion=1-std::exp(-std::max(0.,h)/22000.);
    const double length=radius*(9+19*power)*(.97+.03*std::sin(t*31+nozzle.x));
    const Color warm=fade(0xff7629,0x829eff,expansion);
    constexpr int sides=10,bands=9;
    for (int layer=0;layer<5;++layer) {
        const double q=layer*.25,spread=.55+q*(2.5+expansion*3.);
        auto point=[&](int side,int band) {
            const double a=tau*side/sides,u=double(band)/bands;
            const double noise=1+u*(.13*std::sin(3*a+t*21+band)+.09*std::cos(a-t*15+layer));
            const double width=radius*(.75*(1-u)+spread*(.17+.77*std::sin(u*2.6)))*noise;
            return joint.apply(nozzle+radial(width,-u*length*(1+.28*q)*noise,a));
        };
        auto color=[&](int i) {
            const double u=double(i)/bands;
            const auto c=fade(0x90dfff,warm,std::clamp(2.6*u+.65*q,0.,1.));
            const double shock=1+.13*std::cos(24*u-t*12);
            const double intensity=(1-u)*(1-u)*std::exp(-2.95*q)*power*shock;
            return c|(unsigned(std::clamp(156*intensity,0.,255.))<<24);
        };
        for(int i=0;i<bands;++i) {
            const Color bottom=color(i+1),top=color(i);
            for (int j=0;j<sides;++j) {
                const auto a=point(j,i),b=point(j+1,i),c=point(j+1,i+1),d=point(j,i+1);
                m.faces.push_back({a,b,c,top});
                m.colors.push_back({top,top,bottom});
                m.faces.push_back({a,c,d,bottom});
                m.colors.push_back({top,bottom,bottom});
            }
        }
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
