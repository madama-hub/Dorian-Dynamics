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
    // Three emissive layers. The core contracts and brightens at the
    // shock cells, which soften as the plume expands at low pressure.
    // These are visual controls, not a second model of thrust or Isp.
    constexpr int sides=9,bands=14,layers=3;
    static const auto circle=[]{
        std::array<V,sides> unit;
        for (int i=0;i<sides;++i) unit[i]=radial(1,0,tau*i/sides);
        return unit;
    }();
    const double expansion=1-std::exp(-std::max(0.,h)/21500.);
    const double phase=t*26+nozzle.x*2.7+nozzle.z;
    const double throttle=std::sqrt(std::min(1.,power));
    const double length=radius*(5+26*throttle)*(1+.018*std::sin(phase));
    const Color fire=fade(0xff6214,0x396de8,expansion);
    constexpr double spread[]{.51,1.19,2.38};
    constexpr double extent[]{.79,1,1.21};
    constexpr double alpha[]{128,44,17};
    // At altitude the same mass flux spreads over a larger solid angle.
    // Reduce radiance so overlapping low-density cones retain structure.
    const double exposure=throttle*(1-.65*expansion);
    std::array<unsigned,sides> normals;
    std::array<double,sides> flicker;
    for (int j=0;j<sides;++j) {
        flicker[j]=.12*std::sin(phase+2.4*j)+.087*std::sin(3.77*j-.6*phase);
        normals[j]=packNormal(joint.rotate(circle[j]));
    }
    if (m.normals.size()<m.faces.size()) m.normals.resize(m.faces.size());
    for (int layer=0;layer<layers;++layer) {
        const double q=.5*layer;
        const double cone=spread[layer]*(1+1.48*expansion);
        const auto tip=fade(0xffd379,fire,.73*q+expansion*(1-.73*q));
        std::array<V,sides> last,ring;
        Color prev=0;
        for (int i=0;i<=bands;++i) {
            const double u=double(i)/bands;
            const double cell=(1-expansion)*(1-u)*std::cos(tau*3.5*u+.24*std::sin(phase));
            const double width=radius*((.44+.44*q)*(1-u)+cone*std::sin(u*2.54))*
                               (1-cell*(.26-.23*q));
            const double intensity=alpha[layer]*exposure*(1-u)*(1-.68*u)*(1+(.34-.20*q)*cell);
            const auto color=fade(0xbdeeff,tip,2.6*u+.86*q)|(unsigned(intensity+.5)<<24);
            for (int j=0;j<sides;++j) {
                const double turbulence=u*(.32+.68*q)*flicker[(j+layer)%sides];
                const auto p=nozzle+width*(1+turbulence)*circle[j]-
                             V{0,u*length*extent[layer]*(1+turbulence),0};
                ring[j]=joint.apply(p);
            }
            if (i) {
                // Both triangles share the same mean for the flat CPU
                // path. Metal interpolates the endpoint colors and alpha.
                const auto middle=((prev&0xfefefefeu)>>1)+((color&0xfefefefeu)>>1);
                for (int j=0;j<sides;++j) {
                    const int k=(j+1)%sides;
                    m.faces.push_back({last[j],last[k],ring[k],middle});
                    m.normals.push_back({normals[j],normals[k],normals[k]});
                    m.colors.push_back({prev,prev,color});
                    m.faces.push_back({last[j],ring[k],ring[j],middle});
                    m.normals.push_back({normals[j],normals[k],normals[j]});
                    m.colors.push_back({prev,color,color});
                }
            }
            last=ring;
            prev=color;
        }
    }
}

void padSmoke(Mesh& m,V foot,double t,double power,bool billboards) {
    if (power<=0 || foot.y>=60 || t<=0) return;
    // The wash fans outward and up. Fade both ends of each lifetime by
    // shrinking the puff, so recycling the fixed pool never pops a new lump.
    const double force=std::min(1.,std::sqrt(power)*1.62)*std::min(1.,(60-foot.y)/41.);
    for (int i=0;i<36;++i) {
        const double age=std::fmod(.45*t+.61803399*i,1.);
        if (age>.45*t) continue;
        const double phase=i*2.39996;
        const double size=(3.9+.9*std::sin(phase*7))*std::sin(age*tau*.5)*force;
        if (size<.06) continue;
        const V p=V{foot.x,0,foot.z}+radial(1.7+age*(21+4*std::sin(i)),size*.27+age*age*2,phase);
        const Color color=fade(0xffb35d,i%2?0x9ca7b4:0xd9d3c9,std::min(1.,age*2.35));
        if (billboards) {
            // Local XY quads are turned toward the camera by the GPU.
            // Carry normalized particle age in the unused alpha byte.
            const V x{1.95*size,0,0},y{0,1.28*size,0};
            m.quad(p-x-y,p+x-y,p+x+y,p-x+y,color|(unsigned(255*age)<<24));
        } else puff(m,p,size,color);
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
