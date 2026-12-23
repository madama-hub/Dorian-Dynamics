#include "attached.hpp"
#include "clearance.hpp"
#include "effects.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace viewer::attached {
namespace {
using namespace three;
using solar::Attachment;
using solar::PartKind;
constexpr double tau=2*std::numbers::pi;
constexpr Color white=0xf5f7f2, pearl=0xcadbe7, chrome=0x94a9bb, steel=0x5c758f;
constexpr Color ink=0x142737, blue=0x1374a3, carbon=0x283949, coral=0xf7643e, gold=0xffb534;
constexpr Color copper=0xbe7444, turquoise=0x28cfc0;
constexpr double nozzle=.67;

V rocketRay(const Attachment& a,int copy) {
    const double t=a.angle+tau*copy/a.copies;
    return {std::sin(t),0,std::cos(t)};
}
V wingRay(const Attachment& a,int copy) {
    return {0,std::sin(a.angle),(copy?-1:1)*std::cos(a.angle)};
}
V stagePoint(const Attachment& a,int copy,double h,double base) {
    return V{0,base+a.station*h,0}+(2.2+a.offset)*rocketRay(a,copy);
}

// Axial coordinates increase toward the nose. The radial direction is
// controlled by the user. Rotating this frame carries every detail with it.
struct Mount {
    Mesh& mesh;
    V pivot,axis,out,side;
    V at(double axial,double radial,double lateral=0) const {
        return pivot+axial*axis+radial*out+lateral*side;
    }
    void stripe(double low,double high,double depth,double half,Color color) const {
        mesh.quad(at(low,depth,-half),at(low,depth,half),at(high,depth,half),at(high,depth,-half),color);
    }
    void spar(double from,double to,double a,double b,double width,Color color) const {
        mesh.beam(at(from,a),at(to,b),width,color,5);
    }
    struct Station { double x,r; Color color=0; };
    // Sweep one smooth ring at a time. Identical longitudinal positions
    // form disks or abrupt material breaks without internal cylinder caps.
    void revolve(double center,int sides,std::initializer_list<Station> rings) const {
        for (int i=0;i<sides;++i) {
            auto radial=[&](double t){return std::cos(t)*out+std::sin(t)*side;};
            const auto v=radial(tau*i/sides),w=radial(tau*(i+1)/sides);
            auto a=*rings.begin();
            for (auto k=rings.begin()+1;k!=rings.end();++k) {
                const auto lo=at(a.x,center),hi=at(k->x,center);
                const auto p=lo+a.r*v,q=lo+a.r*w,r=hi+k->r*w,s=hi+k->r*v;
                const auto slope=(a.r-k->r)*axis;
                const auto n=packNormal((k->x-a.x)*v+slope),m=packNormal((k->x-a.x)*w+slope);
                if (a.r>0) mesh.smoothTri(p,q,r,k->color,n,m,m);
                if (k->r>0) mesh.smoothTri(p,r,s,k->color,n,m,n);
                a=*k;
            }
        }
    }
};

// A small spar carries the radial offset. The second strut braces longer
// extensions and gives a visible connection even over tapered hull ends.
void pylon(const Mount& b,V inner,V brace,double offset,double width) {
    b.mesh.beam(inner,b.at(0,.1),width,steel,6);
    if (offset>.42 || norm(inner-b.pivot)>.94)
        b.mesh.beam(brace,b.at(0,.07),width*.65,chrome,5);
    b.mesh.cylinder(b.at(0,-.045),b.at(0,.15),width*1.53,width*1.41,gold,8);
}

// The extra wing has 6 m² planform area, tapering from 2.6 to 1.1 m.
// The rocket fin uses a deeper root and a clipped swept leading edge.
void blade(const Mount& b,bool wing) {
    constexpr double chord[]={-.50,-.29,-.266,.16,.46,.5};
    constexpr double profile[]={.008,.032,.033,.052,.025,.008};
    constexpr double span[]={0,.12,.76,.81,.92,1};
    const double length=wing?12./3.7:2.9;
    auto vertex=[&](int i,int j,double side) {
        const double u=span[j],width=wing?std::lerp(2.6,1.1,u):std::lerp(4.4,1.72,u);
        return b.at(width*chord[i]-(wing?1.12:1.04)*u,length*u,side*width*profile[i]);
    };
    for (int i=0;i<5;++i) {
        for (int j=0;j<5;++j) {
            const Color tint=j==4?(wing?turquoise:coral):j==2||i==1?ink:j==0?steel:
                             i==4?chrome:i==0?(wing?blue:carbon):white;
            for (double s:{-1.,1.})
                b.mesh.quad(vertex(i,j,s),vertex(i+1,j,s),vertex(i+1,j+1,s),vertex(i,j+1,s),tint);
            if (i==0 || i==4) {
                const int k=i==0?0:5;
                b.mesh.quad(vertex(k,j,1),vertex(k,j,-1),vertex(k,j+1,-1),vertex(k,j+1,1),steel);
            }
        }
        for (int k:{0,5})
            b.mesh.quad(vertex(i,k,-1),vertex(i+1,k,-1),vertex(i+1,k,1),vertex(i,k,1),ink);
    }
}

struct Barrel {
    double foot,height;
    Barrel(const Attachment& a,double h) {
        // Keep individual boosters, external tanks and fins within the axial
        // envelope of their own stage, including short upper stages.
        height=std::min(h,a.kind==PartKind::booster?8.2:a.kind==PartKind::dropTank?6.6:4.4);
        foot=std::clamp(a.station*h-height*.5,0.,h-height);
    }
};

void radialPart(const Mount& base,const Attachment& a,double stageHeight,bool solidOnly=false) {
    const Barrel part(a,stageHeight);
    const double shift=part.foot-a.station*stageHeight,h=part.height;
    const double low=std::clamp(a.station*stageHeight,2.25,stageHeight-.18)-a.station*stageHeight;
    const double brace=a.station>.55?std::max(2.1-a.station*stageHeight,-1.34):low+1.24;
    if (!solidOnly) pylon(base,base.at(low,-a.offset-.24),base.at(brace,-a.offset-.21),a.offset,.17);
    auto b=base;
    if (a.kind==PartKind::fin) {
        b.pivot=base.at(shift+h*.5,0);
        blade(b,false);
        if (!solidOnly) base.spar(0,shift+h*.5,.04,.16,.135,carbon);
        return;
    }
    b.pivot=base.at(shift,0);
    constexpr double center=1.17;
    if (!solidOnly) for (double u:{.29,.76}) {
        b.spar(-shift,u*h,.02,.30,.109,steel);
        b.spar(u*h,u*h,.12,.39,.148,carbon);
    }
    if (a.kind==PartKind::booster) {
        b.revolve(center,12,{
            {.81,0},{.81,.27,0x0b1020},{0,.59,0x663e35},{0,nozzle,chrome},{.11,nozzle,copper},
            {.66,.37,carbon},{.88,.41,copper},{.99,.91,ink},{1.17,.98,chrome},{1.48,.98,carbon},
            {1.74,.98,coral},{h-2.22,.98,white},{h-2.13,.98,chrome},{h-1.80,.98,coral},
            {h-1.67,.98,carbon},{h-.99,.82,pearl},{h-.34,.49,white},{h,0,coral}
        });
        if (solidOnly) return;
        b.stripe(2.,h-2.43,center+.99,.15,carbon);
        b.stripe(2.13,2.39,center+1.,.165,gold);
    } else {
        b.revolve(center,12,{
            {0,0},{.28,.68,blue},{.74,.95,pearl},{1.,1.,chrome},{1.28,1.,blue},
            {1.37,1.,turquoise},{h-1.37,1.,white},{h-1.28,1.,turquoise},{h-1.,1.,blue},
            {h-.74,.95,chrome},{h-.28,.68,pearl},{h,0,blue}
        });
        if (!solidOnly) for (int j=0;j<3;++j) b.stripe(.5*h+.19*j,.5*h+.19*j+.11,center+1.01,.31,blue);
    }
}

void planePart(const Mount& b,const Attachment& a,bool solidOnly=false) {
    if (a.kind==PartKind::wing) return blade(b,true);
    const bool engine=a.kind==PartKind::jet;
    const double center=engine?.56:.41;
    if (!solidOnly) for (double x:{-.53,.49}) b.spar(0,x,0,.24,.063,steel);
    if (engine) {
        b.revolve(center,16,{
            {-.76,0},{-.76,.19,ink},{-1.29,.26,carbon},{-1.29,.31,copper},{-.83,.39,steel},
            {-.74,.46,carbon},{-.48,.46,coral},{.79,.46,white},{.95,.46,coral},
            {1.07,.42,chrome},{1.07,.36,pearl},{.85,.34,carbon},{.85,.092,ink},{1.02,0,chrome}
        });
        if (solidOnly) return;
        for (int i=0;i<10;++i) {
            const auto n=b.at(.86,center);
            auto fan=[&](double u){return n+.33*(std::cos(u)*b.out+std::sin(u)*b.side);};
            b.mesh.tri(n,fan(tau*i/10),fan(tau*(i+.54)/10),steel);
        }
    } else {
        b.revolve(center,12,{
            {-1.49,0},{-1.07,.17,chrome},{-.74,.25,blue},{-.66,.25,turquoise},
            {.53,.25,pearl},{.68,.25,blue},{1.01,.20,white},{1.24,.11,white},{1.33,0,blue}
        });
        if (!solidOnly) b.stripe(-.5,.4,center+.256,.061,blue);
    }
}
} // namespace

V anchor(const solar::Rocket& d,const Attachment& a,int copy) {
    double base=0;
    for (int i=0;i<a.stage;++i) base+=d.stages[i].height();
    return stagePoint(a,copy,d.stages[a.stage].height(),base);
}

V anchor(const solar::Aircraft& d,const Attachment& a,int copy) {
    const double x=solar::airframes[d.airframe].length*(a.station-.5);
    const double y=solar::landingGears[d.gear].height+.1;
    return V{x,y,0}+(radius(d,a.station,a.angle)+a.offset)*wingRay(a,copy);
}

void loosePart(Mesh& m,const solar::Rocket& d,int group,int copy,double baseY) {
    const auto& a=d.parts[group];
    const auto o=rocketRay(a,copy);
    const double h=d.stages[a.stage].height();
    radialPart({m,stagePoint(a,copy,h,baseY),{0,1,0},o,{o.z,0,-o.x}},a,h);
}

void stage(Mesh& m,const solar::Rocket& d,int index,double baseY,solar::Stress stress,
           int omitGroup,int omitCopy) {
    const double h=d.stages[index].height();
    for (const auto& a:d.parts) if (a.stage==index) {
        for (int i=0;i<a.copies;++i) {
            if (omitGroup==int(&a-d.parts.data()) && omitCopy==i) continue;
            const auto o=rocketRay(a,i);
            const auto first=m.faces.size();
            const Mount b{m,stagePoint(a,i,h,baseY),{0,1,0},o,{o.z,0,-o.x}};
            radialPart(b,a,h);
            if (stress.failed() && stress.group==int(&a-d.parts.data()) && stress.copy==i)
                fracture(m,first,{b.pivot,b.side,-22.},1.85*o+V{0,-1.,0},.86);
        }
    }
}

void boosterPlumes(Mesh& m,const solar::Rocket& d,int active,double time,double power,double altitude) {
    if (power<=0 || active<0 || active>=int(d.stages.size())) return;
    const double h=d.stages[active].height();
    for (const auto& a:d.parts) if (a.stage==active && a.kind==PartKind::booster) {
        const auto foot=Barrel(a,h).foot;
        for (int i=0;i<a.copies;++i) {
            const auto origin=V{0,foot,0}+(2.2+a.offset+1.17)*rocketRay(a,i);
            plume(m,origin,nozzle,time,power,altitude);
        }
    }
}

void plane(Mesh& m,const solar::Aircraft& d,solar::Stress stress) {
    const double L=solar::airframes[d.airframe].length,y=solar::landingGears[d.gear].height+.1;
    for (const auto& a:d.parts) {
        for (int i=0;i<a.copies;++i) {
            const auto p=anchor(d,a,i),o=wingRay(a,i);
            const Mount b{m,p,{1,0,0},o,{0,o.z,-o.y}};
            const double x=std::clamp(p.x,-.4*L,.4*L);
            const V root{x,y+.28*std::clamp(-x/L*4.-.65,0.,1.),0};
            pylon(b,root,root+V{x>0?-.64:.64,0,0},a.offset,.088);
            const auto first=m.faces.size();
            planePart(b,a);
            if (stress.failed() && stress.group==int(&a-d.parts.data()) && stress.copy==i)
                fracture(m,first,{p,b.side,29.},.85*o+V{-.62,.24,0},.43);
        }
    }
}
} // namespace viewer::attached

namespace viewer::clearance::detail {
void mounted(Solids& all,const solar::Rocket& d) {
    three::Mesh mesh;
    for (int k=0;k<int(d.parts.size());++k) {
        const auto& a=d.parts[k];
        for (int i=0;i<a.copies;++i) {
            mesh.clear();
            const auto o=attached::rocketRay(a,i);
            attached::radialPart({mesh,attached::anchor(d,a,i),{0,1,0},o,{o.z,0,-o.x}},
                                 a,d.stages[a.stage].height(),true);
            capture(all,k,i,mesh);
        }
    }
}

void mounted(Solids& all,const solar::Aircraft& d) {
    three::Mesh mesh;
    for (int k=0;k<int(d.parts.size());++k) {
        const auto& a=d.parts[k];
        for (int i=0;i<a.copies;++i) {
            mesh.clear();
            const auto o=attached::wingRay(a,i);
            attached::planePart({mesh,attached::anchor(d,a,i),{1,0,0},o,{0,o.z,-o.y}},a,true);
            capture(all,k,i,mesh);
        }
    }
}
} // namespace viewer::clearance::detail
