#include "aviation.hpp"
#include "attached.hpp"
#include "clearance.hpp"
#include <algorithm>
#include <numbers>
#include <span>

namespace viewer::aviation {
namespace {
using namespace three;
constexpr Color pearl=0xf5f8f6, alloy=0xb3cad7, slate=0x45607a, navy=0x163454, rubber=0x182535,
                glass=0x29618a, ember=0xfe8046, teal=0x26c0c3;

// Loft elliptical sections along +X. The canopy and external tanks use the
// same construction as the skin, but independent profiles and materials.
struct Ring { double x,y,ry,rz; };
std::array<Ring,9> fuselage(double L,double y) {
    const double r=L*.054;
    return {{
        {-.50*L,y+.31,.01,.01},{-.44*L,y+.24,.29*r,.23*r},
        {-.25*L,y+.11,.72*r,.69*r},{-.07*L,y,r,r},
        {.19*L,y,r,r},{.29*L,y,.88*r,.90*r},
        {.39*L,y-.035,.65*r,.61*r},{.47*L,y-.12,.23*r,.22*r},{.5*L,y-.14,.005,.005}
    }};
}
void shell(Mesh& m,double z,std::span<const Ring> profile,Color paint,bool stripe=false) {
    auto point=[&](Ring r,int i) {
        const double a=i*std::numbers::pi/10.;
        return V{r.x,r.y+r.ry*std::cos(a),z+r.rz*std::sin(a)};
    };
    for (auto r=profile.begin()+1;r<profile.end();++r) {
        for (int i=0;i<20;++i) {
            const int band=std::min(i,19-i);
            const auto c=!stripe?paint:band==4?teal:band==5?navy:band>=7?alloy:paint;
            m.quad(point(r[-1],i),point(r[-1],i+1),point(*r,i+1),point(*r,i),c);
        }
    }
}
void shell(Mesh& m,double z,std::initializer_list<Ring> profile,Color paint) {
    shell(m,z,std::span<const Ring>(profile.begin(),profile.size()),paint);
}

// Each stock part translates independently. Sweep is relative to the wing
// root, so a grab on a tip stays at the same chord as the station changes.
struct Layout {
    const solar::Aircraft& d;
    double L=solar::airframes[d.airframe].length, y=solar::landingGears[d.gear].height+.1;
    double span=solar::wings[d.wing].span*.5,sweep=d.wing==2?.45:d.wing==1?.075:.21;
    double size=d.engine==2?.46:d.engine==1?.32:.38,tire=d.gear==2?.31:d.gear==0?.24:.19;
    double wingX=(d.wingStation-.5)*L, tailX=(d.tailStation-.5)*L;
    V handle(int category,double s) const {
        switch (category) {
            case 1: return {wingX-.81*span*sweep,y+.123,s*span*.81};
            case 2: return {(d.jetStation-.5)*L,y+.21,s*(.63*L*.054+size)};
            case 3: return {(d.gearStation-.5)*L,tire,s*(1.16+.11*d.gear)};
            case 4: return {(d.tankStation-.5)*L-.57*sweep*span,y-.24,s*span*.57};
            case 5: return d.tail==1?V{tailX-.075*L,y+1.5,s*1.52}:
                                      V{tailX-.075*L,y+.39,s*1.98};
            default: return {0,y,0};
        }
    }
    V spine(double x) const {
        // Bring a pylon back into the hull when a component moves beyond a
        // tapered end. Preserve the selected component's exact station.
        return {std::clamp(x,-.4*L,.4*L),y+std::clamp(-x/L-.14,-.06,.22),0};
    }
};

// Tapered wing in an arbitrary plane, with a rounded leading edge and
// narrow hinge line on the control surface. Chords are measured along X.
void foil(Mesh& m,V root,V tip,V normal,double chord,double taper,Color accent) {
    constexpr double offsets[]={-.50,-.29,-.27,.20,.43,.50};
    constexpr double thickness[]={.006,.032,.033,.053,.035,.005};
    constexpr double stations[]={0,.79,.84,.93,1};
    auto p=[&](double u,int i,double side) {
        const double width=chord*std::lerp(1.,taper,u);
        return (1-u)*root+u*tip+width*(V{offsets[i],0,0}+side*thickness[i]*normal);
    };
    for (int i=0;i<5;++i) {
        for (int j=0;j<4;++j) {
            const double a=stations[j],b=stations[j+1];
            for (double s:{-1.,1.}) {
                const auto color=j==3?accent:j==1?navy:i==1?slate:i==0||i==4||s<0?alloy:pearl;
                m.quad(p(a,i,s),p(a,i+1,s),p(b,i+1,s),p(b,i,s),color);
            }
            if (i==0 || i==4) {
                const int k=i==0?0:5;
                m.quad(p(a,k,1),p(a,k,-1),p(b,k,-1),p(b,k,1),alloy);
            }
        }
        m.quad(p(1,i,-1),p(1,i+1,-1),p(1,i+1,1),p(1,i,1),accent);
    }
}
} // namespace

static void standardParts(Mesh& m,const solar::Aircraft& d,clearance::detail::Solids* solids) {
    std::size_t mark=0;
    auto capture=[&](int id,double side=1.) {
        if (solids) clearance::detail::capture(*solids,id,side<0,m,mark);
    };
    const auto& wing=solar::wings[d.wing];
    const Layout layout{d};
    const double L=layout.L, y=layout.y;
    const double r=L*.054, canopy=L*.047;
    shell(m,0,fuselage(L,y),pearl,true);
    const double deck=y+r*.77;
    mark=m.faces.size();
    shell(m,0,{{.027*L,deck,.01,.04},{.15*L,deck,.90*canopy,.78*canopy},
               {.235*L,deck,canopy,.79*canopy},{.305*L,deck,.56*canopy,.61*canopy},
               {.354*L,deck-.09,.02,.08}},glass);
    shell(m,0,{{.231*L,deck,canopy+.01,.80*canopy},{.238*L,deck,canopy+.01,.80*canopy}},navy);
    capture(clearance::cockpit);
    // The lower half of the glass loft is hidden inside the fuselage.
    // Include only the raised canopy above the wing carry-through.
    if (solids) for (auto& v:solids->back().vertices) v.y=std::max(v.y,deck-.15*r);
    auto wheel=[&](double x,double z,double size,V top) {
        const V hub{x,size,z};
        const int id=z==0?clearance::noseGear:clearance::gear;
        mark=m.faces.size();
        m.beam(hub,top,.061,alloy);
        m.beam(hub,top+V{.31,0,0},.034,slate);
        capture(id,z);
        const V side{0,0,size*.38};
        mark=m.faces.size();
        m.cylinder(hub-side,hub+side,size,size,rubber,16);
        m.cylinder(hub-1.09*side,hub+1.09*side,size*.54,size*.54,alloy,12);
        m.cylinder(hub-1.14*side,hub+1.14*side,size*.22,size*.22,navy,8);
        capture(id,z);
    };
    const double tire=layout.tire, tail=layout.tailX;
    wheel(.32*L,0,.81*tire,{.29*L,y-.22,0});
    m.beam(layout.spine(tail),{tail,y+.24,0},.102,slate);
    m.beam(layout.spine(layout.wingX),{layout.wingX,y-.12,0},.12,slate);
    for (double s:{-1.,1.}) {
        const double span=layout.span,sweep=layout.sweep;
        const V tip{layout.wingX-span*sweep,y+.18,s*span};
        mark=m.faces.size();
        foil(m,{layout.wingX,y-.12,0},tip,{0,1,0},wing.area/(.69*wing.span),.38,teal);
        capture(clearance::wing,s);
        m.box(tip,{.17,.094,.086},s>0?0x37ebb1:0xff5446);
        const auto gear=layout.handle(3,s);
        const V upper{gear.x+.039*L,y-.115,s*.83};
        wheel(gear.x,gear.z,tire,upper);
        m.beam(upper,layout.spine(gear.x),.08,slate);
        mark=m.faces.size();
        if (d.tail==1)
            foil(m,{tail+.015*L,y+.21,0},{tail-.105*L,y+1.94,s*2.02},{0,.76,-s*.65},1.63,.37,ember);
        else {
            foil(m,{tail,y+.25,0},{tail-.089*L,y+.42,s*2.35},{0,1,0},1.58,.40,teal);
            if (s>0 || d.tail==2) {
                capture(clearance::tail,s);
                mark=m.faces.size();
                const double z=d.tail==2?s*1.1:0;
                foil(m,{tail-.013*L,y+.27,z},{tail-.114*L,y+(d.tail==2?1.99:2.48),z*1.25},
                     {0,0,1},1.83,.34,ember);
            }
        }
        capture(clearance::tail,s);

        // Two rear-mounted engine pods. The jet catalogue gives total thrust.
        const double size=layout.size;
        const V center=layout.handle(2,s);
        m.beam(layout.spine(center.x),center,.087,slate);
        const auto axis=[&](double x){return center+V{size*x,0,0};};
        mark=m.faces.size();
        m.cylinder(axis(-3),axis(-1.85),.72*size,size,slate,16);
        m.cylinder(axis(-1.85),axis(1.7),size,size,pearl,16);
        m.cylinder(axis(1.7),axis(2.1),size,.96*size,ember,16);
        m.cylinder(axis(2.1),axis(2.13),.78*size,.78*size,rubber,16);
        m.cylinder(axis(2.13),axis(2.42),.34*size,.02,alloy,12);
        m.cylinder(axis(-3.03),axis(-3),.61*size,.61*size,rubber,16);
        capture(clearance::jet,s);
        const auto [a,h,z]=layout.handle(4,s);
        const double w=d.tank==2?.233:d.tank==0?.17:.11;
        m.box({a,h+.08,z},{.81,.32,.068},slate);
        if (std::abs(d.tankStation-d.wingStation)*L>.25)
            m.beam({a,h+.19,z},layout.spine((d.tankStation-.5)*L),.079,slate);
        mark=m.faces.size();
        shell(m,z,{{a-6*w,h,.01,.01},{a-2*w,h,w,w},{a+3*w,h,w,w},{a+5*w,h,.01,.01}},navy);
        capture(clearance::tank,s);
        shell(m,z,{{a+2*w,h,w+.01,w+.01},{a+2.6*w,h,w+.01,w+.01}},ember);
    }
}

void airplane(Mesh& m,const solar::Aircraft& d) {
    standardParts(m,d,nullptr);
    attached::plane(m,d);
}

void airfield(Mesh& m) {
    using Run=solar::PlaneFlight;
    auto patch=[&](double x,double z,double dx,double dz,Color c,double y=.03) {
        m.quad({x-dx/2,y,z-dz/2},{x-dx/2,y,z+dz/2},{x+dx/2,y,z+dz/2},{x+dx/2,y,z-dz/2},c);
    };
    const double start=Run::runwayStart,end=Run::runwayEnd;
    patch(210,-97,410,142,0x939fa1,.005);
    patch(1000,0,end-start,65,0x636e72,.01);
    patch(1000,0,end-start,2*Run::runwayHalfWidth,0x394550,.015);
    for (double x=start+65;x<end-55;x+=44) patch(x,0,20,.46,pearl);
    for (double s:{-1.,1.}) {
        patch(1000,29*s,end-start,.6,pearl);
        for (double x=start;x<=end;x+=50) {
            m.box({x,.13,31*s},{.25,.25,.25},slate);
            m.box({x,.31,31*s},{.44,.14,.44},x<0||x>2000?ember:0x9feafa);
        }
        for (double z=-22;z<=22;z+=4) if (std::abs(z)>2)
            patch(1000+s*1075,z,27,1.8,pearl);
        for (double z:{-11.,11.}) {
            patch(1000+880*s,z,37,5.3,pearl);
            for (double a:{670.,520.,370.}) patch(1000+a*s,z,23,1.6,pearl);
        }
    }
    for (double x:{55.,250.,375.}) patch(x,-51,.32,43,0xf4bf53,.025);
    for (double x:{66.,246.,354.}) {
        m.box({x,8,-118},{76,16,65},alloy);
        m.box({x,16.3,-118},{78,.7,67},slate);
        m.box({x,7,-85.35},{58,14,.4},navy);
        for (double u=-24;u<28;u+=8) {
            m.box({x+u,6.6,-85},{7.8,13,.4},u==0?slate:0x7d93a7);
            m.box({x+u,9,-84.74},{7.4,1.2,.2},glass);
        }
        m.box({x,14.4,-85.1},{76,.85,1},ember);
    }
    m.box({148,4,-94},{37,8,26},pearl);
    auto tower=[&](double a,double b,double r,double t,Color c){
        m.cylinder({148,a,-94},{148,b,-94},r,t,c,8);
    };
    tower(8,29,6,4.7,alloy);
    tower(29,32,5,10,navy);
    tower(32,37,9.3,10.4,glass);
    tower(37,38,11,11,pearl);
    tower(38,45,.28,.14,ember);
    tower(45,45.55,.39,.39,0xff6742);
    for (double x:{-55.,130.,590.,1900.}) {
        m.beam({x,0,49},{x,6.6,49},.079,pearl);
        for (int i=0;i<5;++i)
            m.cylinder({x+.66*i,6.55-.24*i,49},{x+.66*(i+1),6.31-.24*i,49},
                       .48-.061*i,.419-.061*i,i%2?pearl:ember,8);
    }
}
} // namespace viewer::aviation

namespace viewer::clearance::detail {
void stock(Solids& all,const solar::Aircraft& d) {
    three::Mesh mesh;
    aviation::standardParts(mesh,d,&all);
}
} // namespace viewer::clearance::detail

namespace viewer::attached {
three::V handle(const solar::Aircraft& d,int category,int side) {
    return aviation::Layout{d}.handle(category,side);
}

double radius(const solar::Aircraft& d,double station,double angle) {
    return solar::aircraftRadius(d,station,angle);
}
} // namespace viewer::attached
