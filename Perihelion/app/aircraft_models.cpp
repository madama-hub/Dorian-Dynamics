#include "aviation.hpp"
#include <numbers>

namespace viewer::aviation {
namespace {
using namespace three;
constexpr Color pearl=0xf5f8f6, alloy=0xb3cad7, slate=0x45607a, navy=0x163454, rubber=0x182535,
                glass=0x29618a, ember=0xfe8046, teal=0x26c0c3;

// Loft elliptical sections along +X. The canopy and external tanks use the
// same construction as the skin, but independent profiles and materials.
struct Ring { double x,y,ry,rz; };
void shell(Mesh& m,double z,std::initializer_list<Ring> profile,Color paint,bool stripe=false) {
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

void airplane(Mesh& m,const solar::Aircraft& d) {
    const auto& wing=solar::wings[d.wing];
    const double L=solar::airframes[d.airframe].length, y=solar::landingGears[d.gear].height+.1;
    const double r=L*.054, canopy=L*.047;
    shell(m,0,{
        {-.50*L,y+.31,.01,.01},{-.44*L,y+.24,.29*r,.23*r},
        {-.25*L,y+.11,.72*r,.69*r},{-.07*L,y,r,r},
        {.19*L,y,r,r},{.29*L,y,.88*r,.90*r},
        {.39*L,y-.035,.65*r,.61*r},{.47*L,y-.12,.23*r,.22*r},{.5*L,y-.14,.005,.005}
    },pearl,true);
    const double deck=y+r*.77;
    shell(m,0,{{.027*L,deck,.01,.04},{.15*L,deck,.90*canopy,.78*canopy},
               {.235*L,deck,canopy,.79*canopy},{.305*L,deck,.56*canopy,.61*canopy},
               {.354*L,deck-.09,.02,.08}},glass);
    shell(m,0,{{.231*L,deck,canopy+.01,.80*canopy},{.238*L,deck,canopy+.01,.80*canopy}},navy);
    auto wheel=[&](double x,double z,double size,V top) {
        const V hub{x,size,z};
        m.beam(hub,top,.061,alloy);
        m.beam(hub,top+V{.31,0,0},.034,slate);
        const V side{0,0,size*.38};
        m.cylinder(hub-side,hub+side,size,size,rubber,16);
        m.cylinder(hub-1.09*side,hub+1.09*side,size*.54,size*.54,alloy,12);
        m.cylinder(hub-1.14*side,hub+1.14*side,size*.22,size*.22,navy,8);
    };
    const double tire=d.gear==2?.31:d.gear==0?.24:.19;
    wheel(.32*L,0,.81*tire,{.29*L,y-.22,0});
    for (double s:{-1.,1.}) {
        const double span=wing.span*.5,sweep=d.wing==2?.45:d.wing==1?.075:.21;
        const V tip{-.015*L-span*sweep,y+.18,s*span};
        foil(m,{-.015*L,y-.12,0},tip,{0,1,0},wing.area/(.69*wing.span),.38,teal);
        m.box(tip,{.17,.094,.086},s>0?0x37ebb1:0xff5446);
        wheel(-.098*L,s*(1.16+.11*d.gear),tire,{-.059*L,y-.115,s*.83});
        if (d.tail==1)
            foil(m,{-.342*L,y+.21,0},{-.462*L,y+1.94,s*2.02},{0,.76,-s*.65},1.63,.37,ember);
        else {
            foil(m,{-.357*L,y+.25,0},{-.446*L,y+.42,s*2.35},{0,1,0},1.58,.40,teal);
            if (s>0 || d.tail==2) {
                const double z=d.tail==2?s*1.1:0;
                foil(m,{-.37*L,y+.27,z},{-.471*L,y+(d.tail==2?1.99:2.48),z*1.25},
                     {0,0,1},1.83,.34,ember);
            }
        }

        // Two rear-mounted engine pods. The jet catalogue gives total thrust.
        const double size=d.engine==2?.46:d.engine==1?.32:.38;
        const V center{-.177*L,y+.21,s*(.63*r+size)};
        const auto axis=[&](double x){return center+V{size*x,0,0};};
        m.cylinder(axis(-3),axis(-1.85),.72*size,size,slate,16);
        m.cylinder(axis(-1.85),axis(1.7),size,size,pearl,16);
        m.cylinder(axis(1.7),axis(2.1),size,.96*size,ember,16);
        m.cylinder(axis(2.1),axis(2.13),.78*size,.78*size,rubber,16);
        m.cylinder(axis(2.13),axis(2.42),.34*size,.02,alloy,12);
        m.cylinder(axis(-3.03),axis(-3),.61*size,.61*size,rubber,16);
        const double z=s*span*.57,h=y-.24,w=d.tank==2?.233:d.tank==0?.17:.11;
        m.box({-.015*L-.57*sweep*span,h+.08,z},{.81,.32,.068},slate);
        const double a=-.015*L-.57*sweep*span;
        shell(m,z,{{a-6*w,h,.01,.01},{a-2*w,h,w,w},{a+3*w,h,w,w},{a+5*w,h,.01,.01}},navy);
        shell(m,z,{{a+2*w,h,w+.01,w+.01},{a+2.6*w,h,w+.01,w+.01}},ember);
    }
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
