#include "spaceport.hpp"
#include "snapshot_file.hpp"
#include "drawing.hpp"
#include "models.hpp"
#include "aviation.hpp"
#include <numbers>

namespace viewer::spaceport {
using namespace three;
namespace {
constexpr Color ice=0xe6edf2, steel=0x51627a, pale=0x9caec2, dark=0x18283a, blue=0x3297cf, amber=0xff9940;
constexpr double tau=2*std::numbers::pi;
struct Option {
    Action action; NSString* icon; NSString* name; NSString* detail; NSString* key; Color accent;
};
const Option options[]{
    {Action::buildRocket,@"arrow.up.circle",@"Rocket hangar",@"Build and stage a launch vehicle",@"W",0xffbe73},
    {Action::buildPlane,@"airplane",@"Aircraft hangar",@"Build a plane and take off",@"A",0x79dffb},
    {Action::orbitalMap,@"globe.americas.fill",@"Tracking station",@"Explore the Solar System",@"M",0x75edc1}
};
struct Building { double x,z,width,height; Color trim; };
constexpr Building facilities[]{{-62,-20,42,66,amber},{30,-16,75,22,blue},{92,-28,36,13,blue}};
// Use the same camera as the renderer, in Cocoa points with Y up.
NSRect bounds(NSSize s,int i) {
    const auto lens=camera(s.width,s.height);
    NSRect rect=NSZeroRect;
    auto corner=[&](V v) {
        const auto p=lens.project(lens.camera(v));
        rect=NSUnionRect(rect,NSMakeRect(p.x-1,s.height-p.y-1,2,2));
    };
    const auto& b=facilities[i];
    for (double dx:{-.5,.5}) for(double dz:{-20.,20.}) for(double h:{0.,b.height})
        corner({b.x+dx*b.width,h,b.z+dz});
    if (i==0) corner({-29,0,17});
    if (i==1) corner({28,0,32});
    if (i==2) corner({82,0,18});
    return rect;
}
NSRect card(NSSize s,int i) {
    double gap=std::clamp(s.width*.012,9.,20.),margin=gap*2;
    double width=(s.width-2*margin-2*gap)/3;
    return NSMakeRect(margin+(width+gap)*i,margin,width,std::min(s.height*.18,133.));
}
bool resume() { return [NSUserDefaults.standardUserDefaults stringForKey:lastFlightKey].length>0; }
NSRect topButton(NSSize s,int i) { return NSMakeRect(s.width-162-144*i,s.height-79,135,36); }
void insert(Mesh& m,const Mesh& object,V origin,double scale) {
    for(auto& f:object.faces) m.tri(origin+scale*f.a,origin+scale*f.b,origin+scale*f.c,f.color);
}
}

Lens camera(double width,double height) {
    const V eye{49,88,209},target{0,11,0};
    const V forward=normalized(target-eye),right=normalized(cross3(forward,{0,1,0}));
    return {eye,right,cross3(right,forward),forward,std::min(width*.79,height*1.22),width*.5,height*.48};
}

Action pick(NSPoint p,NSSize size) {
    for(int i=0;i<3;i++) if (NSPointInRect(p,card(size,i))) return options[i].action;
    if (NSPointInRect(p,topButton(size,0))) return Action::open;
    if (resume() && NSPointInRect(p,topButton(size,1))) return Action::resumeLast;
    for (int i=0;i<3;i++) if (NSPointInRect(p,bounds(size,i))) return options[i].action;
    return Action::none;
}

void draw(NSSize s,Action hover) {
    using namespace drawing;
    const bool wide=s.width>=1000;
    const double m=NSMinX(card(s,0));
    NSGradient* shade=[[NSGradient alloc] initWithStartingColor:ink(0x020a15,.94) endingColor:ink(0x020a15,0)];
    [shade drawInRect:NSMakeRect(0,0,s.width,NSMaxY(card(s,0))+75) angle:90];
    [shade drawInRect:NSMakeRect(0,s.height-144,s.width,144) angle:270];
    text(@"PERIHELION    /    SPACE CENTER",m+2,s.height-40,11,cyan,0,true,2,true);
    text(@"Sage Flats",m,s.height-78,wide?34:27,white,0,false,0,true);
    for(int i=0;i<(resume()?2:1);++i) {
        auto r=topButton(s,i);
        box(r,9,hover==(i?Action::resumeLast:Action::open)?0x355570:0x102336,.95,.25);
        text(i?@"Resume last flight":@"Open file    ⌘O",NSMidX(r),NSMidY(r),12,i?0x75edc1:white,.5,false,0,true);
    }
    for(int i=0;i<3;i++) {
        const auto& o=options[i]; const auto r=card(s,i);
        const auto left=NSMinX(r)+19,top=NSMaxY(r);
        const bool hot=o.action==hover;
        if (hot) {
            const auto building=bounds(s,i);
            const double x=NSMidX(building),y=NSMidY(building);
            box(NSMakeRect(x-76,y-15,152,30),8,0x0b192a,.94,.33);
            text(o.name,x,y,13,o.accent,.5,false,0,true);
        }
        box(r,15,hot?0x19364b:0x0b192a,.965,hot?.5:.2);
        symbol(o.icon,left+11,top-23,20,o.accent);
        box(NSMakeRect(NSMaxX(r)-45,top-35,27,24),6,o.accent,hot?.32:.12,.12);
        text(o.key,NSMaxX(r)-31,top-23,13,o.accent,.5,true,0,true);
        text(o.name,left,NSMidY(r)-5,wide?22:18,white,0,false,0,true);
        text(o.detail,left,NSMinY(r)+20,wide?13:11,0xb6cadd);
    }
}

// Metres. The center view is a static presentation of the two workshops.
void campus(Mesh& m) {
    m.box({0,.07,44},{420,.08,17},0x303d50);
    for(int i=-24;i<=24;++i) m.box({8.*i,.13,44},{4,.025,.27},ice);
    auto building=[&](double x,double z,double w,double h,Color trim) {
        m.box({x,h*.5,z},{w,h,40},pale);
        m.box({x,h,z},{w+1,.9,41},steel);
        m.box({x,h*.95,z},{w+.18,2,40.5},trim);
        m.box({x,h*.45,z+20},{w*.74,h*.90,.4},dark);
        for(int i=-4;i<=4;++i)
            m.box({x+w*.087*i,h*.43,z+20.4},{w*.082,h*.86,.52},i==0?steel:0x47586d);
        for(int i=-3;i<=3;++i) {
            m.box({x+w*.13*i,h+.9,z-2},{w*.1,1.3,25},ice);
            m.box({x+w*.13*i,h+1.6,z-2},{w*.073,.18,21},0x415e75);
        }
        for(double sign:{-1.,1.}) {
            m.box({x+sign*w*.428,h*.48,z+20.6},{w*.12,h*.96,1.4},ice);
            m.box({x+sign*w*.428,h*.43,z+21.4},{w*.057,h*.86,.45},trim);
            for(int j=1;j<h/4;++j)
                m.box({x+sign*(w*.5+.1),j*3.65,z},{.3,1.7,34},0x36536c);
        }
    };
    for (auto& b:facilities) building(b.x,b.z,b.width,b.height,b.trim);
    Mesh r,p;
    rocket(r,solar::Rocket{},0,-1);
    insert(m,r,{-29,.25,17},1);
    m.cylinder({-29,.04,17},{-29,.25,17},11,11,dark,32);
    aviation::airplane(p,solar::Aircraft{});
    insert(m,p,{28,.12,24},1.7);
    insert(m,p,{58,.12,22},1.25);
    for(int i=0;i<5;++i) {
        const V at{-101.+i*5.,0,16.};
        m.cylinder(at,at+V{0,14,0},2,2,ice);
        m.cylinder(at+V{0,10,0},at+V{0,11,0},2.1,2.1,amber);
    }
    for(int i=0;i<3;i++) {
        V foot{82.+i*14.,0,18.-i*11.};
        m.cylinder(foot,foot+V{0,9,0},2,1.5,ice);
        const V axis{-.38,.79,.48},base=foot+V{0,9,0};
        m.cylinder(base,base+3*axis,1,7,ice,22);
        m.cylinder(base+3*axis,base+3.16*axis,7,6.6,pale,22);
        m.beam(base,base+7.5*axis,.2,steel);
    }
    for(int i=-6;i<=6;++i) {
        V p{18.*i,.07,31};
        m.beam(p,p+V{0,7,0},.09,steel);
        m.box(p+V{0,7,0},{2,.48,.7},ice);
    }
}

// Both rooms scale with the preview. The assembly axes and work platforms
// differ so an aircraft can be inspected wingtip to wingtip.
void hangar(Mesh& m,Mesh& lights,bool aircraft) {
    const Color trim=aircraft?blue:amber;
    const double h=aircraft?66:168,w=aircraft?163:117,step=w/6;
    m.box({0,-1,0},{2*w,2,2*w},0x566776);
    for(int i=-12;i<=12;++i) {
        m.box({i*8.,.016,0},{.08,.015,w*2},steel);
        m.box({0,.017,i*8.},{w*2,.015,.08},steel);
    }
    for(int side=0;side<4;++side) {
        const V dir{std::sin(side*tau/4),0,std::cos(side*tau/4)};
        const V along{dir.z,0,-dir.x};
        auto wall=[&](Mesh& mesh,double x,double y,double z,double a,double b,double c,Color color) {
            mesh.box(x*along+V{0,y,0}+z*dir,side%2?V{c,b,a}:V{a,b,c},color);
        };
        wall(m,0,h*.5,w,2*w,h,2,0x435369);
        for(int i=-6;i<=6;++i) {
            const double x=i*step;
            wall(m,x,h/2,w-1.6,1.6,h,2,dark);
            wall(m,x,5,w-2,2,10,2.2,trim);
            if(i==6) continue;
            const double mid=x+step*.5;
            for(int k=0;k<6;k++) {
                const double y=h*(.12+.14*k);
                wall(m,mid,y,w-1.4,step-2,.36,1.2,steel);
                if(k==3 || k==5) {
                    wall(lights,mid,y,w-2,step-3,h*.051,.2,0xb8deef);
                    for(int j=-1;j<2;j++) wall(m,mid+step*j*.21,y,w-2.25,.25,h*.07,.3,steel);
                }
            }
            wall(lights,mid,h*.23,w-2.28,step*.60,.64,.4,0xfff5dc);
        }
        for (double y:{h*.17,h*.48,h*.79}) {
            wall(m,0,y,w-4,2*w,1.5,7,dark);
            wall(m,0,y+1.8,w-7.5,2*w,.34,.3,trim);
        }
    }
    m.box({0,h+1,0},{2*w,2,2*w},dark);
    for(int i=-5;i<=5;i++) {
        m.box({i*step,h-2,0},{1,4,2*w},steel);
        lights.box({i*step,h-4,0},{1.4,.15,1.76*w},0xd4eafa);
    }
    for(double z:{-28.,28.}) {
        m.box({0,.06,z},{w*1.94,.035,.68},trim);
        for(int i=-10;i<=10;i++) m.box({8.*i,.1,z+2},{3.8,.04,.48},ice);
    }
    m.cylinder({0,.04,0},{0,.09,0},aircraft?42:19,aircraft?42:19,dark,64);
    const double radius=aircraft?40:18;
    m.cylinder({0,.09,0},{0,.12,0},radius,radius,trim,64);
    m.cylinder({0,.12,0},{0,.17,0},radius-.52,radius-.52,0x354659,64);
    for(int i=-4;i<=4;++i) {
        const double x=(aircraft?62.:35.)+i*4.2;
        for(double sign:{-1.,1.}) m.box({x,2.1,sign*45},{3.8,4.2,4.2},i%3?steel:trim);
    }
}

void field(Mesh& m) {
    // Flat and level by construction, like the aircraft contact model.
    m.box({0,-2,0},{96000,1.96,96000},0x678050);
    for(int x=-14;x<=14;++x) for(int z=-14;z<=14;++z) {
        unsigned key=unsigned(x)*6067u+unsigned(z)*3559u;
        m.box({x*528.,-.52,z*528.},{528,1,528},std::array<Color,4>{0x87955f,0x6a824e,0x8e9856,0x5d8056}[key%4]);
    }
    aviation::airfield(m);
}
} // namespace viewer::spaceport
