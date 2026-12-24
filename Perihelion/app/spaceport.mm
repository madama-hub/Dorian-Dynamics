#include "spaceport.hpp"
#include "snapshot_file.hpp"
#include "hud.hpp"
#include "models.hpp"
#include "aviation.hpp"
#include <numbers>

namespace viewer::spaceport {
using namespace three;
namespace {
constexpr Color ice=0xe6edf2, steel=0x51627a, pale=0x9caec2, dark=0x18283a, blue=0x3297cf, amber=0xff9940;
constexpr double tau=2*std::numbers::pi;
struct Option {
    Action action; NSString* icon; NSString* name; NSString* key; Color accent;
};
const Option options[]{
    {Action::buildRocket,@"arrow.up.circle",@"Rocket hangar",@"W",0xffbe73},
    {Action::buildPlane,@"airplane",@"Aircraft hangar",@"A",0x79dffb},
    {Action::orbitalMap,@"globe.americas.fill",@"Tracking station",@"M",0x75edc1}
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
    return NSMakeRect(margin+(width+gap)*i,margin,width,std::clamp(s.height*.105,60.,75.));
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
    const auto toolbar=NSUnionRect(topButton(s,0),topButton(s,resume()?1:0));
    hud::surface(NSInsetRect(toolbar,-4,-4),22);
    const auto title=NSMakeRect(m,s.height-83,wide?171:154,44);
    hud::surface(title,22);
    symbol(@"location.fill",m+24,NSMidY(title),16,hud::mint);
    text(@"Sage Flats",m+46,NSMidY(title),wide?19:17,white,0,false,0,true);
    for(int i=0;i<(resume()?2:1);++i) {
        const auto r=topButton(s,i);
        const auto color=hud::control(r,{.hot=hover==(i?Action::resumeLast:Action::open),.selected=i!=0});
        symbol(i?@"play.fill":@"folder",NSMidX(r)-(i?36:31),NSMidY(r),14,color);
        text(i?@"Resume":@"Open",NSMidX(r)+11,NSMidY(r),13,color,.5,false,0,true);
    }
    const auto tray=NSUnionRect(card(s,0),card(s,2));
    hud::surface(tray,23);
    for(int i=0;i<3;i++) {
        const auto& o=options[i]; const auto r=card(s,i);
        const auto left=NSMinX(r)+18,y=NSMidY(r);
        const bool hot=o.action==hover;
        if (hot) {
            // Link the highlighted destination to the physical building.
            const auto building=bounds(s,i);
            const double x=NSMidX(building),pin=NSMaxY(building)+18;
            line(x,pin-14,x,pin-34,o.accent,.94,2);
            dotAt(x,pin-34,3,o.accent,1.);
            dotAt(x,pin,18,hud::panel,.94);
            symbol(o.icon,x,pin,19,o.accent);
            box(NSInsetRect(r,5,5),18,o.accent,.13);
            text(o.key,NSMaxX(r)-27,y,12,o.accent,.5,true,0,true);
        } else symbol(@"chevron.right",NSMaxX(r)-27,y,12,hud::muted);
        if (i) {
            const double x=(NSMinX(r)+NSMaxX(card(s,i-1)))*.5;
            line(x,y-14,x,y+14,white,.14);
        }
        symbol(o.icon,left+11,y,wide?23:20,o.accent);
        text(o.name,left+35,y,wide?17:14,hot?o.accent:white,0,false,0,true);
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
// The alignment marks belong to the floor, so they foreshorten with the
// camera and give a scale cue when comparing two wings or a nozzle angle.
static void turntable(Mesh& m,Mesh& lamps,bool plane) {
    const double r=plane?9.8:12.8;
    const Color trim=plane?blue:amber;
    m.cylinder({0,.04,0},{0,.09,0},r+.39,r+.39,dark,96);
    m.cylinder({0,.09,0},{0,.14,0},r,r,trim,96);
    m.cylinder({0,.14,0},{0,.17,0},r-.15,r-.15,0x354659,96);
    auto point=[](double t,double distance,double y) {
        return V{distance*std::cos(t),y,distance*std::sin(t)};
    };
    auto strip=[&](Mesh& mesh,double a,double b,double inner,double outer,double h,Color c) {
        mesh.quad(point(a,inner,h),point(b,inner,h),point(b,outer,h),point(a,outer,h),c);
    };
    for (int i=0;i<120;++i) {
        const auto angle=tau*i/120;
        const auto end=tau*(i+1)/120;
        const bool major=i%10==0;
        strip(m,angle,end,r-1.09,r-1.04,.179,0x687a8a);
        strip(m,angle,end,r-.33,r-.19,.18,dark);
        strip(m,angle,angle+(major?.011:.005),r-(major?.92:.62),r-.39,.18,
              major?0xffbe6a:0xc2d5da);
        strip(m,angle,end,r*.53,r*.53+.027,.177,0x53697a);
        if (major) {
            strip(lamps,angle-.064,angle+.064,r+.06,r+.17,.128,0xc0e5ef);
            strip(m,angle,angle+.004,r*.55,r-1.12,.179,0x26374a);
        }
    }
    for (int i=-4;i<=4;++i) {
        const double x=i*r*.18,z=std::sqrt((r-1.12)*(r-1.12)-x*x);
        m.box({x,.174,0},{.017,.005,z*2},0x283a4b);
        m.box({0,.174,x},{z*2,.005,.017},0x283a4b);
    }
    for (double s:{-1.,1.}) for (int i=1;i<=5;++i) {
        const auto x=s*(i*.95+.4);
        m.box({x,.182,0},{.58,.005,.058},0x8798a1);
        m.box({0,.182,x},{.058,.005,.58},0x8798a1);
    }
}

void hangar(Mesh& m,Mesh& lights,bool aircraft) {
    const Color trim=aircraft?blue:amber;
    const double h=aircraft?66:168,w=aircraft?163:117,step=w/6;
    m.box({0,-1,0},{2*w,2,2*w},0x495c70);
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
            // Riveted diagonal braces on the inner face of each wall.
            for (double level:{.18,.49}) {
                const double dirX=i%2==0?1.:-1.;
                const auto foot=(mid-.43*dirX*step)*along+V{0,h*level,0}+(w-2.7)*dir;
                const auto head=(mid+.43*dirX*step)*along+V{0,h*(level+.29),0}+(w-2.7)*dir;
                m.beam(foot,head,.43,0x25364b,5);
            }
            wall(m,mid,h*.088,w-1.93,step-3,h*.15,.7,0x2a394f);
            for (int j=0;j<4;++j)
                wall(m,mid,h*(.041+j*.025),w-2.4,step-4,.24,.25,0x5c7080);
            wall(lights,mid,h*.135,w-2.41,step*.74,.52,.18,0x90d3e6);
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
    turntable(m,lights,aircraft);
    for(int i=-4;i<=4;++i) {
        const double x=(aircraft?62.:35.)+i*4.2;
        for(double sign:{-1.,1.}) m.box({x,2.1,sign*45},{3.8,4.2,4.2},i%3?steel:trim);
    }
}

void field(Mesh& m) {
    // Flat and level by construction, like the aircraft contact model.
    auto parcel=[&](double x,double z,double w,double d,Color c,double y) {
        m.quad({x,y,z},{x,y,z+d},{x+w,y,z+d},{x+w,y,z},c);
    };
    parcel(-48000,-48000,96000,96000,0x536c50,-.45);
    // Seeded irregular parcels and tree lines replace the repeating grid.
    // This local scenery has no influence on the windless flight model.
    unsigned seed=30;
    auto unit=[&](){seed=1664525u*seed+1013904223u; return (seed>>8)/16777216.;};
    constexpr std::array<Color,9> crops{0x75814b,0x586e43,0x909151,0x6d8046,0x706d45,
                                       0x857347,0x637953,0x8d8251,0x546a45};
    for (double z=-8500;z<8500;) {
        const double d=205+490*unit();
        for (double x=-8500;x<8500;) {
            const double w=160+740*unit();
            const auto color=crops[int(unit()*crops.size())];
            parcel(x,z,w-8,d-7,color,-.24);
            if (std::abs(z)<2600 && std::abs(x)<3700) {
                // Furrows, narrow headlands and occasional access roads.
                const int n=6+int(9*unit());
                for (int i=0;i<n;++i)
                    parcel(x+8+i*(w-22)/n,z+12,.45*(w-22)/n,d-32,color+0x040502,-.17);
                if (unit()<.46 && (std::abs(z)>300 || x < -1100 || x>2300)) {
                    for (int i=0;i<14;++i) {
                        const double dx=x+12+(w-30)*i/14.,r=4+3*unit();
                        const V p{dx,0,z-3};
                        const V crown=p+V{0,6+6*unit(),0};
                        const auto tint=unit()<.5?0x314d37u:0x465b36u;
                        for (int j=0;j<5;++j) {
                            auto edge=[&](double a){return p+V{r*std::cos(a),0,r*std::sin(a)};};
                            m.tri(edge(j*tau/5),crown,edge((j+1)*tau/5),tint);
                        }
                    }
                }
            }
            x+=w;
        }
        if (unit()<.42) parcel(-8500,z-6,17600,5,0xa09271,-.13);
        z+=d;
    }
    parcel(-330,-211,2660,408,0x657947,-.10);
    for (int i=0;i<31;++i) parcel(-327+i*86,-206,43,398,0x697d4a,-.08);
    parcel(-188,97,2400,7,0x877d66,-.04);
    parcel(-89,-65,2190,16,0x566066,-.03);
    parcel(-89,-57,2190,.28,0xffbb4e,-.01);
    for(double x:{-88.,510.,1080.,1570.,2084.}) {
        parcel(x,-65,16,36,0x566066,-.02);
        parcel(x+8,-57,.28,28,0xffbb4e,-.007);
    }
    aviation::airfield(m);
}
} // namespace viewer::spaceport
