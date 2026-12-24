#include "spaceport.hpp"
#include "snapshot_file.hpp"
#include "hud.hpp"
#include "models.hpp"
#include "aviation.hpp"
#include "finishes.hpp"
#include <numbers>

namespace viewer::spaceport {
using namespace three;
namespace {
constexpr Color ice=0xe6edf2, pale=0x9caec2, blue=0x3297cf, amber=0xff9940;
constexpr Color steel=finish::metal(0x51627a),dark=finish::matte(0x18283a);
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
    for (std::size_t i=0;i<object.faces.size();++i) {
        const auto& f=object.faces[i];
        const V a=origin+scale*f.a,b=origin+scale*f.b,c=origin+scale*f.c;
        if (i<object.normals.size()) {
            const auto& n=object.normals[i];
            m.smoothTri(a,b,c,f.color,n[0],n[1],n[2]);
        } else m.tri(a,b,c,f.color);
    }
}
}

Lens camera(double width,double height) {
    const V eye{49,88,209},target{0,11,0};
    const V forward=normalized(target-eye),right=normalized(cross3(forward,{0,1,0}));
    return {eye,right,cross3(right,forward),forward,std::min(width*.79,height*1.22),width*.5,height*.48};
}

// Keep the four toolbar actions distinct, even with both a station
// and a saved flight available in an 800-point window.
static NSRect locationLabel(NSSize s) {
    return NSMakeRect(NSMinX(card(s,0)),s.height-83,s.width>=1000?171:135,44);
}
static NSRect controlButton(NSSize s) {
    return NSMakeRect(NSMaxX(locationLabel(s))+10,s.height-83,s.width>=1000?190:153,44);
}
static NSRect stationButton(NSSize s) {
    return NSMakeRect(NSMaxX(controlButton(s))+10,s.height-82,s.width>=1000?185:149,42);
}
Action pick(NSPoint p,NSSize size,const Atlas* a) {
    if (NSPointInRect(p,controlButton(size))) return Action::missionControl;
    if (NSPointInRect(p,stationButton(size)) && a && a->stationState()) return Action::mapStation;
    for(int i=0;i<3;i++) if (NSPointInRect(p,card(size,i))) return options[i].action;
    if (NSPointInRect(p,topButton(size,0))) return Action::open;
    if (resume() && NSPointInRect(p,topButton(size,1))) return Action::resumeLast;
    for (int i=0;i<3;i++) if (NSPointInRect(p,bounds(size,i))) return options[i].action;
    return Action::none;
}

void draw(NSSize s,Action hover,const Atlas* a) {
    using namespace drawing;
    const bool wide=s.width>=1000;
    const double m=NSMinX(card(s,0));
    const auto toolbar=NSUnionRect(topButton(s,0),topButton(s,resume()?1:0));
    hud::surface(NSInsetRect(toolbar,-4,-4),22);
    const auto title=locationLabel(s);
    hud::surface(title,22);
    symbol(@"location.fill",m+(wide?24:19),NSMidY(title),16,hud::mint);
    text(@"Sage Flats",m+(wide?46:35),NSMidY(title),wide?19:17,white,0,false,0,true);
    const auto mc=controlButton(s);
    hud::surface(mc,22);
    const auto label=hud::control(NSInsetRect(mc,3,3),{.hot=hover==Action::missionControl});
    if (wide) symbol(@"point.3.connected.trianglepath.dotted",NSMinX(mc)+24,NSMidY(mc),17,hud::mint);
    text(@"Mission Control",NSMinX(mc)+(wide?43:16),NSMidY(mc),14,label,0,false,0,true);
    text(@"J",NSMaxX(mc)-21,NSMidY(mc),12,hud::muted,.5,true,0,true);
    if (const auto station=a?a->stationState():std::nullopt) {
        const auto rect=stationButton(s);
        hud::surface(rect,21);
        const auto ink=hud::control(NSInsetRect(rect,3,3),{.hot=hover==Action::mapStation});
        symbol(@"antenna.radiowaves.left.and.right",NSMinX(rect)+(wide?23:18),NSMidY(rect),14,0xd4afff);
        const auto title=[NSString stringWithFormat:@"Station  ·  %.0f km",
                          (norm(station->position)-solar::earthRadius)/1000.];
        text(title,NSMidX(rect)+12,NSMidY(rect),wide?13:12,ink,.5,false,0,true);
    }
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

// A steerable dish at its parked elevation. The feed sits one focal
// length above the vertex of a parabolic bowl y = r² / (4 f).
static void dish(Mesh& m,V foot,V pointing) {
    const V axis=normalized(pointing),u=normalized(cross3(axis,{0,1,0})),v=cross3(axis,u);
    const V hub=foot+V{0,10,0};
    constexpr double radius=6.9,focal=6.6;
    auto radial=[&](int i) { return std::cos(i*tau/20)*u+std::sin(i*tau/20)*v; };
    auto bowl=[&](double r,V dir) { return hub+r*dir+(r*r/(4*focal))*axis; };
    m.cylinder(foot,foot+V{0,1,0},3.34,3.34,dark,10);
    m.cylinder(foot+V{0,1,0},hub,2.52,1.58,ice,10);
    m.cylinder(foot+V{0,6,0},foot+V{0,7,0},2.1,2.1,blue,10);
    m.cylinder(hub-2.55*u,hub+2.55*u,1.1,1.1,steel,8);
    const V focus=hub+focal*axis;
    for (int i=0;i<20;++i) {
        const V p=radial(i),q=radial(i+1);
        const V a=bowl(radius,p),b=bowl(radius,q);
        const V c=bowl(radius*.49,p),d=bowl(radius*.49,q);
        m.tri(hub,c,d,finish::matte(pale));
        m.quad(c,d,b,a,finish::matte(i%5?ice:0xc2d0d5));
        m.quad(a,b,b-.32*axis,a-.32*axis,steel);
        if (i%5==0) m.beam(bowl(.80*radius,p),focus,.096,steel,4);
    }
    m.cylinder(focus-.26*axis,focus+.35*axis,.61,.41,dark,8);
    m.cylinder(focus+.35*axis,focus+.49*axis,.41,.42,amber,8);
}

// Metres. The center view is a static presentation of the two workshops.
void campus(Mesh& m) {
    // Surface paint stays below the shadow receiving plane. A few flat
    // triangles give the access road, apron and hardstands distinct scales.
    auto stripe=[&](double x,double z,double w,double d,Color c,double y=.032) {
        const V p{x-.5*w,y,z-.5*d},a{w,0,0},b{0,0,d};
        m.quad(p,p+b,p+a+b,p+a,c);
    };
    stripe(0,44,420,17,finish::matte(0x293342),.01);
    for (int i=-24;i<=24;++i) stripe(8.*i,44,4,.21,ice);
    for (double z:{35.9,52.1}) stripe(0,z,420,.29,pale);
    for (int i=-9;i<=9;++i) stripe(i*12.,17, .11,36,0x526372,.011);
    for (int i=-1;i<4;++i) stripe(0,i*9.+5,235,.10,0x526372,.012);
    for (double x:{-62.,28.,58.}) {
        stripe(x,19,.23,32,amber);
        for (double dx:{-11.,11.}) {
            stripe(x+dx,18,.24,27,ice);
            stripe(x+dx,31.5,4,.31,ice);
        }
        stripe(x,10,5,.3,amber);
    }
    for (double x:{-89.,-5.,75.}) {
        for (int i=0;i<10;++i) stripe(x,37.7+i*1.41,4.8,.67,0xced0c5);
        for (int i=0;i<6;++i) stripe(x,3+i*5.,.21,3.4,ice);
    }
    auto building=[&](double x,double z,double w,double h,Color trim) {
        const double face=z+20;
        // Narrow strips on a vertical wall are paint, so they need only
        // their visible surface. Deep reveals and ledges still cast shadows.
        auto label=[&](double dx,double y,double dz,double width,double height,Color color) {
            const V p{x+dx-width*.5,y,face+dz},u{width,0,0},v{0,height,0};
            m.quad(p,p+u,p+u+v,p+v,color);
        };
        m.box({x,h*.5,z},{w,h,40},pale);
        m.box({x,h,z},{w+1,.9,41},steel);
        m.box({x,h-.94,z},{w+.18,1.,40.5},trim);
        m.box({x,h*.45,face},{w*.74,h*.90,.4},dark);
        m.box({x,.9*h,face+.68},{w*.77,.62,1.48},finish::metal(0x243241));
        for (int i=-4;i<=4;++i) {
            const double dx=w*.083*i;
            m.box({x+dx,h*.43,face+.38},{w*.08,h*.86,.52},finish::metal(0x425569));
            // Section breaks, vision panels and an inset personnel door.
            for (double t:{.24,.5,.75}) label(dx,h*t,.66,w*.08,.14,dark);
            for (double t:{.28,.77}) {
                label(dx,h*t,.67,w*.069,h*.045,finish::glazing(0x192f45));
                label(dx,h*(t+.026),.68,w*.069,h*.013,finish::glazing(0x5987a8));
            }
            if (std::abs(i)==3) {
                label(dx,0,.68,1.96,2.72,dark);
                label(dx,1.6,.70,1.26,.71,finish::glazing(0x84b0c8));
                label(dx,2.94,.69,2.05,.24,finish::lamp(0xffecc4));
            }
        }
        for (int i=-3;i<=3;++i) {
            const double bay=x+w*.13*i;
            m.box({bay,h+.9,z-2},{w*.1,1.3,25},ice);
            m.box({bay,h+1.6,z-2},{w*.073,.18,21},finish::glazing(0x264456));
            for (int k=-2;k<=2;++k) stripe(bay,z-2+k*3.55,w*.074,.15,steel,h+1.71);
            m.box({bay,h+.98,z+15.2},{w*.077,.96,2.46},pale);
        }
        for (double sign:{-1.,1.}) {
            const double dx=sign*w*.428;
            m.box({x+dx,h*.48,face+.6},{w*.12,h*.96,1.4},ice);
            label(dx,1.9,1.315,w*.069,h*.82,steel);
            label(dx,1.9,1.335,w*.044,h*.82,trim);
            for(int j=1;j<h/4;++j) {
                m.box({x+sign*(w*.5+.1),j*3.65,z},{.3,1.7,34},finish::glazing(0x25445d));
                label(dx,3.65*j,1.36,w*.12,.21,pale);
            }
            m.box({x+dx,h+1.29,face-.18},{1.15,1.45,1.15},steel);
            m.box({x+dx,h+2.16,face-.18},{.77,.48,.77},finish::lamp(0xff5837));
        }
        for (int j=-3;j<=3;++j) m.box({x+w*.5+.26,h*.46,z+j*5.45},{.40,h*.92,.29},steel);
        for (int i=-2;i<=2;++i) label(w*.138*i,h*.87,1.03,w*.095,.32,finish::lamp(0xffebbe));
        stripe(x,face+1.54,w,.35,trim);
        stripe(x,face+1.12,w,.53,steel);
        stripe(x,face+.48,w,.89,dark);
    };
    for (auto& b:facilities) building(b.x,b.z,b.width,b.height,b.trim);
    Mesh r,p;
    rocket(r,solar::Rocket{},0,-1);
    insert(m,r,{-29,.25,17},1);
    const V pad{-29,0,17};
    m.cylinder(pad,pad+V{0,.023,0},11.6,11.6,dark,32);
    m.cylinder(pad+V{0,.026,0},pad+V{0,.037,0},11,11,amber,32);
    m.cylinder(pad+V{0,.04,0},pad+V{0,.046,0},10.72,10.72,finish::matte(0x38485a),32);
    m.cylinder(pad+V{0,.055,0},pad+V{0,.25,0},3.48,3.48,dark,16);
    for (int k=0;k<16;++k) {
        const V radial{std::cos(k*tau/16),0,std::sin(k*tau/16)};
        const V a=pad+V{0,.051,0}+9.3*radial,b=a-.77*radial;
        const V edge=.19*cross3(radial,{0,1,0});
        m.quad(a-edge,b-edge,b+edge,a+edge,ice);
    }
    aviation::airplane(p,solar::Aircraft{});
    insert(m,p,{28,.12,24},1.7);
    insert(m,p,{58,.12,22},1.25);
    for(int i=0;i<5;++i) {
        const V at{-104.+i*5.5,0,16.};
        const double h=i<3?15:10;
        m.cylinder(at,at+V{0,h,0},2.16,2.16,ice,12);
        m.cylinder(at+V{0,h,0},at+V{0,h+1.1,0},2.16,1.58,pale,12);
        m.cylinder(at+V{0,h+1.1,0},at+V{0,h+1.6,0},1.58,.59,ice,12);
        m.cylinder(at+V{0,h*.64,0},at+V{0,h*.71,0},2.21,2.21,i<3?amber:blue,12);
        m.beam(at+V{0,1,1.96},at+V{0,1,4},.25,pale,6);
    }
    m.beam({-104,1,20},{-79,1,20},.24,dark,6);
    // Keep the parked antennae outside the hangar entrance and the road.
    dish(m,{84,0,21},{-.38,.79,.48});
    dish(m,{99,0,14},{-.26,.81,.45});
    dish(m,{113,0,6},{-.16,.86,.54});
    for(int i=-6;i<=6;++i) {
        V p{18.*i,.07,31};
        m.beam(p,p+V{0,7,0},.09,steel);
        m.box(p+V{0,7,0},{2,.48,.7},steel);
        m.box(p+V{0,6.73,.14},{1.71,.19,.61},finish::lamp(0xffe6bf));
    }
}

// Both rooms scale with the preview. The assembly axes and work platforms
// differ so an aircraft can be inspected wingtip to wingtip.
// The alignment marks belong to the floor, so they foreshorten with the
// camera and give a scale cue when comparing two wings or a nozzle angle.
static void turntable(Mesh& m,Mesh& lamps,bool plane) {
    const double r=plane?9.8:12.8;
    const Color trim=plane?blue:amber;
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
        // Build only the visible side bevel and the top of the plinth.
        // The narrow luminous rim sits inside a recessed metal channel.
        m.quad(point(angle,r+.39,0),point(end,r+.39,0),
               point(end,r,.14),point(angle,r,.14),dark);
        m.quad(point(angle,r,.14),point(end,r,.14),
               point(end,r-.15,.17),point(angle,r-.15,.17),trim);
        m.tri({0,.17,0},point(end,r-.15,.17),point(angle,r-.15,.17),finish::matte(0x354659));
        strip(m,angle,end,r-1.09,r-1.04,.179,finish::polished(0x687a8a));
        strip(m,angle,end,r-.33,r-.19,.18,dark);
        strip(m,angle,angle+(major?.011:.005),r-(major?.92:.62),r-.39,.18,
              major?0xffbe6a:0xc2d5da);
        strip(m,angle,end,r*.53,r*.53+.027,.177,finish::metal(0x53697a));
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
    auto ground=[&](double x,double z,double width,double depth,double y,Color color) {
        const V p{x-width*.5,y,z-depth*.5},a{width,0,0},b{0,0,depth};
        m.quad(p,p+b,p+a+b,p+a,color);
    };
    ground(0,0,2*w,2*w,0,finish::matte(0x47586a));
    for(int i=-12;i<=12;++i) {
        ground(i*8.,0,.062,w*2,.008,finish::matte(0x334354));
        ground(0,i*8.,w*2,.062,.009,finish::matte(0x334354));
    }
    for(int side=0;side<4;++side) {
        const V dir{std::sin(side*tau/4),0,std::cos(side*tau/4)};
        const V along{dir.z,0,-dir.x};
        auto wall=[&](Mesh& mesh,double x,double y,double z,double a,double b,double c,Color color) {
            // The camera is always inside. Window glass, lamps and recessed
            // panel lines have no visible back or end faces.
            if (c<=.4) {
                const V p=(x-.5*a)*along+V{0,y-.5*b,0}+(z-.5*c)*dir;
                const V u=a*along,v{0,b,0};
                mesh.quad(p,p+v,p+v+u,p+u,color);
                return;
            }
            mesh.box(x*along+V{0,y,0}+z*dir,side%2?V{c,b,a}:V{a,b,c},color);
        };
        wall(m,0,h*.5,w,2*w,h,2,finish::matte(0x435369));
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
                m.beam(foot,head,.43,finish::metal(0x25364b),5);
            }
            wall(m,mid,h*.088,w-1.93,step-3,h*.15,.7,finish::metal(0x2a394f));
            for (int j=0;j<4;++j)
                wall(m,mid,h*(.041+j*.025),w-2.4,step-4,.24,.25,finish::metal(0x5c7080));
            wall(lights,mid,h*.135,w-2.41,step*.74,.52,.18,0x90d3e6);
            for(int k=0;k<6;k++) {
                const double y=h*(.12+.14*k);
                wall(m,mid,y,w-1.9,step-2,.36,.2,steel);
                if(k==3 || k==5) {
                    wall(lights,mid,y,w-2,step-3,h*.051,.2,0xb8deef);
                    for(int j=-1;j<2;j++) wall(m,mid+step*j*.21,y,w-2.25,.25,h*.07,.3,steel);
                }
            }
            wall(m,mid,h*.23,w-3.23,step*.72,1.15,.84,dark);
            wall(lights,mid,h*.23,w-3.66,step*.63,.51,.15,0xfff5dc);
            wall(m,mid,h*.08,w-2.63,step*.63,h*.015,.16,dark);
            for (int j=-1;j<=1;++j)
                wall(m,mid+.19*step*j,h*.08,w-2.72,step*.167,h*.012,.16,finish::glazing(0x41627a));
        }
        for (double y:{h*.17,h*.48,h*.79}) {
            wall(m,0,y,w-4,2*w,1.5,7,dark);
            wall(m,0,y+2,w-7.5,2*w,.24,.3,trim);
            wall(m,0,y+1.4,w-7.5,2*w,.13,.3,steel);
            for (int j=-18;j<=18;++j)
                wall(m,step*j/3,y+1.32,w-7.46,.14,1.21,.26,pale);
        }
        // A parked bridge crane and twin hoists give the room a scale
        // cue without placing geometry in the assembly envelope.
        if (side%2==0) {
            const double level=.42*h;
            wall(m,0,level,w-15,w*1.91,2.4,4,0xd18a33);
            wall(m,0,level-1.24,w-15,w*1.93,.36,4.4,dark);
            for (double x:{-.45*w,.44*w}) {
                wall(m,x,level-2,w-15,7,1.65,5,steel);
                for (double dx:{-1.,1.}) wall(m,x+dx,level*.77,w-15,.21,level*.45,.18,dark);
                wall(m,x,level*.55,w-15,3.8,2.9,2,amber);
                wall(m,x,level*.55,w-16.1,3.8,.74,.1,dark);
                wall(lights,x,level-2,w-17.5,3.4,.4,.21,0xffbf5b);
            }
        }
    }
    m.box({0,h+1,0},{2*w,2,2*w},dark);
    for(int i=-5;i<=5;i++) {
        m.box({i*step,h-2,0},{1,4,2*w},steel);
        lights.box({i*step,h-4,0},{1.4,.15,1.76*w},0xd4eafa);
    }
    for(double z:{-28.,28.}) {
        ground(0,z,w*1.94,.51,.035,trim);
        for(int i=-10;i<=10;i++) ground(8.*i,z+2,3.8,.36,.04,ice);
    }
    turntable(m,lights,aircraft);
    for(int i=-4;i<=4;++i) {
        const double x=(aircraft?62.:35.)+i*4.2;
        for(double sign:{-1.,1.}) {
            m.box({x,2.1,sign*45},{3.8,4.2,4.2},i%3?steel:trim);
            m.box({x,4.1,sign*45},{3.86,.34,4.34},dark);
            m.box({x,2.81,sign*42.87},{2.5,.57,.17},pale);
        }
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
