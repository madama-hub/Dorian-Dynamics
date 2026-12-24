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
    V roof;
};
const Option options[]{
    {Action::buildRocket,@"arrow.up.circle",@"Rocket hangar",@"W",0xffbe73,{-94,70,-31}},
    {Action::buildPlane,@"airplane",@"Aircraft hangar",@"A",0x79dffb,{86,29,39}},
    {Action::orbitalMap,@"globe.americas.fill",@"Tracking station",@"M",0x75edc1,{51,21,-89}},
    {Action::missionControl,@"point.3.connected.trianglepath.dotted",@"Mission Control",@"J",0xd5bfff,{-44,31,71}}
};
// The same mesh drives rendering and object selection. Only test actual
// triangles when the ray reaches the local bounds of a facility.
struct Group {
    std::size_t first,last;
    V lo,hi;
    Action action;
};
struct Campus {
    Mesh mesh;
    std::vector<Group> groups;
    std::size_t start=0;
    void finish(Action action) {
        V lo{1.e9,1.e9,1.e9},hi{-1.e9,-1.e9,-1.e9};
        for(auto i=start;i<mesh.faces.size();++i) {
            const auto& f=mesh.faces[i];
            for (V p:{f.a,f.b,f.c}) {
                lo={std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
                hi={std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
            }
        }
        groups.push_back({start,mesh.faces.size(),lo,hi,action});
        start=mesh.faces.size();
    }
};
const Campus& site();
V ray(const Lens& lens,NSPoint p,NSSize s) {
    return lens.forward+((p.x-lens.cx)/lens.focal)*lens.right+
           ((p.y+lens.cy-s.height)/lens.focal)*lens.up;
}
Action intersect(const Lens& lens,V direction) {
    const auto& scene=site();
    double depth=1.e6;
    Action action=Action::none;
    for(const auto& g:scene.groups) {
        double near=0,far=depth;
        auto slab=[&](double lo,double hi,double origin,double rate) {
            if (std::abs(rate)<1.e-10) return origin>=lo && origin<=hi;
            const double a=(lo-origin)/rate,b=(hi-origin)/rate;
            near=std::max(near,std::min(a,b));
            far=std::min(far,std::max(a,b));
            return near<=far;
        };
        if (!slab(g.lo.x,g.hi.x,lens.eye.x,direction.x) ||
            !slab(g.lo.y,g.hi.y,lens.eye.y,direction.y) ||
            !slab(g.lo.z,g.hi.z,lens.eye.z,direction.z)) continue;
        for(auto k=g.first;k<g.last;++k) {
            const auto& f=scene.mesh.faces[k];
            const V ab=f.b-f.a,ac=f.c-f.a,t=lens.eye-f.a,p=cross3(direction,ac);
            const double det=dot3(ab,p);
            if (std::abs(det)<1.e-10) continue;
            const double u=dot3(t,p)/det;
            if (u<0 || u>1) continue;
            const V q=cross3(t,ab);
            const double v=dot3(direction,q)/det;
            if (v<0 || u+v>1) continue;
            const double distance=dot3(ac,q)/det;
            if (distance>0 && distance<depth) { depth=distance; action=g.action; }
        }
    }
    return action;
}

double margin(NSSize s) { return std::clamp(s.width*.024,18.,40.); }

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

Lens camera(double width,double height,const Atlas::CampusCamera& view) {
    const V target{view.east,11.,view.south};
    const double r=view.distance*std::cos(view.elevation);
    V eye=target+V{r*std::sin(view.yaw),view.distance*std::sin(view.elevation),r*std::cos(view.yaw)};
    // Lift the eye smoothly over the tall bay if a low orbit crosses its roof.
    for(const auto& venue:options) {
        const auto d=eye-venue.roof;
        const double half=venue.action==Action::buildPlane?42.:28.;
        const double gap=std::max(std::abs(d.x)-half,std::abs(d.z)-27.);
        eye.y=std::max(eye.y,venue.roof.y+6.-std::max(0.,gap));
    }
    const double toPad=std::hypot(eye.x+163.,eye.z+41.);
    eye.y=std::max(eye.y,62.-std::max(0.,toPad-11.));
    const V forward=normalized(target-eye);
    const V right=normalized(cross3(forward,{0,1,0}));
    return {eye,right,cross3(right,forward),forward,std::min(width*.79,height*1.22),width*.5,height*.51};
}

static void translate(Atlas::CampusCamera& v,V d) {
    v.east=std::clamp(v.east+d.x,-180.,190.);
    v.south=std::clamp(v.south+d.z,-137.,135.);
}
void drag(Atlas::CampusCamera& v,NSSize s,double dx,double dy,bool pan) {
    if (!pan) {
        v.yaw=std::remainder(v.yaw-.006*dx,tau);
        v.elevation=std::clamp(v.elevation-.005*dy,.09,1.52);
        return;
    }
    const auto l=camera(s.width,s.height,v);
    const auto flat=cross3({0,1,0},l.right);
    translate(v,(-v.distance/l.focal)*(dx*l.right+(dy/std::max(.28,-l.forward.y))*flat));
}
void zoom(Atlas::CampusCamera& v,NSSize s,NSPoint p,double change) {
    // The point on the pan plane under the cursor stays fixed during
    // zoom. Rays near the horizon only change distance.
    const auto l=camera(s.width,s.height,v);
    const V dir=ray(l,p,s);
    const double before=v.distance;
    v.distance=std::clamp(before*std::exp(change),57.,620.);
    if (dir.y<-.12) {
        const auto hit=l.eye+((11.-l.eye.y)/dir.y)*dir;
        const auto offset=hit-V{v.east,11.,v.south};
        if (norm(offset)<before*1.5)
            translate(v,(1.-v.distance/before)*offset);
    }
}

// Keep the four toolbar actions distinct, even with both a station
// and a saved flight available in an 800-point window.
static NSRect locationLabel(NSSize s) {
    return NSMakeRect(margin(s),s.height-83,s.width>=1000?171:135,44);
}
static NSRect controlButton(NSSize s) {
    return NSMakeRect(NSMaxX(locationLabel(s))+10,s.height-83,s.width>=1000?190:153,44);
}
static NSRect stationButton(NSSize s) {
    return NSMakeRect(NSMaxX(controlButton(s))+10,s.height-82,s.width>=1000?185:149,42);
}
static NSRect resetButton(NSSize s) {
    return NSMakeRect(s.width-margin(s)-132,22,132,36);
}
using Pins=std::array<NSRect,std::size(options)>;
static Pins pins(NSSize s,const Lens& lens) {
    Pins pins{};
    for(int i=0;i<int(pins.size());++i) {
        const auto p=lens.camera(options[i].roof);
        if (p.z<3) continue;
        const auto pixel=lens.project(p);
        const double width=s.width>=1000?174.:159.;
        NSRect rect=NSMakeRect(pixel.x-.5*width,s.height-pixel.y+13,width,33);
        if (NSMidX(rect)<0 || NSMidX(rect)>s.width || NSMinY(rect)<64 ||
            NSMaxY(rect)>s.height-87) continue;
        rect.origin.x=std::clamp(rect.origin.x,6.,s.width-width-6);
        for (int j=0;j<i;++j) if (NSIntersectsRect(rect,pins[j])) {
            rect=NSMakeRect(pixel.x-16.5,s.height-pixel.y+13,33,33);
            if (NSIntersectsRect(rect,pins[j])) { rect=NSZeroRect; break; }
        }
        pins[i]=rect;
    }
    return pins;
}
Action pick(NSPoint p,NSSize size,const Atlas* a) {
    if (NSPointInRect(p,controlButton(size))) return Action::missionControl;
    if (NSPointInRect(p,stationButton(size)) && a && a->stationState()) return Action::mapStation;
    if (NSPointInRect(p,topButton(size,0))) return Action::open;
    if (resume() && NSPointInRect(p,topButton(size,1))) return Action::resumeLast;
    if (NSPointInRect(p,resetButton(size))) return Action::resetView;
    if (NSPointInRect(p,locationLabel(size))) return Action::none;
    const auto lens=camera(size.width,size.height,a?a->campus:Atlas::CampusCamera{});
    return pickFacility(p,size,lens,true);
}

Action pickFacility(NSPoint p,NSSize size,const Lens& lens,bool labels) {
    if (labels) {
        const auto tags=pins(size,lens);
        for (int i=0;i<int(tags.size());++i)
            if (NSPointInRect(p,tags[i])) return options[i].action;
    }
    return intersect(lens,ray(lens,p,size));
}

void drawFacilities(NSSize s,const Lens& lens,Action hover,bool map) {
    using namespace drawing;
    const bool wide=s.width>=1000;
    const auto tags=pins(s,lens);
    for (int i=0;i<int(tags.size());++i) {
        const auto& o=options[i];
        const auto rect=tags[i];
        if (NSIsEmptyRect(rect) || (map && NSMinY(rect)<148)) continue;
        const auto anchor=lens.project(lens.camera(o.roof));
        const double y=NSMidY(rect),x=NSMinX(rect);
        line(NSMidX(rect),NSMinY(rect),anchor.x,s.height-anchor.y,o.accent,.90,1.4);
        dotAt(anchor.x,s.height-anchor.y,2.7,o.accent,1.);
        const auto hot=hover==o.action;
        hud::surface(rect,16.5);
        if (hot) box(rect,16.5,o.accent,.94);
        symbol(o.icon,x+18,y,14,hot?hud::panel:o.accent);
        if (NSWidth(rect)>45) {
            text(o.name,x+32,y,wide?13:12,hot?hud::panel:white,0,false,0,true);
            if (!map) text(o.key,NSMaxX(rect)-15,y,11,hot?hud::panel:o.accent,.5,true,0,true);
        }
    }
}

void draw(NSSize s,Action hover,const Atlas* a) {
    using namespace drawing;
    const bool wide=s.width>=1000;
    const double m=margin(s);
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
    const auto lens=camera(s.width,s.height,a?a->campus:Atlas::CampusCamera{});
    drawFacilities(s,lens,hover);
    const auto reset=resetButton(s);
    hud::surface(reset,18);
    const auto color=hud::control(reset,{.hot=hover==Action::resetView});
    symbol(@"viewfinder",NSMinX(reset)+20,NSMidY(reset),15,color);
    text(@"Reset view",NSMinX(reset)+35,NSMidY(reset),13,color,0,false,0,true);
    text(@"R",NSMaxX(reset)-17,NSMidY(reset),11,hud::mint,.5,true,0,true);
    const auto hints=NSMakeRect(m,22,336,36);
    hud::surface(hints,18);
    symbol(@"move.3d",m+20,40,15,hud::mint);
    text(@"Drag to orbit     ⇧ Drag to pan     Scroll to zoom",m+37,40,12,white,0,false,0,true);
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

namespace {
Campus buildSite() {
    Campus site;
    auto& m=site.mesh;
    // The survey datum is Y=0. Separate the precast aprons, roads and
    // paint by centimetres so grazing views retain their painted markings.
    auto stripe=[&](double x,double z,double w,double d,Color c,double y=.032) {
        const V p{x-.5*w,y,z-.5*d},a{w,0,0},b{0,0,d};
        m.quad(p,p+b,p+a+b,p+a,c);
    };
    constexpr Color asphalt=finish::matte(0x323d49),concrete=finish::matte(0x7d8b94);
    auto road=[&](V a,V b,double width=9.) {
        const V dir=normalized(b-a),side=cross3(dir,{0,1,0});
        auto paint=[&](V p,V q,double w,double h,Color c) {
            const V d=.5*w*side,up{0,h,0};
            m.quad(p-d+up,p+d+up,q+d+up,q-d+up,c);
        };
        paint(a,b,width,.01,asphalt);
        for (double t:{-.46,.46}) {
            const V offset=(t*width)*side;
            paint(a+offset,b+offset,.18,.024,ice);
        }
        for (double d=3.;d<norm(b-a)-4;d+=8.) paint(a+d*dir,a+(d+3.)*dir,.26,.026,amber);
    };
    auto apron=[&](double x,double z,double w,double d) {
        stripe(x,z,w,d,concrete,-.045);
        for (double i=7;i<w;i+=7) stripe(x-.5*w+i,z,.12,d,steel,-.023);
        for (double i=7;i<d;i+=7) stripe(x,z-.5*d+i,w,.12,steel,-.022);
    };
    auto disk=[&](V v,double radius,double height,Color c) {
        m.cylinder(v+V{0,-.09,0},v+V{0,height,0},radius,radius,c,64);
    };
    // Offset runway and taxiway. The roundabout branches to four sites.
    stripe(183,0,34,1210,asphalt,.01);
    for(double x:{167.,199.}) stripe(x,0,.32,1200,ice);
    for(int k=-23;k<=23;++k) stripe(183,k*25.,.42,14,ice);
    for(double s:{-1.,1.}) for(int i=0;i<8;++i)
        stripe(170.75+i*3.5,s*580.,2.1,25,ice);
    stripe(145,82,44,18,concrete,-.03);
    stripe(145,82,44,.64,amber,.05);
    for(double z:{74.,90.}) stripe(145,z,44,.21,ice,.05);
    road({-30,0,0},{-174,0,0},12.);
    road({-174,0,3},{-174,0,-37},12.);
    road({0,0,-30},{0,0,-118});
    road({-4.5,0,-118},{96,0,-118});
    road({30,0,0},{145,0,0});
    road({140,0,-4.5},{140,0,78});
    road({0,0,30},{0,0,126});
    road({-96,0,122},{145,0,122});
    road({-100,0,126},{-100,0,6});
    road({140,0,91},{140,0,122});
    disk({},39,.04,concrete);
    disk({},37,.06,asphalt);
    disk({},27,.08,ice);
    disk({},26.5,.1,finish::matte(0x637b4d));
    for (int i=0;i<28;++i) {
        const double a=i*tau/28;
        const V out{std::cos(a),0,std::sin(a)},tangent=cross3(out,{0,1,0});
        const V p=31.8*out+V{0,.074,0},d=.14*out,u=1.5*tangent;
        m.quad(p-d-u,p-d+u,p+d+u,p+d-u,ice);
    }
    // The center plinth supports a rotating sculpture.
    disk({},13,.17,concrete);
    disk({},9,.46,steel);
    disk({},8.6,.59,dark);
    m.cylinder({0,.59,0},{0,1.3,0},7.6,7.3,steel,28);
    apron(-95,-33,90,54);
    apron(-166,-41,52,54);
    apron(87,58,102,92);
    apron(60,-78,106,65);
    apron(-44,72,85,56);
    // Small groups break up hardstand edges. The seed affects only this
    // display mesh, which is built once and shared by every camera angle.
    unsigned seed=44;
    auto random=[&] {
        seed=1664525u*seed+1013904223u;
        return double(seed>>8)/16777216.;
    };
    auto tree=[&](V root,double size) {
        const double h=size*(.81+.38*random());
        const auto color=finish::matte(random()<.5?0x3e713e:0x487440);
        m.cylinder(root,root+V{0,h*.57,0},.045*h,.031*h,0x4e3b2b,5);
        m.cylinder(root+V{0,h*.32,0},root+V{0,h*.68,0},.22*h,.30*h,color,6);
        m.cylinder(root+V{0,h*.68,0},root+V{0,h,0},.30*h,.09*h,color+0x0b1003,6);
    };
    auto row=[&](double x,double z,double dx,double dz,int n,double size) {
        for(int i=0;i<n;++i)
            tree({x+i*dx+random()-.5,-.13,z+i*dz+random()-.5},size);
    };
    row(-151,12,8,0,13,6.6);
    row(-113,32,0,7,13,8);
    row(-87,38,7,0,9,5.6);
    row(-82,107,7,0,5,5.6);
    row(-36,107,7,0,4,5.6);
    row(12,48,0,7,10,7.5);
    row(28,42,0,7,11,5.);
    row(42,112,8,0,12,5.6);
    row(-115,-67,7,0,11,6.5);
    row(-12,-47,0,-8,8,8.);
    row(17,-39,8,0,12,6.);
    row(125,-36,0,-8,11,8.);
    for(int i=0;i<24;++i) {
        const double a=i*tau/24;
        tree({22*std::cos(a),.09,22*std::sin(a)},4.8);
    }
    // Walkways and marked employee parking by the operations building.
    stripe(-44,108,5,25,pale);
    for(double z:{-145.,-85.,0.,145.,232.,302.}) {
        for(double x:{164.,202.}) {
            m.box({x,.35,z},{.3,.8,.3},steel);
            m.box({x,.8,z},{.39,.27,.39},finish::lamp(0x87e8ff));
        }
    }
    for (double z:{-310.,310.}) {
        stripe(152,z,28,13,concrete,-.032);
        stripe(152,z,28,.32,amber,.042);
        stripe(145,z*.5,12,310,concrete,-.039);
        stripe(145,z*.5,.34,310,amber,.054);
    }
    for (int i=0;i<5;++i) {
        const double x=39.+18.*i;
        stripe(x,92,6,.45,ice,.07);
        stripe(x,92,.43,5,ice,.07);
    }
    stripe(-92,74,5,40,concrete);
    stripe(-23,48,41,3,ice);
    apron(-68,21,45,13);
    for (int i=0;i<12;++i) {
        const double x=-88.+3.7*i;
        stripe(x,20,.14,9,ice,.07);
        if(i==11 || random()<.25) continue;
        m.box({x+1.86,.75,20},{2.,1.16,4.7},i%3?ice:blue);
        m.box({x+1.86,1.51,20.23},{1.81,.61,2.49},finish::glazing(0x243b51));
        for(double xOffset:{.93,2.79}) for(double z:{18.6,21.5})
            m.box({x+xOffset,.32,z},{.38,.73,.75},dark);
    }
    for (int i=0;i<10;++i) {
        V p{-116.+i*26.,0,130.};
        m.beam(p,p+V{0,7,0},.14,steel,5);
        m.box(p+V{0,7,0},{.9,.45,3.8},steel);
        m.box(p+V{0,6.75,-1.34},{.83,.12,1.1},finish::lamp(0xffe6bf));
    }
    site.finish(Action::none);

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
    building(-94,-31,47,68,amber);
    // Detached pad with a service tower, access bridge and propellant farm.
    Mesh r,p;
    rocket(r,solar::Rocket{},0,-1);
    const V pad{-166,0,-41};
    insert(m,r,pad+V{0,.25,0},1);
    disk(pad,17,.025,dark);
    disk(pad,15,.046,amber);
    disk(pad,14.4,.064,asphalt);
    disk(pad,4.,.25,dark);
    for(double dx:{-2.,2.}) for(double dz:{-2.,2.})
        m.box(pad+V{dx+9,25,dz},{.6,50,.6},steel);
    for(int k=0;k<10;++k) {
        const V b=pad+V{9,k*5.,0};
        m.box(b,{5,.4,5},k%2?steel:amber);
        for(double sign:{-1.,1.}) {
            m.beam(b+V{-2,0,2*sign},b+V{2,5,2*sign},.21,pale,4);
            m.beam(b+V{2*sign,0,-2},b+V{2*sign,5,2},.21,pale,4);
        }
    }
    m.box(pad+V{5,40,0},{8,1.8,2},ice);
    for(int i=0;i<5;++i) {
        const V at{-133.,0,-39.+i*6.};
        const double h=i<3?15:10;
        m.cylinder(at,at+V{0,h,0},2.4,2.4,ice,12);
        m.cylinder(at+V{0,h,0},at+V{0,h+1.6,0},2.4,.59,pale,12);
        m.cylinder(at+V{0,h*.64,0},at+V{0,h*.71,0},2.46,2.46,i<3?amber:blue,12);
        m.beam(at+V{1.96,1,0},at+V{4,1,0},.25,pale,6);
    }
    m.beam({-129,1,-39},{-129,1,-15},.24,dark,6);
    site.finish(Action::buildRocket);

    // Aircraft hall with a curved shell and a clear-span sliding door.
    const V bay{86,0,39};
    auto arch=[&](double angle,double z) {
        return bay+V{39*std::sin(angle),14+15*std::cos(angle),z};
    };
    for(int i=0;i<24;++i) {
        const auto a=tau*(i-12)/48,b=tau*(i-11)/48;
        m.quad(arch(a,-22),arch(a,22),arch(b,22),arch(b,-22),i%4?ice:pale);
        for(double z:{-21.,21.}) {
            const V foot=bay+V{0,13,z};
            m.tri(foot,arch(a,z),arch(b,z),i%4?finish::glazing(0x366680):blue);
            m.tri(foot,arch(b,z),arch(a,z),i%4?finish::glazing(0x366680):blue);
        }
    }
    m.box(bay+V{0,6.6,0},{78,13.2,42},pale);
    for (int i=0;i<=6;++i) {
        const double z=18.-6.*i;
        for(double side:{-1.,1.}) {
            const V end=bay+V{side*39.,6.6,z};
            m.box(end,{.8,13.2,.7},steel);
            m.box(end+V{0,6.1,0},{.9,1.08,5.8},blue);
            m.box(end+V{0,1.3,0},{.3,3.8,5.2},finish::glazing(0x30485d));
            m.box(end+V{0,-4,0},{.35,1.7,5.2},finish::glazing(0x375469));
        }
    }
    for(double z:{-21.1,21.1}) {
        m.box(bay+V{0,6,z},{69,12,.5},dark);
        m.box(bay+V{0,13.6,z},{80,1.7,2},blue);
        for(int k=-5;k<=5;++k) {
            const auto v=bay+V{6.1*k,5.9,z};
            m.box(v,{5.9,11.8,1},finish::metal(0x455b70));
            m.box(v+V{0,2,0},{5.6,1.6,1.1},finish::glazing(0x6bb2dc));
        }
    }
    for(double dx:{-29.,0.,29.}) {
        stripe(86+dx,81,.32,36,amber);
        for (double sign:{-1.,1.}) stripe(86+dx+sign*13.,82,.24,35,ice);
    }
    aviation::airplane(p,solar::Aircraft{});
    insert(m,p,{55,.12,84},1.42);
    insert(m,p,{86,.12,79},1.84);
    insert(m,p,{117,.12,84},1.42);
    site.finish(Action::buildPlane);

    // Tracking complex. The smaller dishes sit on individual pedestals.
    m.box({51,6,-91},{58,12,24},ice);
    m.box({51,9,-91},{58.4,3.8,24.4},finish::glazing(0x214559));
    m.box({51,12,-91},{60,.71,26},steel);
    for(int i=-4;i<=4;++i) {
        m.box({51+6.*i,6,-78.6},{.7,12,.9},pale);
        m.box({51+6.*i,12.6,-91},{5,.69,15},finish::glazing(0x274771));
        for(int k=-3;k<=3;++k)
            stripe(51+6.*i,-91+2.*k,5,.16,ice,12.96);
    }
    for (int i=-1;i<2;++i) {
        const V at{51.+i*27.,0,-59.+i*i*3.};
        disk(at,10,.12,steel);
        dish(m,at,{-.19+i*.19,.79,.48});
    }
    for(int i=0;i<3;++i) {
        m.box({13.+i*5.,2.1,-87},{4.25,4.2,6},steel);
        m.box({13.+i*5.,4.25,-87},{4.3,.15,6},pale);
    }
    disk({98,0,-91},12,.12,steel);
    dish(m,{98,0,-91},{.7,.74,.5});
    site.finish(Action::orbitalMap);

    // Mission Control wraps a glazed observation floor around a central
    // stair core. Horizontal louvers cast shadows on the lower floors.
    const V control{-44,0,71};
    for(double side:{-1.,1.}) {
        const double x=control.x+side*27.;
        for(int j=-2;j<=2;++j) {
            m.box({x,9,71.+j*4.},{14.2,.73,3.5},pale);
            m.box({x,9.42,71.+j*4.},{13.6,.18,2.65},finish::glazing(0x2a4664));
        }
        for(int j=-3;j<=3;++j) for(double dz:{-12.31,12.31})
            m.box({x+j*2.52,4.3,71.+dz},{.33,8.5,.51},steel);
    }
    auto tier=[&](double y,double h,double a,double b,Color c) {
        m.cylinder(control+V{0,y,0},control+V{0,y+h,0},a,b,c,32);
    };
    m.box(control+V{0,4.2,0},{70,8.4,24},ice);
    m.box(control+V{0,5.6,0},{70.2,3.2,24.2},finish::glazing(0x23475e));
    m.box(control+V{0,8.4,0},{71,.7,25},steel);
    tier(0,12,19,19,ice);
    tier(1,8,19.1,19.1,finish::glazing(0x143551));
    for (int i=0;i<3;++i) tier(1+i*3.8,.47,20,20,pale);
    tier(12,9,13,13,steel);
    tier(18,3,14,18,ice);
    tier(21,6,17,18,finish::glazing(0x37637d));
    tier(27,.8,19,19,steel);
    tier(27.8,.7,19,18.3,ice);
    tier(28.5,1.5,11,10,pale);
    for (int i=0;i<24;++i) {
        const V v{std::sin(i*tau/24),0,std::cos(i*tau/24)};
        m.beam(control+17.*v+V{0,21,0},control+18.*v+V{0,27,0},.22,ice,5);
    }
    site.finish(Action::missionControl);
    return site;
}
const Campus& site() {
    static const Campus data=buildSite();
    return data;
}
} // namespace
const Mesh& campus() { return site().mesh; }

// Move only the kinetic exhibit and shuttle. All other geometry stays
// in the same cached vertex buffer during camera orbits and idle frames.
const Mesh& sculpture() {
    static const Mesh model=[] {
        Mesh m;
        for (double k:{-1.,1.}) {
            auto arc=[&](double t) {
                return V{k*7*std::cos(t),10+9*std::cos(t),12*std::sin(t)};
            };
            for(int i=0;i<36;++i) m.beam(arc(i*tau/36),arc((i+1)*tau/36),.42,k<0?ice:amber,6);
        }
        m.cylinder({0,1.3,0},{0,9.,0},.8,.47,steel);
        m.cylinder({0,7.1,0},{0,9.3,0},.5,3.3,steel,16);
        m.cylinder({0,9.3,0},{0,11.1,0},3.3,3.3,finish::polished(blue),16);
        m.cylinder({0,11.1,0},{0,13.3,0},3.3,.5,ice,16);
        return m;
    }();
    return model;
}
Transform exhibit(double seconds) {
    const double a=.25*seconds;
    const V x{std::cos(a),0,std::sin(a)};
    return {{},x,{0,1,0},cross3(x,{0,1,0})};
}

// Positive X follows the road tangent and Y remains vertical.
Transform route(double seconds) {
    const double a=.198*seconds;
    const V out{std::cos(a),0,std::sin(a)};
    return {34.2*out+V{0,.07,0},cross3(out,{0,1,0}),{0,1,0},-1.*out};
}
const Mesh& shuttle() {
    static const Mesh bus=[] {
        Mesh m;
        m.box({0,1.26,0},{8.9,1.86,2.7},ice);
        m.box({0,2.3,0},{8.95,1.45,2.78},finish::glazing(0x15344a));
        m.box({0,3.1,0},{9,.33,2.86},amber);
        m.box({.95,3.35,0},{3.5,.25,1.93},pale);
        for(double x:{-2.9,2.9}) for(double z:{-1.32,1.32})
            m.cylinder({x,.57,z-.26},{x,.57,z+.26},.56,.56,dark,8);
        return m;
    }();
    return bus;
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
