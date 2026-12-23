#include "lab.hpp"
#include "drawing.hpp"
#include "atmosphere.hpp"
#include "clearance.hpp"

#include <numbers>

namespace viewer::lab {
using namespace drawing;
namespace {
constexpr Color panel=0x091626, slate=0x172b42, mint=0x75edc1, coral=0xff9078, amber=0xffc674;
constexpr double alphaLimit=15.,rad=std::numbers::pi/180.;
constexpr double cone=solar::Ascent::gimbalLimit;
using A=Action;

void camera(Atlas& a) {
    if (a.airframe) {
        a.chase=a.testDetail?Atlas::ChaseCamera{-1.18,.27,.68,0}:Atlas::ChaseCamera{-.91,.54,1.,0};
    } else {
        const double height=a.blueprint->height(a.testStage);
        a.chase=a.testDetail?Atlas::ChaseCamera{.5,.04,std::clamp(10./height,.17,.7),1.2/height-.49}
                            :Atlas::ChaseCamera{.43,.11,1.08,0};
    }
}

struct Row {
    A action;
    NSString* label;
    double lo,hi,value;
    NSString* unit;
};
std::vector<Row> rows(const Atlas& a) {
    const auto& d=a.testDeflection;
    std::vector<Row> result{
        {A::testSpeed,@"Airspeed",0,a.airframe?220.:450.,a.testSpeed,@"m/s"},
        {A::testAlpha,@"Attack angle",-alphaLimit,alphaLimit,a.testAlpha,@"°"},
        {A::testFill,a.airframe?@"Fuel":@"Stage fuel",0,100,100*a.testFill,@"%"}
    };
    if (a.airframe) {
        result.push_back({A::testElevator,@"Elevator",-25,25,d.elevator,@"°"});
        result.push_back({A::testAileron,@"Ailerons",-20,20,d.aileron,@"°"});
        result.push_back({A::testRudder,@"Rudder",-25,25,d.rudder,@"°"});
        result.push_back({A::testFlap,@"Flaps",0,30,d.flap,@"°"});
    } else {
        result.push_back({A::testGimbalY,@"Gimbal Y",-cone,cone,d.gimbalY,@"°"});
        result.push_back({A::testGimbalZ,@"Gimbal Z",-cone,cone,d.gimbalZ,@"°"});
    }
    return result;
}

struct Frame {
    double w,h,side,height,top,bottom,right;
    explicit Frame(NSSize size):w(size.width),h(size.height),side(std::clamp(.213*w,202.,260.)),
        height(std::min(550.,h-164)),top((h+height)*.5),bottom(top-height),right(w-16-side) {}
    NSRect graph() const {
        return NSMakeRect(right+16,top-135-(height-252)*.58,side-32,(height-252)*.58);
    }
    NSRect track(int i) const {
        const double step=(height-82)/7;
        return NSMakeRect(32,top-45-(i+1)*step-(i>=3?32.:0),side-32,21);
    }
};

solar::Stability sample(const Atlas& a,double alpha) {
    return a.airframe?solar::analyze(*a.airframe,a.testFill,a.testSpeed,alpha,a.testDeflection):
        solar::analyze(*a.blueprint,a.testStage,a.testFill,a.testSpeed,alpha,a.testDeflection);
}

struct UI {
    Frame f;
    NSPoint location{};
    A hovered=A::none,hit=A::none;
    bool painting=false;
    void button(A action,NSRect r,NSString* title,bool chosen=false) {
        if (!painting) {
            if (NSPointInRect(location,r)) hit=action;
            return;
        }
        box(r,7,chosen?0x1a4652:hovered==action?0x345268:slate,.99,chosen?.42:.18);
        text(title,NSMidX(r),NSMidY(r),12,chosen?mint:white,.5,false,0,true);
        if (chosen) line(NSMinX(r)+6,r.origin.y+1,NSMaxX(r)-6,r.origin.y+1,mint,1,1.5);
    }
    void slider(const Row& row,int i) {
        const auto r=f.track(i);
        if (!painting) {
            if (NSPointInRect(location,NSInsetRect(r,-8,-3))) hit=row.action;
            return;
        }
        auto x=[&](double v){return NSMinX(r)+NSWidth(r)*(v-row.lo)/(row.hi-row.lo);};
        const auto value=x(row.value),origin=x(0),y=NSMidY(r);
        const auto col=i<3?cyan:amber;
        text(row.label,NSMinX(r),y+17,12,white,0,false,0,true);
        NSString* s=row.action==A::testSpeed?[NSString stringWithFormat:@"%.0f m/s",row.value]:
            row.action==A::testFill?[NSString stringWithFormat:@"%.0f%%",row.value]:
            [NSString stringWithFormat:@"%+.1f%@",row.value,row.unit];
        text(s,NSMaxX(r),y+17,12,col,1,true,0,true);
        line(NSMinX(r),y,NSMaxX(r),y,0x35485e,1,3);
        if (row.lo<0) line(origin,y-4,origin,y+4,white,.6);
        line(origin,y,value,y,col,1,3);
        dotAt(value,y,hovered==row.action?9:7,col,.21);
        dotAt(value,y,5,col,1);
        dotAt(value,y,2,panel,1);
    }
};

void plot(const Atlas& a,const Frame& f) {
    const auto d=sample(a,a.testAlpha);
    const auto r=f.graph();
    const double x=f.right+16,end=f.w-32,t=f.top;
    const bool neutral=std::abs(d.slope)<1.e-6;
    const auto color=neutral?amber:d.slope<0?mint:coral;
    text(@"PITCH STABILITY",x,t-22,11,cyan,0,true,.75,true);
    text(a.testSpeed==0?@"No airflow":neutral?@"Neutral":d.slope<0?@"Restoring":@"Destabilizing",
         x,t-49,19,color,0,false,0,true);
    text([NSString stringWithFormat:@"%+.3g kN·m/° at 0°",d.slope*rad*.001],x,t-73,12,white,0,true);
    line(x,t-89,end,t-89,dim,.31);
    text(@"Pitch moment",x,t-108,12,white,0,false,0,true);

    // Re-evaluate the same fixed-control model across the sweep. The
    // selected point is computed separately, including stall nonlinearities.
    constexpr int n=60;
    std::array<double,n+1> torque;
    double limit=std::max(1.,std::abs(d.moment));
    for (int i=0;i<=n;++i) {
        torque[i]=sample(a,alphaLimit*(2.*i/n-1)).moment;
        limit=std::max(limit,std::abs(torque[i]));
    }
    limit*=1.1;
    const double scale=limit>=1.e6?1.e6:limit>=1.e3?1.e3:1.;
    NSString* units=scale==1.e6?@"MN·m":scale==1.e3?@"kN·m":@"N·m";
    text(units,end,t-108,11,dim,1,true);
    auto y=[&](double m){return NSMidY(r)+.5*NSHeight(r)*m/limit;};
    auto u=[&](double alpha){return NSMidX(r)+.5*NSWidth(r)*alpha/alphaLimit;};
    box(r,6,0x040e1c,.94,.13);
    for (int i=-1;i<=1;++i) {
        line(x,y(i*.5*limit),end,y(i*.5*limit),dim,i?.18:.65);
        line(u(i*7.5),NSMinY(r),u(i*7.5),NSMaxY(r),dim,i?.18:.52);
    }
    // Interpolate the displayed 0.5° samples. A zero of pitch torque
    // alone does not imply level flight or even a restoring response.
    std::optional<double> balance;
    bool flat=true;
    for (int i=1;i<=n;++i) {
        line(x+(i-1)*NSWidth(r)/n,y(torque[i-1]),x+i*NSWidth(r)/n,y(torque[i]),cyan,1,2.1);
        const double left=torque[i-1],right=torque[i];
        if (std::abs(right)>1.e-6 || std::abs(left)>1.e-6) flat=false;
        if (left==right || left*right>0) continue;
        const double zero=alphaLimit*(2.*(i-1+left/(left-right))/n-1);
        if (!balance || std::abs(zero-a.testAlpha)<std::abs(*balance-a.testAlpha)) balance=zero;
    }
    if (balance && !flat) dotAt(u(*balance),y(0),3.5,mint,1);
    line(u(a.testAlpha),NSMinY(r),u(a.testAlpha),NSMaxY(r),amber,.7);
    dotAt(u(a.testAlpha),y(d.moment),6,panel,1);
    dotAt(u(a.testAlpha),y(d.moment),4,amber,1);
    text([NSString stringWithFormat:limit/scale<10?@"+%.1f":@"+%.0f",limit/scale],x,NSMaxY(r)+9,10,dim,0,true);
    text(@"−15°",x,NSMinY(r)-13,10,dim,0,true);
    text(@"0°",NSMidX(r),NSMinY(r)-13,10,dim,.5,true);
    text(@"+15°",end,NSMinY(r)-13,10,dim,1,true);
    text([NSString stringWithFormat:@"%+.3g %@",d.moment/scale,units],x,NSMinY(r)-37,14,amber,0,true,0,true);
    text([NSString stringWithFormat:@"%+.1f°",a.testAlpha],end,NSMinY(r)-37,12,white,1,true);

    const double b=f.bottom;
    if (f.height>488) {
        text(@"Zero moment",x,NSMinY(r)-63,12,white,0,false,0,true);
        text(flat?@"All angles":balance?[NSString stringWithFormat:@"≈ %+.1f°",*balance]:@"None here",
             end,NSMinY(r)-63,12,flat||balance?mint:dim,1,true);
    }
    line(x,b+90,end,b+90,dim,.31);
    text(@"STRUCTURAL LOAD",x,b+71,11,cyan,0,true,.75,true);
    stressGauge(d.stress,x,b+29,end-x);
    if (f.height>442) {
        text(d.stress.failed()?@"Exceeds the design limit":@"100% marks the failure limit",
             x,b+106,11,d.stress.failed()?coral:dim);
    }
}

void controls(const Atlas& a,UI& ui) {
    const auto& f=ui.f;
    const double w=f.w,h=f.h,t=f.top;
    const bool plane=bool(a.airframe);
    if (ui.painting) {
        box(NSMakeRect(14,h-66,w-28,52),13,panel,.97,.17);
        symbol(@"waveform.path.ecg",41,h-40,20,cyan);
        text(@"Flight lab",63,h-40,18,white,0,false,0,true);
        text(plane?@"AIRCRAFT":@"ROCKET",175,h-41,11,cyan,0,true,1,true);
        if (w>1030) text(@"Drag to rotate   ·   Scroll to zoom",300,h-41,12,dim);
        box(NSMakeRect(16,f.bottom,f.side,f.height),14,panel,.97,.2);
        box(NSMakeRect(f.right,f.bottom,f.side,f.height),14,panel,.97,.2);
        text(@"TEST CONDITIONS",32,t-22,11,cyan,0,true,.75,true);
        const auto y=NSMinY(f.track(2))-14;
        line(32,y+7,f.side,y+7,dim,.31);
        text(plane?@"CONTROL SURFACES":@"ENGINE VECTOR",32,y-10,11,amber,0,true,.75,true);
        if (!plane) {
            const double b=f.bottom;
            text(@"6° cone  ·  core engines",32,b+21,11,dim);
        }
        plot(a,f);
        box(NSMakeRect(14,14,w-28,52),13,panel,.97,.17);
        const bool overlap=plane?!clearance::check(*a.airframe).empty():!clearance::check(*a.blueprint).empty();
        text(overlap?@"Parts overlap":@"Static test",31,41,14,overlap?coral:mint,0,false,0,true);
        text(@"Sea level  ·  Rated thrust",154,41,12,white);
        const double q=solar::atmosphere::pressure(0,a.testSpeed);
        text([NSString stringWithFormat:@"q %.2f kPa",q*.001],w-31,41,13,cyan,1,true,0,true);
        if (w>980) text(@"Negative slope means a nose-up disturbance produces a correcting moment.",
                         w*.566,41,12,dim,.5);
        else text(@"Controls held fixed",w*.57,41,12,dim,.5);
    }
    ui.button(A::testDetail,NSMakeRect(w-398,h-56,125,32),
              a.testDetail?@"Overview   V":plane?@"Tail view   V":@"Engines   V",a.testDetail);
    ui.button(A::testReset,NSMakeRect(w-266,h-56,100,32),@"Reset   R");
    ui.button(A::testControls,NSMakeRect(w-159,h-56,131,32),@"Done   T",true);
    int i=0;
    for (const auto& row:rows(a)) ui.slider(row,i++);
    if (!plane) {
        const int count=int(a.blueprint->stages.size());
        ui.button(A::partStage,NSMakeRect(32,f.bottom+39,f.side-32,28),
                  [NSString stringWithFormat:@"Stage %d / %d    S",a.testStage+1,count],true);
    }
    if (!ui.painting && NSPointInRect(ui.location,f.graph())) ui.hit=A::testGraph;
}
} // namespace

NSString* member(const solar::Stress& stress) {
    using M=solar::Member;
    if (stress.group>=0)
        return [NSString stringWithFormat:@"%@ %d.%d",stress.member==M::fin?@"Fin":@"Mount",
                stress.group+1,stress.copy+1];
    switch (stress.member) {
        case M::wing: return stress.copy?@"Left wing":@"Right wing";
        case M::tail: return @"Tail";
        case M::stage: return @"Stage joint";
        case M::mount: return @"Mount";
        case M::engine: return @"Engine mount";
        case M::fin: return @"Fin";
        case M::airframe: return @"Airframe";
        default: return @"Unloaded";
    }
}

void stressGauge(const solar::Stress& stress,double x,double y,double width) {
    const auto color=stress.failed()?coral:stress.ratio>=.8?amber:mint;
    const auto value=std::min(1.,std::max(0.,stress.ratio));
    const double percent=stress.failed()?stress.ratio*100:std::min(99.,stress.ratio*100);
    const auto label=percent>999?@">999%":[NSString stringWithFormat:@"%.0f%%",percent];
    text(member(stress),x,y+18,width<145?11:13,white,0,false,0,true);
    text(label,x+width,y+18,12,color,1,true,0,true);
    box(NSMakeRect(x,y-3,width,6),3,0x26374a,1);
    if (value>0) box(NSMakeRect(x,y-3,width*value,6),3,color,1);
    line(x+.8*width,y-5,x+.8*width,y+5,amber,.8);
    line(x+width,y-5,x+width,y+5,coral,.9,1.5);
}

bool perform(Atlas& a,A action) {
    if (a.testingControls) {
        switch (action) {
            case A::testControls: case A::exitGround: case A::cancel: case A::buildCancel:
                a.testingControls=false;
                a.chase=a.pretestChase;
                // Recovery cancels a temporary draft to save its parked flight.
                return action!=A::buildCancel;
            case A::testReset:
                a.testDeflection={};
                a.testAlpha=0; a.testFill=1;
                a.testSpeed=a.airframe?75:150;
                break;
            case A::partStage:
                if (a.blueprint) a.testStage=(a.testStage+1)%int(a.blueprint->stages.size());
                camera(a);
                break;
            case A::testDetail:
                a.testDetail=!a.testDetail;
                camera(a);
                break;
            case A::fit: case A::resetView: camera(a); break;
            default: break;
        }
        return true;
    }
    if (action!=A::testControls) return false;
    if (a.layout) {
        if (a.layout->beforeDrag || a.layout->fromTray) return true;
        a.layout->ghost.reset();
        a.layout->tool=-1;
    }
    a.pretestChase=a.chase;
    a.testingControls=true;
    a.testDetail=false;
    a.testStage=a.blueprint?(a.layout?a.layout->previewStage:a.selectedStage):0;
    perform(a,A::testReset);
    if (a.layout && a.layout->emptyPreview) a.testFill=0;
    camera(a);
    return true;
}

void slide(Atlas& a,A action,double x,NSSize size) {
    if (!a.testingControls) return;
    Frame f(size);
    const auto track=action==A::testGraph?f.graph():f.track(0);
    const double t=std::clamp((x-NSMinX(track))/NSWidth(track),0.,1.);
    const auto list=rows(a);
    auto i=std::find_if(list.begin(),list.end(),[&](const auto& r){
        return r.action==(action==A::testGraph?A::testAlpha:action);
    });
    if (i==list.end()) return;
    const double raw=std::lerp(i->lo,i->hi,t);
    const double val=std::round(10*raw)*.1;
    auto& d=a.testDeflection;
    switch (i->action) {
        case A::testSpeed: a.testSpeed=std::round(raw); break;
        case A::testAlpha: a.testAlpha=val; break;
        case A::testFill: a.testFill=std::round(raw)*.01; break;
        case A::testElevator: d.elevator=val; break;
        case A::testAileron: d.aileron=val; break;
        case A::testRudder: d.rudder=val; break;
        case A::testFlap: d.flap=val; break;
        case A::testGimbalY: case A::testGimbalZ: {
            // Moving one axis consumes some of the circular travel budget.
            const double remaining=std::sqrt(std::max(0.,cone*cone-val*val));
            auto& other=action==A::testGimbalY?d.gimbalZ:d.gimbalY;
            other=std::clamp(other,-remaining,remaining);
            (action==A::testGimbalY?d.gimbalY:d.gimbalZ)=val;
            break;
        }
        default: break;
    }
}

void draw(const Atlas& a,NSSize size,A hovered) {
    UI ui{Frame(size),{},hovered,A::none,true};
    controls(a,ui);
}
A pick(const Atlas& a,NSPoint p,NSSize size) {
    UI ui{Frame(size),p};
    controls(a,ui);
    return ui.hit;
}
} // namespace viewer::lab
