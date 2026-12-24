#include "lab.hpp"
#include "hud.hpp"
#include "atmosphere.hpp"
#include "clearance.hpp"
#include "stability.hpp"

#include <numbers>

namespace viewer::lab {
using namespace drawing;
namespace {
using hud::panel, hud::mint, hud::muted;
constexpr Color amber=hud::gold, coral=hud::danger;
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
        {A::testAlpha,a.testDynamics?@"Reference α":@"Angle of attack",-alphaLimit,alphaLimit,a.testAlpha,@"°"},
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
    NSRect history() const {
        const double lower=bottom+160+(height>462?42:0);
        return NSMakeRect(right+16,lower,side-32,top-101-lower);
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

// The renderer, graph and readouts share the same bench. Camera motion
// and cursor scrubbing do not invalidate either simulation. Moving only
// the attack angle retains the full fixed-control sweep.
constexpr int sweepSteps=60;
struct Bench {
    std::optional<solar::Aircraft> plane;
    std::optional<solar::Rocket> rocket;
    int stage=-1;
    double fill=0,speed=0,alpha=0;
    solar::Deflection command{};
    std::optional<std::array<double,sweepSteps+1>> sweep;
    std::optional<solar::Stability> selected;
    std::optional<solar::PitchComparison> response;
};

Bench& bench(const Atlas& a) {
    static thread_local Bench c;
    if (c.stage!=a.testStage || c.plane!=a.airframe || c.rocket!=a.blueprint ||
        c.fill!=a.testFill || c.speed!=a.testSpeed || c.command!=a.testDeflection) {
        c={a.airframe,a.blueprint,a.testStage,a.testFill,a.testSpeed,a.testAlpha,a.testDeflection,
           {},{},{}};
    } else if (c.alpha!=a.testAlpha) {
        c.alpha=a.testAlpha;
        c.selected.reset();
        c.response.reset();
    }
    return c;
}

const solar::PitchComparison& history(const Atlas& a) {
    auto& result=bench(a).response;
    if (!result) {
        const auto rig=a.airframe?solar::pitchRig(*a.airframe,a.testFill,a.testSpeed,a.testDeflection):
            solar::pitchRig(*a.blueprint,a.testStage,a.testFill,a.testSpeed,a.testDeflection);
        result=solar::disturb(rig,a.testAlpha);
    }
    return *result;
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
        const bool done=action==A::testControls;
        const auto color=hud::control(r,{.hot=hovered==action,.selected=chosen,.primary=done});
        text(title,NSMidX(r),NSMidY(r),done?14:13,color,.5,false,0,true);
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

    }
};

void plot(const Atlas& a,const Frame& f) {
    auto& cached=bench(a);
    if (!cached.selected) cached.selected=sample(a,a.testAlpha);
    const auto& d=*cached.selected;
    const auto r=f.graph();
    const double x=f.right+16,end=f.w-32,t=f.top;
    const bool neutral=std::abs(d.slope)<1.e-6;
    const auto color=neutral?amber:d.slope<0?mint:coral;
    text(@"Pitch stability",x,t-22,14,white,0,false,0,true);
    text(a.testSpeed==0?@"No airflow":neutral?@"Neutral":d.slope<0?@"Restoring":@"Destabilizing",
         x,t-49,19,color,0,false,0,true);
    text([NSString stringWithFormat:@"%+.3g kN·m/° at 0°",d.slope*rad*.001],x,t-73,12,white,0,true);
    line(x,t-89,end,t-89,dim,.31);
    text(@"Pitch moment",x,t-108,12,white,0,false,0,true);

    // Re-evaluate the same fixed-control model across the sweep. The
    // selected point is computed separately, including stall nonlinearities.
    constexpr int n=sweepSteps;
    if (!cached.sweep) {
        auto& table=cached.sweep.emplace();
        for (int i=0;i<=n;++i) table[i]=sample(a,alphaLimit*(2.*i/n-1)).moment;
    }
    const auto& torque=*cached.sweep;
    double limit=std::max(1.,std::abs(d.moment));
    for (double value:torque) limit=std::max(limit,std::abs(value));
    limit*=1.1;
    const double scale=limit>=1.e6?1.e6:limit>=1.e3?1.e3:1.;
    NSString* units=scale==1.e6?@"MN·m":scale==1.e3?@"kN·m":@"N·m";
    text(units,end,t-108,11,dim,1,true);
    auto y=[&](double m){return NSMidY(r)+.5*NSHeight(r)*m/limit;};
    auto u=[&](double alpha){return NSMidX(r)+.5*NSWidth(r)*alpha/alphaLimit;};
    box(r,8,0x040e1c,.6);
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
    text(@"Structural load",x,b+71,14,white,0,false,0,true);
    stressGauge(d.stress,x,b+29,end-x);
    if (f.height>442) {
        text(d.stress.failed()?@"Exceeds the design limit":@"100% marks the failure limit",
             x,b+106,11,d.stress.failed()?coral:dim);
    }
}

const solar::PitchPoint& cursor(const solar::PitchTrace& trace,double time) {
    auto i=std::lower_bound(trace.points.begin(),trace.points.end(),time,
        [](const auto& p,double value){return p.time<value;});
    if (i==trace.points.end()) return trace.points.back();
    if (i!=trace.points.begin() && time-std::prev(i)->time<i->time-time) --i;
    return *i;
}

void response(const Atlas& a,const Frame& f) {
    using Trace=solar::PitchTrace;
    using Stop=Trace::Stop;
    const auto& test=history(a);
    const auto r=f.history();
    const double x=NSMinX(r),end=NSMaxX(r),t=f.top,b=f.bottom;
    auto time=[&](double seconds){return x+NSWidth(r)*seconds/test.seconds;};
    double extent=4;
    for (const auto* trace:{&test.fixed,&test.sas})
        for (const auto& p:trace->points) extent=std::max(extent,std::ceil(std::abs(p.offset)*1.1));
    auto y=[&](double deg){return NSMidY(r)+.5*NSHeight(r)*deg/extent;};
    text(@"Pitch release",x,t-22,14,white,0,false,0,true);
    text(@"+3°",end,t-22,13,white,1,true,0,true);
    box(r,8,0x040e1c,.6);
    const auto band=std::max(1.,y(.15)-y(0));
    box(NSMakeRect(x,y(0)-band,NSWidth(r),2*band),1,mint,.12);
    for (int i=1;i<=3;++i) {
        line(time(2*i),NSMinY(r),time(2*i),NSMaxY(r),dim,.21);
        line(x,y((i-2)*.5*extent),end,y((i-2)*.5*extent),dim,i==2?.59:.16);
    }
    text([NSString stringWithFormat:@"Δα ±%.0f°",extent],x,t-88,11,dim,0,true);
    if (NSWidth(r)>211 && a.testTime<=test.sas.points.back().time)
        text([NSString stringWithFormat:@"α %+.2f°",incidence(a)],NSMidX(r),t-88,11,mint,.5,true);
    text([NSString stringWithFormat:@"%.2f s",a.testTime],end,t-88,11,white,1,true);
    line(time(a.testTime),NSMinY(r),time(a.testTime),NSMaxY(r),white,.55);
    text(@"0 s",x,NSMinY(r)-13,10,dim,0,true);
    text(@"Time",NSMidX(r),NSMinY(r)-13,10,dim,.5);
    text(@"8 s",end,NSMinY(r)-13,10,dim,1,true);

    auto curve=[&](const Trace& trace,NSString* title,double row,Color color) {
        const auto& selected=cursor(trace,a.testTime);
        const auto& last=trace.points.back();
        const bool ended=trace.stop!=Stop::complete;
        const bool beyond=ended && a.testTime>last.time;
        line(x,row,x+15,row,color,1,2.4);
        text(title,x+22,row,12,white,0,false,0,true);
        text(beyond?@"Stopped":[NSString stringWithFormat:@"%+.2f°",selected.offset],
             end,row,12,beyond?coral:color,1,true);
        NSBezierPath* path=[NSBezierPath bezierPath];
        [path moveToPoint:NSMakePoint(x,y(trace.points.front().offset))];
        for (const auto& point:trace.points)
            [path lineToPoint:NSMakePoint(time(point.time),y(point.offset))];
        [ink(color) setStroke];
        path.lineWidth=2;
        [path stroke];
        if (!beyond) {
            dotAt(time(selected.time),y(selected.offset),5,panel,1);
            dotAt(time(selected.time),y(selected.offset),3.7,color,1);
        }
        if (ended) dotAt(time(last.time),y(last.offset),4,coral,1);
    };
    curve(test.fixed,@"Fixed",t-46,amber);
    curve(test.sas,@"SAS",t-66,mint);
    auto item=[&](double y,NSString* title,NSString* value,Color color) {
        text(title,x,y,12,white);
        text(value,end,y,11.5,color,1,true);
    };
    auto settle=[&](double y,NSString* title,const Trace& trace,Color color) {
        if (trace.stop==Stop::complete) {
            item(y,title,trace.settled?[NSString stringWithFormat:@"%.2f s",*trace.settled]:@"> 8 s",color);
        } else {
            NSString* label=trace.stop==Stop::overload?(color==mint?@"SAS overload":@"Fixed overload"):
                trace.stop==Stop::angle?@"30° limit":@"Rate limit";
            item(y,label,[NSString stringWithFormat:@"%.2f s",trace.points.back().time],coral);
        }
    };
    const double origin=NSMinY(r)-39;
    settle(origin,@"Fixed settles",test.fixed,amber);
    settle(origin-21,@"SAS settles",test.sas,mint);
    item(origin-42,@"Fixed damping",test.damping?[NSString stringWithFormat:@"ζ %.2f",*test.damping]:@"—",white);
    line(x,origin-56,end,origin-56,dim,.32);
    const auto& point=cursor(test.sas,a.testTime);
    if (a.testTime>test.sas.points.back().time) {
        const auto& last=test.sas.points.back();
        text(@"SAS trial ended",x,b+44,12,coral,0,false,0,true);
        text(last.stress.failed()?member(last.stress):@"Outside test range",x,b+21,12,white);
    } else {
        item(origin-75,@"SAS rate",[NSString stringWithFormat:@"%+.1f°/s",point.rate],mint);
        if (f.height>462) {
            item(origin-96,@"Net torque",[NSString stringWithFormat:@"%+.2g kN·m",point.moment*.001],white);
            item(origin-117,@"Command",[NSString stringWithFormat:@"%+.2f°",point.command],dim);
        }
        item(b+23,a.airframe?@"Elevator":@"Gimbal Y",[NSString stringWithFormat:@"%+.2f°",point.actual],mint);
    }
}

void controls(const Atlas& a,UI& ui) {
    const auto& f=ui.f;
    const double w=f.w,h=f.h,t=f.top;
    const bool plane=bool(a.airframe);
    if (ui.painting) {
        hud::surface(NSMakeRect(14,h-62,156,44),22);
        symbol(@"waveform.path.ecg",41,h-40,19,mint);
        text(@"Flight lab",63,h-40,17,white,0,false,0,true);
        hud::surface(NSMakeRect(w-525,h-62,511,44),22);
        hud::surface(NSMakeRect(16,f.bottom,f.side,f.height));
        hud::surface(NSMakeRect(f.right,f.bottom,f.side,f.height));
        text(@"Test conditions",32,t-22,14,white,0,false,0,true);
        const auto y=NSMinY(f.track(2))-14;
        line(32,y+7,f.side,y+7,dim,.31);
        text(plane?@"Control surfaces":@"Engine vector",32,y-10,14,white,0,false,0,true);
        if (!plane) {
            const double b=f.bottom;
            text(@"6° cone  ·  core engines",32,b+21,11,dim);
        }
        if (a.testDynamics) response(a,f);
        else plot(a,f);
        const bool overlap=plane?!clearance::check(*a.airframe).empty():!clearance::check(*a.blueprint).empty();
        hud::surface(NSMakeRect(14,19,307,44),22);
        dotAt(33,41,4,overlap?coral:mint,1);
        text(overlap?@"Parts overlap":a.testDynamics?@"Pitch rig":@"Static test",46,41,13,overlap?coral:white,0,false,0,true);
        text(@"Sea level · Rated thrust",154,41,12,muted);
        const double q=solar::atmosphere::pressure(0,a.testSpeed);
        hud::surface(NSMakeRect(w-182,19,168,44),22);
        text([NSString stringWithFormat:@"q %.2f kPa",q*.001],w-98,41,13,cyan,.5,true,0,true);
        // Keep the experiment's assumptions nearby, with a longer explanation
        // when there is room and the pointer is over the plot.
        const bool detail=ui.hovered==A::testGraph && w>=1060;
        NSString* note=a.testDynamics?
            (detail?@"Both runs start trimmed. Green marks ±0.15°.":@"Fixed flow · Trimmed at release"):
            (detail?@"A negative slope at 0° gives a restoring moment.":@"Controls held fixed");
        const double length=detail?359:218,center=(w+139)*.5;
        hud::surface(NSMakeRect(center-length*.5,19,length,44),22);
        text(note,center,41,12,muted,.5);
    }
    ui.button(A::testDynamics,NSMakeRect(w-518,h-56,113,32),
              a.testDynamics?@"Static test":@"Dynamics");
    ui.button(A::testDetail,NSMakeRect(w-398,h-56,125,32),
              a.testDetail?@"Overview":plane?@"Tail view":@"Engines");
    ui.button(A::testReset,NSMakeRect(w-266,h-56,100,32),@"Reset");
    ui.button(A::testControls,NSMakeRect(w-159,h-56,131,32),@"Done",true);
    int i=0;
    for (const auto& row:rows(a)) ui.slider(row,i++);
    if (!plane) {
        const int count=int(a.blueprint->stages.size());
        ui.button(A::partStage,NSMakeRect(32,f.bottom+39,f.side-32,28),
                  [NSString stringWithFormat:@"Stage %d / %d",a.testStage+1,count],true);
    }
    if (!ui.painting && NSPointInRect(ui.location,a.testDynamics?f.history():f.graph())) ui.hit=A::testGraph;
}
} // namespace

solar::Deflection preview(const Atlas& a) {
    auto u=a.testDeflection;
    if (a.testingControls && a.testDynamics && a.assembling())
        (a.airframe?u.elevator:u.gimbalY)=cursor(history(a).sas,a.testTime).actual;
    return u;
}

double incidence(const Atlas& a) {
    if (a.testingControls && a.testDynamics && a.assembling())
        return a.testAlpha+cursor(history(a).sas,a.testTime).offset;
    return a.testAlpha;
}

NSString* member(const solar::Stress& stress) {
    using M=solar::Member;
    if (stress.group>=0)
        return [NSString stringWithFormat:@"%@ %d.%d",stress.member==M::fin?@"Fin":@"Mount",
                stress.group+1,stress.copy+1];
    switch (stress.member) {
        case M::wing: return stress.copy?@"Left wing":@"Right wing";
        case M::tail: return @"Tail";
        case M::stage: return @"Stage drag";
        case M::mount: return @"Mount";
        case M::engine: return @"Engine mount";
        case M::fin: return @"Fin";
        case M::airframe: return @"Airframe";
        default: return @"Unloaded";
    }
}

void stressGauge(const solar::Stress& stress,double x,double y,double width,bool interstage) {
    const auto color=stress.failed()?coral:stress.ratio>=.8?amber:mint;
    const auto value=std::min(1.,std::max(0.,stress.ratio));
    const double percent=stress.failed()?stress.ratio*100:std::min(99.,stress.ratio*100);
    const auto label=percent>999?@">999%":[NSString stringWithFormat:@"%.0f%%",percent];
    text(interstage?@"Stage joint":member(stress),x,y+18,width<145?11:13,white,0,false,0,true);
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
            case A::testDynamics:
                a.testDynamics=!a.testDynamics;
                break;
            case A::testReset:
                a.testTime=1;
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
    a.testDynamics=false;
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
    if (a.testDynamics && action==A::testGraph) {
        const auto r=f.history();
        const double fraction=std::clamp((x-NSMinX(r))/NSWidth(r),0.,1.);
        a.testTime=std::round(120*solar::PitchComparison::seconds*fraction)/120;
        return;
    }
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
