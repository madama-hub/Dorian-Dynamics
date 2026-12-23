#include "builder.hpp"
#include "clearance.hpp"
#include "drawing.hpp"
#include "rocket.hpp"

namespace viewer::builder {
using namespace drawing;
namespace {
constexpr Color panel=0x091525, cell=0x142439, mint=0x73edc0, amber=0xffc878, danger=0xff927d;
constexpr double targetDv=10000; // design reference, not a launch constraint
constexpr int maxStages=4, maxParts=5;

Action item(Action first,int i) { return static_cast<Action>(int(first)+i); }
NSString* number(double n, NSString* format) { return [NSString stringWithFormat:format,n]; }
NSString* tonnes(double kg) { return number(kg/1000.,@"%.1f t"); }
bool ready(const solar::Rocket& r) { return r.valid() && r.twr()>1 && clearance::check(r).empty(); }
NSString* status(const solar::Rocket& r) {
    if (!r.valid()) return @"Check the stage configuration";
    if (!clearance::check(r).empty()) return @"Parts overlap";
    if (r.twr()<=1) return @"Too heavy for liftoff";
    if (r.deltaV()<targetDv) return @"Low ideal Δv";
    return @"Ready for the pad";
}

// One layout describes both drawing and hit testing. Stage zero is the
// booster, so the topmost visible row is the last stage in the vector.
struct Layout {
    double w,h,m,p,left,right,bottom,top,height,section,cardHeight,cardWidth,pitch,payload,mode;
    int count,selected;
    bool details;

    Layout(NSSize size,int n,int selection) : w(size.width),h(size.height),
        m(std::clamp(.016*w,12.,24.)),p(std::clamp(.325*w-m,232.,318.)),
        left(m),right(w-m-p),count(n),selected(selection) {
        height=std::min(h-2*m-116,700.);
        bottom=(h-height)/2+2;
        top=bottom+height;
        section=(height-44)/2;
        details=section>=193;
        cardHeight=(section-52-(details?24:0))/2;
        cardWidth=(p-27)/2;
        pitch=std::clamp(28+(height-350)*.11+(4-n)*4.,28.,62.);
        payload=top-42-count*pitch-21;
        mode=payload-std::clamp(height*.078,34.,50.);
    }

    double partTop(bool engine) const { return top-38-(engine?0:section); }
    NSRect card(bool engine,int k) const {
        return NSMakeRect(left+10+(k%2)*(cardWidth+7),partTop(engine)-37-cardHeight-(k/2)*(cardHeight+6),
                          cardWidth,cardHeight);
    }
    NSRect stage(int k) const {
        return NSMakeRect(right+10,top-42-(count-k)*pitch,p-20,pitch-4);
    }
    NSRect order(int k) const { return NSMakeRect(right+p-140+33*k,top-34,28,26); }
    NSRect countBtn(bool engine,bool plus) const {
        return NSMakeRect(left+p-(plus?39:102),partTop(engine)-29,28,26);
    }
    NSRect payloadBtn(bool plus) const {
        return NSMakeRect(right+p-(plus?39:158),payload-13,28,26);
    }
    NSRect module(int i) const {
        const double cell=std::min(94.,(right-left-p-22)/3.);
        return NSMakeRect(w*.5+(i-1.5)*cell+2,h-m-101,cell-4,38);
    }
    NSRect staging() const { return NSMakeRect(right+p-158,mode-14,147,28); }
    NSRect cancel() const { return NSMakeRect(w-m-265,m+7,93,36); }
    NSRect launch() const { return NSMakeRect(w-m-162,m+7,151,36); }
    NSRect open() const { return NSMakeRect(w-m-464,h-m-38,88,30); }
    NSRect save() const { return NSMakeRect(w-m-367,h-m-38,128,30); }
    NSRect baseline() const { return NSMakeRect(w-m-230,h-m-38,126,30); }
    NSRect fit() const { return NSMakeRect(w-m-95,h-m-38,84,30); }
};

struct Buttons {
    Action hovered;
    NSPoint location;
    bool painting;
    Action hit=Action::none;

    void operator()(Action action,NSRect rect,NSString* title,bool enabled=true,bool primary=false) {
        if (!painting) {
            if (enabled && NSPointInRect(location,rect)) hit=action;
            return;
        }
        const bool hot=enabled && hovered==action;
        const Color background=!enabled?0x101c2a:primary?(hot?0x99ffdc:mint):hot?0x284767:cell;
        const Color foreground=!enabled?0x566579:primary?sky:white;
        box(rect,7,background,1,enabled?.13:.04);
        text(title,NSMidX(rect),NSMidY(rect),rect.size.width<40?15:primary?14:12,foreground,.5,false,0,true);
    }
};

void buttons(const Atlas& a,const Layout& l,Buttons& b) {
    const auto& r=*a.blueprint;
    const auto& s=r.stages[l.selected];
    b(Action::open,l.open(),@"Open…  ⌘O");
    b(Action::save,l.save(),@"Save rocket…  ⌘S",r.valid());
    b(Action::defaultRocket,l.baseline(),@"Restore default");
    b(Action::fit,l.fit(),@"Fit    R");
    b(Action::moveStageUp,l.order(0),@"↑",l.selected<l.count-1);
    b(Action::moveStageDown,l.order(1),@"↓",l.selected>0);
    b(Action::removeStage,l.order(2),@"−",l.count>1);
    b(Action::addStage,l.order(3),@"+",l.count<maxStages);
    b(Action::lessEngines,l.countBtn(true,false),@"−",s.engines>1);
    b(Action::moreEngines,l.countBtn(true,true),@"+",s.engines<maxParts);
    b(Action::lessTanks,l.countBtn(false,false),@"−",s.tanks>1);
    b(Action::moreTanks,l.countBtn(false,true),@"+",s.tanks<maxParts);
    b(Action::lessPayload,l.payloadBtn(false),@"−",r.payload>500);
    b(Action::morePayload,l.payloadBtn(true),@"+",r.payload<10000);
    b(Action::autoStage,l.staging(),r.automatic?@"Automatic    A":@"Manual    A");
    b(Action::buildCancel,l.cancel(),@"Cancel");
    if (!clearance::check(r).empty()) b(Action::partConflict,l.launch(),@"Review overlaps",true,true);
    else b(Action::buildLaunch,l.launch(),@"Launchpad    ↵",ready(r),true);
}

void selection(NSRect r,bool selected,bool hot,Color accent) {
    box(r,8,hot?0x203950:cell,1,.10);
    if (!selected) return;
    box(r,8,accent,.09);
    auto border=[NSBezierPath bezierPathWithRoundedRect:r xRadius:8 yRadius:8];
    [ink(accent,.81) setStroke];
    border.lineWidth=1.3;
    [border stroke];
}

// Small sectional illustrations in catalogue tiles. The vehicle rendering
// underneath the editor uses the actual selected stack.
void partIcon(bool engine,int k,double x,double y,double scale,Color color) {
    auto g=context();
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,x,y);
    CGContextScaleCTM(g,scale,scale);
    if (engine) {
        const double rim=6+solar::engines[k].thrust/600000;
        const double exitY=10-solar::engines[k].exhaustSpeed/145;
        auto bell=[NSBezierPath bezierPath];
        [bell moveToPoint:{-4,2}];
        [bell lineToPoint:{4,2}];
        [bell curveToPoint:{rim,exitY} controlPoint1:{4,-2} controlPoint2:{rim,-7}];
        [bell lineToPoint:{-rim,exitY}];
        [bell curveToPoint:{-4,2} controlPoint1:{-rim,-7} controlPoint2:{-4,-2}];
        [bell closePath];
        [ink(color,.18) setFill];
        [bell fill];
        [ink(color,.90) setStroke];
        [bell stroke];
        box(NSMakeRect(-5,3,10,9),2,color,.68);
        line(-8,14,8,14,color,.95,2);
        for (double d:{-1.,1.}) {
            line(7*d,13,9*d,6,color,.65,1.3);
            dotAt(9*d,5,2.4,color,.86);
        }
        line(-rim+1,exitY+2,rim-1,exitY+2,color,.87);
    } else {
        const double half=7+solar::tanks[k].height*.78;
        const auto shape=NSMakeRect(-9,-half,18,2*half);
        box(shape,5,color,.23);
        auto outline=[NSBezierPath bezierPathWithRoundedRect:shape xRadius:5 yRadius:5];
        [ink(color,.9) setStroke];
        [outline stroke];
        for (double d:{-1.,1.}) line(-9,d*(half-4),9,d*(half-4),color,.84,1.6);
        line(-5,-half+5,-5,half-5,white,.6,1.2);
        box(NSMakeRect(-5,half,10,2),1,color,.85);
    }
    CGContextRestoreGState(g);
}

void catalog(const Atlas& a,const Layout& l,Action hovered) {
    const auto& s=a.blueprint->stages[l.selected];
    box(NSMakeRect(l.left,l.bottom,l.p,l.height),14,panel,.96,.16);
    text(@"PARTS",l.left+15,l.top-20,11,dim,0,true,1.1,true);
    text([NSString stringWithFormat:@"STAGE %02d",l.selected+1],l.left+l.p-15,l.top-20,11,mint,1,true,.8,true);
    for (bool engine:{true,false}) {
        const double top=l.partTop(engine);
        line(l.left+14,top+2,l.left+l.p-14,top+2,dim,.18);
        text(engine?@"Engines":@"Fuel tanks",l.left+15,top-16,14,white,0,false,0,true);
        text([NSString stringWithFormat:@"%d",engine?s.engines:s.tanks],l.left+l.p-56,top-16,14,white,.5,true,0,true);
        const int chosen=engine?s.engine:s.tank;
        const Color accent=engine?cyan:amber;
        for (int k=0;k<4;++k) {
            const auto card=l.card(engine,k);
            const auto action=item(engine?Action::engine1:Action::tank1,k);
            const bool active=k==chosen, tall=l.cardHeight>91;
            selection(card,active,hovered==action,accent);
            const auto x=NSMinX(card), y=NSMidY(card);
            NSString* name=[NSString stringWithUTF8String:engine?solar::engines[k].name:solar::tanks[k].name];
            NSString* spec=engine?number(solar::engines[k].thrust/1000,@"%.0f kN"):
                                  number(solar::tanks[k].capacity/1000,@"%.0f t fuel");
            const double label=tall?NSMidX(card):x+38;
            partIcon(engine,k,tall?NSMidX(card):x+19,tall?y+18:y,tall?1.22:.97,active?accent:dim);
            text(name,label,y+(tall?-13:9),13,active?accent:white,tall?.5:0,false,0,true);
            text(spec,label,y+(tall?-31:-9),11,active?white:dim,tall?.5:0,true);
            if (active) dotAt(NSMaxX(card)-9,NSMaxY(card)-9,2.6,accent,1);
        }
        if (l.details) {
            const auto& e=solar::engines[s.engine];
            const auto& t=solar::tanks[s.tank];
            NSString* summary=engine?[NSString stringWithFormat:@"Exhaust %.0f m/s    ·    %@ each",e.exhaustSpeed,tonnes(e.mass)]:
                                      [NSString stringWithFormat:@"%.1f m    ·    %@ dry per tank",t.height,tonnes(t.dryMass)];
            text(summary,l.left+l.p*.5,top-l.section+17,11,dim,.5);
        }
    }
}

void vehicle(const Atlas& a,const Layout& l,Action hovered) {
    const auto& r=*a.blueprint;
    const auto x=l.right, end=x+l.p;
    box(NSMakeRect(x,l.bottom,l.p,l.height),14,panel,.96,.16);
    text(@"STAGES",x+15,l.top-21,11,dim,0,true,1.1,true);
    for (int k=0;k<l.count;++k) {
        const auto& part=r.stages[k];
        const auto row=l.stage(k);
        const bool active=k==l.selected;
        selection(row,active,hovered==item(Action::stage1,k),mint);
        const auto y=NSMidY(row);
        const bool tall=row.size.height>=39;
        text([NSString stringWithFormat:@"%02d",k+1],x+28,y,12,active?mint:dim,.5,true,0,true);
        text([NSString stringWithFormat:@"%d× %s",part.engines,solar::engines[part.engine].name],
             x+47,y+(tall?8:0),12,white,0,false,0,true);
        if (tall) text([NSString stringWithFormat:@"%d× %s",part.tanks,solar::tanks[part.tank].name],
                       x+47,y-8,11,dim);
        text(number(r.stageDeltaV(k),@"%.0f m/s"),end-20,y,11.5,active?mint:dim,1,true,0,true);
    }
    text(@"Payload",x+15,l.payload,12,white,0,false,0,true);
    text(number(r.payload,@"%.0f kg"),end-85,l.payload,12,white,.5,true,0,true);
    text(@"Staging",x+15,l.mode,12,white,0,false,0,true);

    const double divider=l.mode-22, space=divider-l.bottom;
    line(x+15,divider,end-15,divider,dim,.2);
    const bool title=space>=146, bar=space>=217, selectedInfo=space>=286;
    if (title) text(@"VEHICLE",x+15,divider-19,11,dim,0,true,1,true);
    const double metricY=divider-(title?43:16);
    const double large=l.p>266?21:17;
    text(@"SEA LEVEL Δv",x+15,metricY,10,dim,0,true,.6,true);
    text(@"LIFTOFF TWR",x+l.p*.54,metricY,10,dim,0,true,.6,true);
    text(number(r.deltaV(),@"%.0f m/s"),x+15,metricY-23,large,r.deltaV()<targetDv?amber:mint,0,true,0,true);
    text(number(r.twr(),@"%.2f"),x+l.p*.54,metricY-23,large,r.twr()>1?white:danger,0,true,0,true);
    if (bar) {
        // Fractions of the ideal total, in firing order from left to right.
        double start=x+15;
        for (int k=0;k<l.count;++k) {
            const double length=(l.p-30)*r.stageDeltaV(k)/r.deltaV();
            box(NSMakeRect(start,metricY-49,std::max(1.,length-2),5),2,k==l.selected?mint:cyan,
                k==l.selected?1:.4);
            start+=length;
        }
    }
    const double summaryH=selectedInfo?std::min(space*.36,134.):0;
    const double high=metricY-(bar?69:46), low=l.bottom+16+summaryH;
    const int rowCount=space>=185?4:space>=154?3:2;
    auto stat=[&](int i,NSString* key,NSString* value) {
        const double y=high-(high-low)*i/(rowCount-1);
        text(key,x+15,y,12,dim);
        text(value,end-15,y,12,white,1,true);
    };
    stat(0,@"Wet mass",tonnes(r.mass()));
    stat(1,@"Dry incl. payload",tonnes(r.mass()-r.fuel()));
    if (rowCount>=3) stat(2,@"Propellant",tonnes(r.fuel()));
    if (rowCount>=4) stat(3,@"Height",number(r.height(),@"%.1f m"));
    if (selectedInfo) {
        const double y=l.bottom+summaryH;
        box(NSMakeRect(x+10,l.bottom+10,l.p-20,summaryH-10),9,0x132c35,.86,.10);
        text([NSString stringWithFormat:@"STAGE %02d",l.selected+1],x+22,y-18,11,mint,0,true,.8,true);
        text(l.selected==0?@"Booster":l.selected==l.count-1?@"Upper stage":@"Core stage",end-22,y-18,11,mint,1);
        const int rows=summaryH>=118?4:2;
        auto detail=[&](int i,NSString* key,NSString* value) {
            const double lineY=y-44-(summaryH-70)*i/(rows-1);
            text(key,x+22,lineY,12,dim);
            text(value,end-22,lineY,12,white,1,true);
        };
        detail(0,@"Thrust · SL",number(r.stageThrust(l.selected)/1000,@"%.0f kN"));
        detail(1,@"Dry mass",tonnes(r.stageDryMass(l.selected)));
        if (rows==4) {
            detail(2,@"Propellant",tonnes(r.stageCapacity(l.selected)));
            detail(3,@"Isp · SL / vac",[NSString stringWithFormat:@"%.0f / %.0f s",
                   r.stageExhaustSpeed(l.selected)/9.80665,r.stageExhaustSpeed(l.selected,0)/9.80665]);
        }
    }
}

bool replacesFlight(const Atlas& a) {
    return a.orbital || (a.entry && !a.entry->done()) ||
        (a.ascent && !a.ascent->done() && a.ascent->phase!=solar::Ascent::Phase::ready);
}

void bars(const Atlas& a,const Layout& l) {
    const auto& r=*a.blueprint;
    const auto x=l.left, w=l.w, y=l.h-l.m-23;
    box(NSMakeRect(x,y-23,w-2*x,46),13,panel,.97,.15);
    text(@"PERIHELION",x+17,y,11,cyan,0,true,1.5,true);
    line(x+118,y-10,x+118,y+10,dim,.35);
    text(@"Rocket hangar",x+135,y,18,white,0,false,0,true);
    const auto gap=NSMinX(l.open())-(x+300);
    if (gap>222) text(@"Drag to rotate    ·    Scroll to zoom",x+300+gap*.5,y,12,dim,.5);
    const bool ok=ready(r), low=r.deltaV()<targetDv;
    const auto color=!ok?danger:low?amber:mint;
    const double footer=l.m+25;
    box(NSMakeRect(x,l.m,w-2*x,50),13,panel,.97,.15);
    dotAt(x+22,footer,9,color,.14);
    dotAt(x+22,footer,4.4,color,1);
    text(status(r),x+41,footer+9,13,color,0,false,0,true);
    NSString* tip=!clearance::check(r).empty()?@"Move the highlighted parts before going to the pad.":
        !ok?@"Add thrust or remove mass until liftoff TWR exceeds 1.":
        low?@"Aim for 10 km/s to leave room for gravity and drag losses.":
        r.automatic?@"Stages separate automatically when their fuel runs out.":
                    @"Press J in flight to separate the active stage.";
    if (ok && replacesFlight(a))
        text(@"Launchpad replaces the current flight. Cancel returns to it.",x+41,footer-10,11,amber);
    else text(tip,x+41,footer-10,11,dim);
}
} // namespace

void begin(Atlas& a) {
    a.blueprint=a.design;
    a.selectedStage=0;
}

void perform(Atlas& a,Action action) {
    if (!a.blueprint) return;
    auto& r=*a.blueprint;
    if (action>=Action::crewModule && action<=Action::cargoModule) {
        r.module=int(action)-int(Action::crewModule);
        return;
    }
    const int n=int(r.stages.size());
    auto& i=a.selectedStage;
    if (action>=Action::stage1 && action<=Action::stage4) {
        const int k=int(action)-int(Action::stage1);
        if (k<n) i=k;
        return;
    }
    auto& s=r.stages[i];
    if (action>=Action::engine1 && action<=Action::engine8) {
        const int k=int(action)-int(Action::engine1);
        if (k<int(solar::engines.size())) s.engine=k;
        return;
    }
    if (action>=Action::tank1 && action<=Action::tank8) {
        const int k=int(action)-int(Action::tank1);
        if (k<int(solar::tanks.size())) s.tank=k;
        return;
    }
    switch (action) {
        case Action::buildLaunch:
            if (ready(r)) {
                a.design=r;
                a.blueprint.reset();
                a.entry.reset();
                a.orbital.reset();
                a.resetInstruments();
                a.ascent.emplace(a.design);
            }
            return;
        case Action::buildCancel: case Action::cancel:
            a.blueprint.reset();
            return;
        case Action::defaultRocket:
            r=solar::Rocket{};
            i=0;
            return;
        case Action::autoStage: r.automatic=!r.automatic; return;
        case Action::morePayload: r.payload=std::min(10000.,r.payload+500); return;
        case Action::lessPayload: r.payload=std::max(500.,r.payload-500); return;
        case Action::moreEngines: s.engines=std::min(maxParts,s.engines+1); return;
        case Action::lessEngines: s.engines=std::max(1,s.engines-1); return;
        case Action::moreTanks: s.tanks=std::min(maxParts,s.tanks+1); return;
        case Action::lessTanks: s.tanks=std::max(1,s.tanks-1); return;
        case Action::moveStageUp:
        case Action::moveStageDown:
        {
            const int j=i+(action==Action::moveStageUp?1:-1);
            if (j>=0 && j<n) {
                for (auto& part:r.parts)
                    if (part.stage==i || part.stage==j) part.stage=i+j-part.stage;
                std::swap(s,r.stages[j]);
                i=j;
            }
            return;
        }
        case Action::addStage:
            if (n<maxStages) {
                r.stages.insert(r.stages.begin()+i+1,solar::Stage{});
                for (auto& part:r.parts) if (part.stage>i) ++part.stage;
                ++i;
            }
            return;
        case Action::removeStage:
            if (n>1) {
                r.stages.erase(r.stages.begin()+i);
                std::erase_if(r.parts,[i](const auto& p){return p.stage==i;});
                for (auto& part:r.parts) if (part.stage>i) --part.stage;
                i=std::min(i,n-2);
            }
            return;
        default: return;
    }
}

Action pick(const Atlas& a,NSPoint p,NSSize size) {
    const Layout l(size,int(a.blueprint->stages.size()),a.selectedStage);
    Buttons controls{Action::none,p,false};
    buttons(a,l,controls);
    if (controls.hit!=Action::none) return controls.hit;
    for(int k=0;k<3;++k) if (NSPointInRect(p,l.module(k))) return item(Action::crewModule,k);
    for (int k=0;k<l.count;++k)
        if (NSPointInRect(p,l.stage(k))) return item(Action::stage1,k);
    for (int k=0;k<4;++k) {
        if (NSPointInRect(p,l.card(true,k))) return item(Action::engine1,k);
        if (NSPointInRect(p,l.card(false,k))) return item(Action::tank1,k);
    }
    return Action::none;
}

void draw(const Atlas& a,NSSize size,Action hovered) {
    const Layout l(size,int(a.blueprint->stages.size()),a.selectedStage);
    bars(a,l);
    catalog(a,l,hovered);
    vehicle(a,l,hovered);
    for(int i=0;i<3;i++) {
        const auto rect=l.module(i);
        const auto& module=solar::modules[i];
        const bool selected=i==a.blueprint->module;
        const double x=NSMidX(rect),y=NSMidY(rect);
        box(rect,7,selected?0x13433e:hovered==item(Action::crewModule,i)?0x355578:panel,.98,.25);
        text([NSString stringWithUTF8String:module.name],x,y+7,12,selected?mint:white,.5,false,0,true);
        text(i?number(module.addedMass,@"+%.0f kg"):@"Standard",x,y-8,10,selected?mint:dim,.5,true);
    }
    Buttons controls{hovered,{},true};
    buttons(a,l,controls);
}

NSString* description(const Atlas& a) {
    const auto& r=*a.blueprint;
    const auto& s=r.stages[a.selectedStage];
    return [NSString stringWithFormat:@"Stage %d of %d, %d %s engines, %d %s tanks, payload %.0f kg, %@ staging, mass %.0f kg, liftoff TWR %.2f, ideal delta-v %.0f m/s, %@.%@",
        a.selectedStage+1,int(r.stages.size()),s.engines,solar::engines[s.engine].name,s.tanks,
        solar::tanks[s.tank].name,r.payload,r.automatic?@"automatic":@"manual",r.mass(),r.twr(),r.deltaV(),status(r),
        ready(r) && replacesFlight(a)?@" Launchpad replaces the current flight. Cancel returns to it.":@""];
}
} // namespace viewer::builder
