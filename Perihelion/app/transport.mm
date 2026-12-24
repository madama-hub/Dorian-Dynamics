#include "display.hpp"
#include "drawing.hpp"

#include <algorithm>

namespace viewer::history {
namespace {
using namespace drawing;
constexpr Color panel=0x101822,mint=0x89f2ca,amber=0xffd183,muted=0xb6c4d1;

struct Rail {
    double width,left,length;
    explicit Rail(double w):width(std::min(634.,w-114.)),left((w-width)*.5),length(width-44.) {}
    double x() const { return left+22; }
};

NSString* clockText(Tick at) {
    const unsigned long long ms=at/(second/1000);
    return [NSString stringWithFormat:@"%02llu:%02llu.%03llu",ms/60000,ms/1000%60,ms%1000];
}

bool running(const Atlas& a) {
    if (a.tape.play) return true;
    if (a.tape.now<a.tape.end) return false;
    if (a.plane) return !a.plane->paused && !a.plane->done() &&
        a.plane->phase!=solar::PlaneFlight::Phase::ready;
    if (a.ascent) return !a.ascent->paused && (!a.ascent->done() || a.debrisRunning()) &&
        a.ascent->phase!=solar::Ascent::Phase::ready;
    if (a.entry) return !a.entry->paused && !a.entry->done() &&
        a.entry->phase!=solar::EntryFlight::Phase::ready;
    if (a.orbital) return !a.orbital->paused;
    return a.ground && !a.ground->paused && a.ground->phase==solar::Ground::Phase::flying;
}

// Share the bounds used by the controls and their hit targets. Only the
// underlying recording code can change simulation or playback state.
Action layout(const Atlas& a,double w,double h,const NSPoint* mouse) {
    if (!a.flyingView() || (a.cinematic && !a.flightMap)) return Action::none;
    const auto& t=a.tape;
    const bool past=t.now<t.end,rewinding=t.play<0;
    const Color accent=rewinding?amber:mint;
    const bool range=a.ground && !a.mission() && !a.plane;
    const bool narrow=(range && w<864) || (a.flightMap && w<848);
    const auto x=a.flightMap?w-421-(narrow?38:102):range?w-459-(narrow?38:102):w*.5+86;
    const auto y=h-(a.flightMap?57:range?47:39);
    const NSRect toggle=NSMakeRect(x,y-18,narrow?38:102,36);
    if (mouse) {
        if (NSPointInRect(*mouse,toggle)) return Action::flightHistory;
    } else {
        box(toggle,18,t.visible?0x254655:panel,.94,.18);
        symbol(t.visible?@"xmark":@"clock.arrow.circlepath",x+(narrow?19:21),y,16,
               past || t.visible?accent:white);
        if (!narrow)
            text(rewinding?@"Rewind":t.play>0?@"Replay":past?@"Review":@"History",
                 x+63,y,12,past?accent:white,.5,false,0,true);
    }
    if (!t.visible) return Action::none;

    const Rail rail(w);
    const double bottom=y-117,cy=bottom+65,bar=bottom+22;
    const double right=rail.left+rail.width;
    const double u=t.end?std::clamp(double(t.now)/t.end,0.,1.):0.;
    const auto slider=NSMakeRect(rail.x()-10,bar-15,rail.length+20,31);
    const auto branch=NSMakeRect(right-131,cy-16,116,32);
    const Action keys[]{Action::start,Action::rewind,Action::play,Action::latest};
    NSString* symbols[]={@"backward.end.fill",@"backward.fill",running(a)?@"pause.fill":@"play.fill",
                         @"forward.end.fill"};
    if (!mouse) box(NSMakeRect(rail.left,bottom,rail.width,91),19,panel,.965,.22);
    for (int i=0;i<4;++i) {
        const auto button=NSMakeRect(rail.left+12+i*37,cy-17,35,34);
        if (mouse) {
            if (NSPointInRect(*mouse,button)) return keys[i];
        } else {
            const bool active=(i==1 && rewinding) || (i==2 && t.play>0);
            if (active) box(button,15,accent,.16);
            symbol(symbols[i],NSMidX(button),cy,15,active?accent:white);
        }
    }
    if (mouse) {
        if (NSPointInRect(*mouse,slider)) return Action::scrub;
        if (past && NSPointInRect(*mouse,branch)) return Action::takeControl;
        return Action::none;
    }
    const double center=w*.5+11;
    text(clockText(t.now),center-8,cy,13,accent,1,true,0,true);
    text(@"/",center,cy,12,dim,.5);
    text(clockText(t.end),center+9,cy,13,muted,0,true);
    if (past) {
        box(branch,16,mint,1);
        text(@"Take control",NSMidX(branch),cy,12,panel,.5,false,0,true);
    } else {
        dotAt(right-93,cy,3.3,accent,.94);
        text(@"Latest",right-82,cy,12,muted,0,false,0,true);
    }
    box(NSMakeRect(rail.x(),bar-2,rail.length,4),2,muted,.27);
    const double cursor=rail.x()+rail.length*u;
    if (u>0.) box(NSMakeRect(rail.x(),bar-2,rail.length*u,4),2,accent,1);
    for (int i=0;i<=40;++i) {
        const double x=rail.x()+rail.length*i/40.;
        line(x,bar+6,x,bar+(i%5?9:13),x<=cursor?accent:muted,i%5?.4:.8);
    }
    dotAt(cursor,bar,8,panel,1);
    dotAt(cursor,bar,6.1,accent,1);
    return Action::none;
}
}

bool playing(const Atlas& a) { return running(a); }
double fraction(double x,double w) {
    const Rail rail(w);
    return std::clamp((x-rail.x())/rail.length,0.,1.);
}
void draw(const Atlas& a,double w,double h) { layout(a,w,h,nullptr); }
Action pick(const Atlas& a,NSPoint p,double w,double h) { return layout(a,w,h,&p); }
} // namespace viewer::history
