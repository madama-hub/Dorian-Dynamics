#pragma once
#import <AppKit/AppKit.h>
#include "solar.hpp"
#include <chrono>
#include <memory>
#include <string>
#include <vector>

namespace viewer {
struct Atlas;
enum class Action;

namespace history {
// Four ticks per ns keeps quarter-speed wall-clock samples integral.
using Tick=std::uint64_t;
inline constexpr Tick second=4'000'000'000ULL;
enum class Kind { none, plane, ascent, orbit, entry, ground };
struct Frame {
    Tick at=0,orbitTicks=0;
    int scale=4;
    Kind kind=Kind::none;
    std::string bytes;
    bool recoveryFields=true,physics36=true,systems=true,persistent=true,modular=true,expanded=true;
};
struct Data {
    Tick launchTicks=0;
    std::vector<std::shared_ptr<const Frame>> frames;
    // One trajectory carries every translation impulse, shared across
    // anchors. Only needed while visiting an earlier flight phase.
    std::shared_ptr<const solar::Timeline> coast;
};
struct Tape {
    std::shared_ptr<Data> data;
    Tick now=0,end=0;
    int play=0,reviewScale=0;
    bool visible=false,dirty=true;
    Data& write() {
        if (!data) data=std::make_shared<Data>();
        else if (data.use_count()>1) data=std::make_shared<Data>(*data);
        return *data;
    }
};
bool playing(const Atlas&);
bool advance(Atlas&,std::chrono::nanoseconds);
void edit(Atlas&);
void seek(Atlas&,Tick);
void perform(Atlas&,Action);
void inserted(Atlas&,std::chrono::nanoseconds);
void park(Atlas&);
void resume(Atlas&);
void mapBurn(Atlas&,Tick before);
void draw(const Atlas&,double w,double h);
Action pick(const Atlas&,NSPoint p,double w,double h);
double fraction(double x,double w);
}
}
