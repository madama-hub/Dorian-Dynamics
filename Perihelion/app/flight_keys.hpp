#pragma once

#include "display.hpp"
#include "fleet.hpp"
#include <algorithm>
#include <array>
#include <string_view>

namespace viewer::flightKeys {
using V=perihelion::Vec3;
using SAS=solar::Ascent::SAS;

// The physical Shift and Control keys are separate from H and N so
// releasing one alias cannot cancel the other.
constexpr int forwardKey=128,backKey=129;
constexpr bool axis(int c) {
    return c>0 && c<128 && std::string_view("wsadeq").find(char(c))!=std::string_view::npos;
}
constexpr bool translation(int c) {
    return c==forwardKey || c==backKey ||
        (c>0 && c<128 && std::string_view("hnikjl").find(char(c))!=std::string_view::npos);
}
inline bool steering(const Atlas& a) {
    if (!a.flyingView() || a.transferActive()) return false;
    if (a.pilotingBooster()) return a.recoveryStage()->active();
    return a.plane?!a.plane->done():a.ascent?!a.ascent->done():a.orbitalPilot();
}
inline bool linear(const Atlas& a) {
    return a.dockingKeys && a.dockingLinear && (a.ascent || a.orbitalPilot()) && !a.pilotingBooster();
}
inline bool linearKey(const Atlas& a,int c) {
    return translation(c) || (linear(a) && (c=='w' || c=='a' || c=='s' || c=='d'));
}
inline bool rcs(const Atlas& a) {
    return !a.pilotingBooster() && (a.orbitalPilot()?
        a.orbital->pilot.jets.rcs || a.orbital->pilot.dock.flyModule:a.ascent && a.ascent->jets.rcs);
}

struct Input {
    std::array<bool,130> held{};
    V trim{}; // normalized pitch, roll, yaw in pilot order
    bool engaged() const {
        return trim!=V{} || std::find(held.begin(),held.end(),true)!=held.end();
    }
    void trimKey(int c) {
        if (c=='x') { trim={}; return; }
        auto adjust=[](double x,int step) { return std::clamp(x+.02*step,-1.,1.); };
        trim={adjust(trim.x,(c=='s')-(c=='w')),adjust(trim.y,(c=='e')-(c=='q')),
              adjust(trim.z,(c=='d')-(c=='a'))};
    }
    V rotation(bool fine,bool translate) const {
        const double gain=fine?.25:1.;
        auto sum=[&](double bias,int direction){return std::clamp(bias+gain*direction,-1.,1.);};
        return {sum(trim.x,translate?0:held['s']-held['w']),
                sum(trim.y,held['e']-held['q']),
                sum(trim.z,translate?0:held['d']-held['a'])};
    }
    V jets(bool fine,bool translate) const {
        auto key=[&](int primary,int alternate) { return held[primary] || (translate && held[alternate]); };
        const double gain=fine?.25:1.;
        return {gain*(key('h',forwardKey)-key('n',backKey)),
                gain*(key('i','w')-key('k','s')),gain*(key('j','a')-key('l','d'))};
    }
    void apply(Atlas& a) const {
        if (!steering(a)) return;
        const auto [pitch,roll,yaw]=rotation(a.precisionControl,linear(a));
        const auto translation=jets(a.precisionControl,linear(a));
        if (a.plane) a.plane->setStick(pitch,roll,yaw);
        else if (a.pilotingBooster()) a.boosterControls().setStick(pitch,roll,yaw);
        else if (a.orbitalPilot() && a.orbital->pilot.dock.flyModule) {
            auto& d=a.orbital->pilot.dock;
            d.spinInput={roll,yaw,-pitch};
            d.jets.translation=translation;
            if (d.spinInput!=V{} || translation!=V{}) d.assist=false;
        } else {
            if (a.ascent) a.ascent->setStick(pitch,roll,yaw);
            else a.orbital->pilot.setStick(pitch,roll,yaw);
            auto& j=a.ascent?a.ascent->jets:a.orbital->pilot.jets;
            j.translation=j.rcs?translation:V{};
        }
    }
};

// F temporarily inverts stabilization. Restoring a mode captures the
// current attitude so the pilot does not snap back to an old heading.
struct Stabilization {
    enum class Kind { none, plane, ascent, orbit };
    Kind kind=Kind::none;
    bool enabled=false,automatic=false;
    SAS mode=SAS::hold;
    static Stabilization read(const Atlas& a) {
        if (!steering(a) || a.pilotingBooster()) return {};
        if (a.plane) return {Kind::plane,a.plane->sas,a.plane->automatic};
        if (a.ascent) return {Kind::ascent,a.ascent->sas!=SAS::direct,a.ascent->autopilot,a.ascent->sas};
        return {Kind::orbit,a.orbital->pilot.sas};
    }
    void toggle(Atlas& a) const {
        if (kind==Kind::none) return;
        history::edit(a);
        if (kind==Kind::plane) a.plane->setSas(!enabled);
        if (kind==Kind::ascent) a.ascent->setSAS(enabled?SAS::direct:SAS::hold);
        if (kind==Kind::orbit) a.orbital->pilot.sas=!enabled;
    }
    void restore(Atlas& a) {
        if (kind!=Kind::none && read(a).kind==kind && !a.tape.play && a.tape.now==a.tape.end) {
            if (kind==Kind::plane) {
                a.plane->setSas(enabled);
                if (automatic) a.plane->setAutopilot(true);
            }
            if (kind==Kind::ascent) {
                a.ascent->setSAS(mode);
                if (automatic) a.ascent->setAutopilot(true);
            }
            if (kind==Kind::orbit) a.orbital->pilot.sas=enabled;
            a.tape.dirty=true;
        }
        kind=Kind::none;
    }
};

inline bool ready(const Atlas& a) {
    return (a.ascent && a.ascent->phase==solar::Ascent::Phase::ready) ||
           (a.plane && a.plane->phase==solar::PlaneFlight::Phase::ready) ||
           (a.ground && a.ground->phase==solar::Ground::Phase::ready) ||
           (a.entry && a.entry->phase==solar::EntryFlight::Phase::ready);
}
inline Action space(const Atlas& a) {
    if (a.stagingLocked || a.pilotingBooster() || a.tape.play || a.tape.now<a.tape.end)
        return Action::none;
    if (ready(a)) return Action::groundLaunch;
    if (a.ascent && !a.ascent->done() && !a.dockingKeys) return Action::separate;
    return Action::none;
}
inline void normalSpeed(Atlas& a) {
    if (a.tape.play || a.tape.now<a.tape.end) { a.tape.reviewScale=4; return; }
    if (a.plane) a.plane->rate=2;
    else if (a.ascent) a.ascent->rate=0;
    else if (a.entry) a.entry->rate=1;
    else if (a.orbital) a.orbital->rateIndex=0;
    else if (a.ground) a.ground->rate=2;
    a.tape.dirty=true;
}

// Reuse the same eligibility checks and ownership handoff as Mission Control.
inline bool switchPilot(Atlas& a,int step) {
    if (a.pilotingBooster() || (a.recoveryStage() && a.recoveryStage()->active())) {
        a.perform(Action::switchStage);
        return true;
    }
    if (!a.orbitalPilot() || !fleet::canLeave(a) || a.fleet.empty()) return false;
    const auto roster=fleet::roster(a);
    const int n=int(roster.size());
    const auto current=std::find_if(roster.begin(),roster.end(),[](auto& row){return row.active;});
    if (current==roster.end()) return false;
    const auto index=int(current-roster.begin());
    for (int j=1;j<n;++j) {
        const int to=(index+step*j+n)%n;
        if (roster[to].station || !roster[to].flyable) continue;
        const bool map=a.flightMap,paused=a.orbital->paused;
        a.perform(Action::missionControl);
        if (!a.controlOpen) return false;
        a.controlSelection=to;
        a.perform(Action::fleetFly);
        if (!a.orbitalPilot() || a.shipId!=roster[to].id || a.controlOpen) return false;
        // A direct keyboard handoff keeps the active clock running. The
        // standard Mission Control handoff parks each ship with zero input.
        a.orbital->paused=paused;
        if (map && !a.flightMap) a.perform(Action::orbitalMap);
        return true;
    }
    return false;
}
} // namespace viewer::flightKeys
