#pragma once

#include "orbit_control.hpp"

namespace solar {
// One instantaneous service operation on a parked station. The caller
// owns the pilots, advances their electrical clocks and rebuilds the
// rigid assembly after the operation. Only the active main stage is plumbed.
class Manifold {
    struct Line {
        int id=0;
        OrbitControl* pilot=nullptr;
        double reserve=0,capacity=0;
        bool open() const { return pilot && pilot->resources.valve && pilot->resources.crossfeed; }
        double available() const { return std::clamp(pilot->fuel-reserve,0.,capacity); }
        bool set(double kg) const {
            auto& p=*pilot;
            const double level=reserve+std::clamp(kg,0.,capacity);
            const double change=level-p.fuel;
            // Do not reset a settled mass distribution for roundoff alone.
            if (std::abs(change)<1.e-10) return false;
            p.fuel=level;
            p.fuelExchange+=change;
            p.resources.rebalance();
            p.slosh={};
            return true;
        }
    };
    std::array<Line,Assembly::ports> lines{};
    int count=0;

    bool fill(int priority) const {
        const Line* receiver=nullptr;
        double donorMass=0;
        for (const auto& line:lines) if (line.open()) {
            if (line.id==priority) receiver=&line;
            else donorMass+=line.available();
        }
        if (!receiver || donorMass<=0.) return false;
        const double initial=receiver->available();
        const double amount=std::min(donorMass,receiver->capacity-initial);
        if (amount<=0.) return false;
        // Draw the same fraction of each donor's connected stock.
        // Debit only actual changes to account for floating-point rounding.
        double sent=0;
        for (const auto& line:lines) if (line.open() && &line!=receiver) {
            const double old=line.pilot->fuel;
            line.set(line.available()*(1.-amount/donorMass));
            sent+=old-line.pilot->fuel;
        }
        return receiver->set(initial+sent);
    }
public:
    bool connect(int id,OrbitControl& p,const Rocket& ship,int stage) {
        const auto& d=p.dock;
        if (id<=0 || !d.active || !d.station || !d.joined || !d.link || d.release ||
            stage<0 || stage>=int(ship.stages.size()) || count>=Assembly::ports) return false;
        for (const auto& line:lines) if (line.id==id || line.pilot==&p) return false;
        lines[count++]={id,&p,ship.fuel(stage+1),ship.stageCapacity(stage)};
        return true;
    }

    bool balance(double& coreFuel,PowerBus& corePower,int priority=0) const {
        if (priority) return fill(priority);
        if (!count) return false;
        double kg=0,capacity=0,rcs=coreFuel,joules=corePower.charge;
        for (const auto& line:lines) if (line.pilot) {
            rcs+=line.pilot->jets.propellant;
            joules+=line.pilot->resources.power.charge;
            if (line.open()) {
                kg+=line.available();
                capacity+=line.capacity;
            }
        }
        // All linked ships and the core have identical service tanks
        // and batteries. Main tanks have different usable capacities.
        rcs=std::clamp(rcs/(1+count),0.,Actuators::capacity);
        joules=std::clamp(joules/(1+count),0.,PowerBus::capacity);
        bool changed=coreFuel!=rcs || corePower.charge!=joules;
        coreFuel=rcs;
        corePower.charge=joules;
        for (const auto& line:lines) if (line.pilot) {
            auto& p=*line.pilot;
            if (p.jets.propellant!=rcs || p.resources.power.charge!=joules) changed=true;
            p.jets.propellant=rcs;
            p.resources.power.charge=joules;
            if (line.open() && capacity>0) {
                if (line.set(kg*(line.capacity/capacity))) changed=true;
                kg-=p.fuel-line.reserve;
                capacity-=line.capacity;
            }
        }
        return changed;
    }
};
}
