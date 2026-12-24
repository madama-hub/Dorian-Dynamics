#pragma once

#include "rocket.hpp"
#include "actuators.hpp"
#include "state_io.hpp"

namespace solar {
// The capsule carries the battery. Inputs are watts and simulation seconds.
// Charge and integrated counters are joules. Surplus generation is curtailed
// at full charge, unmet load gets no energy or actuator impulse.
struct PowerBus {
    static constexpr double capacity=120000.;
    bool generator=true;
    double charge=capacity,generated=0,supplied=0,curtailed=0,unmet=0;
    bool online() const { return charge>0 || generator; }
    double advance(double dt,double generationWatts,double demandWatts) {
        if (!(dt>0)) return 0.;
        const double produced=generator?std::max(0.,generationWatts)*dt:0.;
        const double demand=std::max(0.,demandWatts)*dt;
        const double balance=charge+produced;
        const double served=std::min(demand,balance);
        generated+=produced;
        supplied+=served;
        unmet+=demand-served;
        curtailed+=std::max(0.,balance-served-capacity);
        charge=std::min(capacity,balance-served);
        return demand>0?served/demand:1.;
    }
    // Duration limiting preserves the powered impulse even when the
    // requested torque exceeds an actuator's saturation level.
    static void actuate(Actuators& jets,perihelion::Vec3 request,perihelion::Vec3 omega,
                        double pressureAtm,double dt,double powered) {
        jets.advance(request,omega,pressureAtm,dt*powered);
        if (powered<1.) {
            // An unpowered rotor keeps its angular momentum. The gyroscopic
            // reaction for the remainder uses the rotor's final spin.
            const auto freeTorque=rotation::cross(jets.momentum,omega);
            jets.wheelTorque=powered*jets.wheelTorque+(1.-powered)*freeTorque;
            jets.torque=powered*jets.torque+(1.-powered)*freeTorque;
            jets.force=powered*jets.force;
        }
    }
    void write(StateWriter& out) const {
        out.flag(generator);
        for (auto v:{charge,generated,supplied,curtailed,unmet}) out.number(v);
    }
    void read(StateReader& in) {
        generator=in.flag();
        charge=in.number(); generated=in.number(); supplied=in.number();
        curtailed=in.number(); unmet=in.number();
        if (charge<0 || charge>capacity || generated<0 || supplied<0 ||
            curtailed<0 || unmet<0 || curtailed>generated+1.e-6)
            throw std::invalid_argument("Invalid electrical state.");
    }
    bool operator==(const PowerBus&) const = default;
};

// Engine <- main valve <- aft core tank + crossfeed valve <- forward & radial banks.
// Each new stage has its own valves. The detached mass is accounted once at
// separation. The capsule carries power and accumulated usage across stages.
struct Resources {
    bool valve=true,crossfeed=true;
    PowerBus power;
    double burned=0,detached=0; // main propellant in kg, excludes separate RCS
    const TankLayout* layout() const { return custom?&banks:nullptr; }
    void rebalance() { crossfeed=true; custom=false; banks={}; }
    void separate(double remaining) {
        detached+=remaining;
        valve=crossfeed=true;
        rebalance();
    }
    void connect(bool open,const Rocket& design,int stage,double fuel) {
        if (!open && !custom) {
            // Merely changing a valve cannot move fuel or change inertia.
            const auto& s=design.stages.at(stage);
            const double fill=std::clamp(fuel/design.stageCapacity(stage),0.,1.);
            const double core=s.capacity()*fill;
            const double aft=std::min(core,tanks[s.tank].capacity);
            banks={aft,core-aft,std::max(0.,fuel-core)};
            custom=true;
        }
        crossfeed=open;
    }
    double available(double fuel,double reserve) const {
        const double usable=std::max(0.,fuel-reserve);
        return valve?(crossfeed?usable:std::min(usable,banks.aft)):0.;
    }
    // Actively connected sources use a capacity-weighted split between
    // core and radial tanks. If one branch empties within this interval
    // the other supplies the remainder up to its own mass limit.
    double draw(const Rocket& design,int stage,double fuel,double reserve,double request) {
        const double reachable=available(fuel,reserve);
        // F dt / ve can miss the final few floating-point units of mass.
        // Do not turn that residue into a fictitious extra engine tick.
        const double used=request>0. && request>=reachable-1.e-9?
                          reachable:std::max(0.,request);
        if (custom && used>0.) {
            if (crossfeed) {
                const double capacity=design.stageCapacity(stage);
                const double core=design.stages[stage].capacity();
                const double desired=used*((capacity-core)/capacity);
                const double radial=std::min(banks.radial,std::max(desired,used-banks.forward-banks.aft));
                const double forward=std::min(used-radial,banks.forward);
                banks.radial-=radial;
                banks.forward-=forward;
                banks.aft=std::max(0.,banks.aft-(used-radial-forward));
            } else banks.aft-=used;
        }
        burned+=used;
        return used;
    }
    void write(StateWriter& out) const {
        out.flag(valve); out.flag(crossfeed);
        power.write(out);
        out.number(burned); out.number(detached);
        out.flag(custom);
        if (custom) {
            out.number(banks.aft); out.number(banks.forward); out.number(banks.radial);
        }
    }
    void read(StateReader& in,const Rocket& design,int stage,double fuel,double netReceipt=0.) {
        valve=in.flag(); crossfeed=in.flag();
        power.read(in);
        burned=in.number(); detached=in.number();
        if (burned<0 || detached<0 || burned+detached>design.fuel()+netReceipt+1.e-5)
            throw std::invalid_argument("Invalid propellant usage.");
        custom=in.flag();
        banks={};
        if (!custom && !crossfeed) throw std::invalid_argument("Missing isolated tank masses.");
        if (custom) {
            banks={in.number(),in.number(),in.number()};
            const auto& s=design.stages.at(stage);
            const double aft=tanks[s.tank].capacity;
            if (banks.aft<0 || banks.aft>aft+1.e-6 ||
                banks.forward<0 || banks.forward>s.capacity()-aft+1.e-6 ||
                banks.radial<0 || banks.radial>design.stageCapacity(stage)-s.capacity()+1.e-6 ||
                std::abs(banks.aft+banks.forward+banks.radial-fuel)>1.e-5)
                throw std::invalid_argument("Inconsistent fuel distribution.");
        }
    }
    bool operator==(const Resources&) const = default;
private:
    bool custom=false;
    TankLayout banks{};
};
} // namespace solar
