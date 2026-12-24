#pragma once

#include "actuators.hpp"
#include "rocket.hpp"
#include "state_io.hpp"

namespace solar {
// A port stays fixed in the core frame. The mass center used for orbital
// motion moves in that frame as payloads are added and propellant changes.
struct Assembly {
    using V=perihelion::Vec3;
    static constexpr int ports=4;
    static constexpr double arm=3.,dry=4200.;
    struct Slot {
        int module=0; // 0 is vacant. Crew vehicles can visit, never install.
        double mass=0; // delivered payload including its sealed residual fuel
        bool operator==(const Slot&) const = default;
    };
    std::array<Slot,ports> slots{};
    bool operator==(const Assembly&) const = default;

    static constexpr const char* name(int i) {
        return std::array{"Fore","Aft","Zenith","Nadir"}.at(i);
    }
    static constexpr const char* label(int module) {
        return std::array{"Crew","Lab","Depot","Habitat"}.at(module);
    }
    static constexpr V axis(int i) {
        return std::array{V{1,0,0},V{-1,0,0},V{0,0,1},V{0,0,-1}}.at(i);
    }
    static constexpr V port(int i) { return arm*axis(i); }
    static constexpr Quaternion frame(int i) {
        // Rotation from a port-local frame (+X outward) into the core frame.
        constexpr double h=.7071067811865475244;
        return std::array{Quaternion{},Quaternion{0,{0,0,1}},
                          Quaternion{h,{0,-h,0}},Quaternion{h,{0,h,0}}}.at(i);
    }
    bool free(int i) const { return i>=0 && i<ports && slots[i].module==0; }
    int count() const {
        int n=0;
        for (auto s:slots) if (s.module!=0) ++n;
        return n;
    }
    bool install(int i,int module,double mass) {
        if (!free(i) || module<=0 || module>=int(modules.size())) return false;
        const double payload=mass-modules[module].addedMass;
        const bool habitat=module==stationModule;
        if (!(payload>=(habitat?stationPayload:500.)-Actuators::capacity &&
              payload<=(habitat?stationPayload:10000.))) return false;
        slots[i]={module,mass};
        return true;
    }
    V center(int i) const {
        return port(i)+(.5*modules[slots.at(i).module].height)*axis(i);
    }
    double mass(double coreFuel) const {
        double total=dry+coreFuel;
        for (auto s:slots) total+=s.mass;
        return total;
    }
    RocketBody body(double coreFuel) const {
        RocketBody b;
        b.mass=mass(coreFuel);
        for (int i=0;i<ports;++i) if (!free(i))
            b.center=b.center+(slots[i].mass/b.mass)*center(i);

        // Use the same homogeneous payload cylinders as Rocket::body.
        // The axes are coordinate directions so only the parallel-axis
        // shifts can introduce products of inertia in the core frame.
        auto cylinder=[&](double m,int module,V p,V n) {
            constexpr double radius=2.2;
            const double h=modules[module].height;
            const double axial=.5*m*radius*radius;
            const double transverse=m*(3*radius*radius+h*h)/12.;
            const auto [x,y,z]=p-b.center;
            b.diagonal=b.diagonal+transverse*V{1,1,1}+
                (axial-transverse)*rotation::product(n,n)+m*V{y*y+z*z,x*x+z*z,x*x+y*y};
            b.offDiagonal=b.offDiagonal-m*V{x*y,x*z,y*z};
        };
        cylinder(dry+coreFuel,stationModule,{},{1,0,0});
        for (int i=0;i<ports;++i) if (!free(i))
            cylinder(slots[i].mass,slots[i].module,center(i),axis(i));
        return b;
    }
    void write(StateWriter& w) const {
        // Use the same catalogue identifiers as saved rockets. A later
        // change to a module's length would change the assembled inertia.
        for (auto s:slots) {
            w.flag(s.module!=0);
            if (!s.module) continue;
            const auto& item=modules.at(s.module);
            w.block(item.name);
            w.number(item.addedMass);
            w.number(item.height);
            w.number(s.mass);
        }
    }
    void read(StateReader& in) {
        Assembly next;
        for (int i=0;i<ports;++i) {
            if (!in.flag()) continue;
            const auto id=in.block(64);
            int module=1;
            while (module<int(modules.size()) && id!=modules[module].name) ++module;
            if (module==int(modules.size()) || in.number()!=modules[module].addedMass ||
                in.number()!=modules[module].height || !next.install(i,module,in.number()))
                throw std::invalid_argument("Invalid or incompatible station module.");
        }
        *this=next;
    }
};
}
