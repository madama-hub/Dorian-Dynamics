#pragma once

#include "actuators.hpp"
#include "rocket.hpp"
#include "state_io.hpp"

namespace solar {
// Four arms share the same numbering at every level. The inner layer
// retains its 0.43 indices. The next socket on an arm is four steps on.
struct Assembly {
    using V=perihelion::Vec3;
    static constexpr int ports=4,levels=3,capacity=ports*levels;
    static constexpr double arm=3.,dry=4200.,noseExtension=.24;
    static constexpr Quaternion faceBack{0,{0,0,1}};
    struct Slot {
        int module=0; // 0 is vacant. Crew vehicles can visit, never install.
        double mass=0; // delivered payload including its sealed residual fuel
        bool operator==(const Slot&) const = default;
    };
    struct Visitor {
        int id=0,socket=-1;
        double mass=0;
        V center{},diagonal{},offDiagonal{}; // axes of core, inertia about ship CM
        bool operator==(const Visitor&) const = default;
    };
    std::array<Slot,capacity> slots{};
    // Derived from the docked fleet. The fleet owns the hardware and
    // resources, so only permanent modules belong in this save record.
    std::array<Visitor,ports> visitors{};
    bool operator==(const Assembly&) const = default;

    static constexpr const char* name(int i) {
        return std::array{"Fore","Aft","Zenith","Nadir"}.at(i%ports);
    }
    static constexpr const char* label(int module) {
        return std::array{"Crew","Lab","Depot","Habitat"}.at(module);
    }
    static constexpr V axis(int i) {
        return std::array{V{1,0,0},V{-1,0,0},V{0,0,1},V{0,0,-1}}.at(i%ports);
    }
    static constexpr V port(int i) { return arm*axis(i); }
    static constexpr Quaternion frame(int i) {
        // Rotation from a port-local frame (+X outward) into the core frame.
        constexpr double h=.7071067811865475244;
        return std::array{Quaternion{},Quaternion{0,{0,0,1}},
                          Quaternion{h,{0,-h,0}},Quaternion{h,{0,h,0}}}.at(i%ports);
    }
    static Quaternion visitorFrame(int i) { return frame(i)*faceBack; }
    int depth(int side) const {
        if (side<0 || side>=ports) return 0;
        int n=0;
        while (n<levels && slots[side+n*ports].module) ++n;
        return n;
    }
    int tip(int side) const {
        if (side<0 || side>=ports || visitors[side].id) return -1;
        const int n=depth(side);
        return n<levels?side+n*ports:-1;
    }
    bool free(int i) const { return i>=0 && i<capacity && tip(i%ports)==i; }
    int count() const {
        int n=0;
        for (auto s:slots) if (s.module!=0) ++n;
        return n;
    }
    bool chaserTurns() const {
        for (int i=0;i<ports;++i) if (visitors[i].id || slots[i+ports].module) return true;
        return false;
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
    bool remove(int i) {
        if (i<0 || i>=capacity || visitors[i%ports].id || depth(i%ports)!=1+i/ports) return false;
        slots[i]={};
        return true;
    }
    V mount(int i) const {
        double offset=arm;
        for (int j=i%ports;j<i;j+=ports)
            if (const int m=slots.at(j).module) offset+=modules[m].height;
        return offset*axis(i);
    }
    V center(int i) const {
        const auto m=slots.at(i).module;
        return m?mount(i)+(.5*modules[m].height)*axis(i):mount(i);
    }
    // Compute Q I Qᵀ by applying the rotated tensor to each basis vector.
    // Products of inertia may be nonzero even for a nominally axial ship.
    static void rotated(const RocketBody& ship,Quaternion q,V& diagonal,V& offDiagonal) {
        auto column=[&](V n) { return q.rotate(ship.momentum(q.conjugate().rotate(n))); };
        const auto x=column({1,0,0}),y=column({0,1,0}),z=column({0,0,1});
        diagonal={x.x,y.y,z.z};
        offDiagonal={x.y,x.z,y.z};
    }
    bool berth(int i,int id,const RocketBody& ship,double height) {
        if (!free(i) || id<=0 || !(ship.mass>0 && height>0) ||
            !std::isfinite(ship.mass+height+norm(ship.center)+norm(ship.diagonal)+norm(ship.offDiagonal)))
            return false;
        for (const auto& guest:visitors) if (guest.id==id) return false;
        const auto q=visitorFrame(i);
        const auto cm=mount(i)+q.rotate(ship.center-V{height+noseExtension,0,0});
        auto& guest=visitors[i%ports];
        guest={id,i,ship.mass,cm};
        rotated(ship,q,guest.diagonal,guest.offDiagonal);
        return true;
    }
    double mass(double coreFuel) const {
        double total=dry+coreFuel;
        for (auto s:slots) total+=s.mass;
        for (const auto& guest:visitors) total+=guest.mass;
        return total;
    }
    RocketBody body(double coreFuel) const {
        RocketBody b;
        b.mass=mass(coreFuel);
        for (int i=0;i<capacity;++i) if (slots[i].module)
            b.center=b.center+(slots[i].mass/b.mass)*center(i);
        for (const auto& guest:visitors) if (guest.id)
            b.center=b.center+(guest.mass/b.mass)*guest.center;

        auto add=[&](double m,V p,V diagonal,V offDiagonal) {
            const auto [x,y,z]=p-b.center;
            b.diagonal=b.diagonal+diagonal+m*V{y*y+z*z,x*x+z*z,x*x+y*y};
            b.offDiagonal=b.offDiagonal+offDiagonal-m*V{x*y,x*z,y*z};
        };
        // Same effective cylinders as Rocket::body. All module axes are
        // coordinate directions. Visitors retain their actual 3D tensor.
        auto cylinder=[&](double m,int module,V p,V n) {
            constexpr double radius=2.2;
            const double h=modules[module].height;
            const double axial=.5*m*radius*radius;
            const double transverse=m*(3*radius*radius+h*h)/12.;
            add(m,p,transverse*V{1,1,1}+(axial-transverse)*rotation::product(n,n),{});
        };
        cylinder(dry+coreFuel,stationModule,{},{1,0,0});
        for (int i=0;i<capacity;++i) if (slots[i].module)
            cylinder(slots[i].mass,slots[i].module,center(i),axis(i));
        for (const auto& guest:visitors) if (guest.id)
            add(guest.mass,guest.center,guest.diagonal,guest.offDiagonal);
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
    void read(StateReader& in,bool expanded=true) {
        Assembly next;
        for (int i=0;i<(expanded?capacity:ports);++i) {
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
