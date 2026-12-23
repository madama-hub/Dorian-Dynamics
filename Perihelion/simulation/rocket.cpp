#include "rocket.hpp"

#include <algorithm>
#include <cmath>

namespace solar {
bool Stage::valid() const {
    return engine>=0 && engine<int(solar::engines.size()) && engines>=1 && engines<=5 &&
           tank>=0 && tank<int(solar::tanks.size()) && tanks>=1 && tanks<=5;
}

double Stage::dryMass() const {
    return valid() ? engines*solar::engines[engine].mass+tanks*solar::tanks[tank].dryMass : 0;
}
double Stage::capacity() const { return valid() ? tanks*solar::tanks[tank].capacity : 0; }
double Stage::thrust() const { return valid() ? engines*solar::engines[engine].thrust : 0; }
double Stage::exhaustSpeed() const { return valid() ? solar::engines[engine].exhaustSpeed : 0; }
double Stage::height() const { return valid() ? 3.+tanks*solar::tanks[tank].height+.8 : 0; }

namespace {
struct StageBudget {
    double dry=0,capacity=0,thrust=0,exhaust=0;
};

StageBudget budget(const Rocket& rocket,int index) {
    if (index<0 || index>=int(rocket.stages.size())) return {};
    const auto& core=rocket.stages[index];
    StageBudget b{core.dryMass(),core.capacity(),core.thrust(),core.exhaustSpeed()};
    double extraThrust=0;
    for (const auto& a:rocket.parts) if (a.stage==index) {
        b.dry+=a.copies*(partMass(a.kind)-partFuel(a.kind));
        b.capacity+=a.copies*partFuel(a.kind);
        extraThrust+=a.copies*partThrust(a.kind);
    }
    // All engines throttle together and draw from a common stage pool.
    // Effective exhaust speed is total force divided by total mass flow.
    if (extraThrust>0 && b.exhaust>0) {
        const double flow=b.thrust/b.exhaust+extraThrust/2850.;
        b.thrust+=extraThrust;
        b.exhaust=b.thrust/flow;
    }
    return b;
}
}

double Rocket::stageDryMass(int index) const { return budget(*this,index).dry; }
double Rocket::stageCapacity(int index) const { return budget(*this,index).capacity; }
double Rocket::stageThrust(int index) const { return budget(*this,index).thrust; }
double Rocket::stageExhaustSpeed(int index) const { return budget(*this,index).exhaust; }

double Rocket::dragArea(int active) const {
    // Approximate Cd A in m². Ignore aerodynamic shadowing between mounts.
    double area=9.;
    for (const auto& a:parts) if (a.stage>=active) {
        area+=a.copies*(a.kind==PartKind::fin?.08:a.kind==PartKind::booster?1.15:1.);
    }
    return area;
}

bool Rocket::valid() const {
    return module>=0 && module<int(modules.size()) && !stages.empty() && stages.size()<=4 && payload>=500 && payload<=10000 &&
        std::fmod(payload,500.)==0 && validAttachments(parts,int(stages.size())) &&
        std::all_of(stages.begin(),stages.end(),[](const Stage& s){ return s.valid(); });
}

double Rocket::mass(int active) const {
    if (active<0 || active>int(stages.size()) || !valid()) return 0;
    double kg=payload+modules[module].addedMass;
    for (int i=active;i<int(stages.size());++i) {
        const auto b=budget(*this,i);
        kg+=b.dry+b.capacity;
    }
    return kg;
}

double Rocket::fuel(int active) const {
    if (active<0 || active>=int(stages.size()) || !valid()) return 0;
    double kg=0;
    for (int i=active;i<int(stages.size());++i) kg+=stageCapacity(i);
    return kg;
}

double Rocket::twr(int active) const {
    const double kg=mass(active);
    return kg>0 && active<int(stages.size()) ? stageThrust(active)/(kg*9.81) : 0;
}

double Rocket::stageDeltaV(int index) const {
    const double wet=mass(index);
    if (!wet || index>=int(stages.size())) return 0;
    const auto b=budget(*this,index);
    // The dry stage is still attached at burnout. Its mass drops only when
    // computing the next stage's initial mass.
    return b.exhaust*std::log(wet/(wet-b.capacity));
}

double Rocket::deltaV(int active) const {
    if (active<0 || !valid()) return 0;
    double total=0;
    for (int i=active;i<int(stages.size());++i) total+=stageDeltaV(i);
    return total;
}

double Rocket::height(int active) const {
    if (active<0 || active>int(stages.size()) || !valid()) return 0;
    double meters=modules[module].height;
    for (int i=active;i<int(stages.size());++i) meters+=stages[i].height();
    return meters;
}
} // namespace solar
