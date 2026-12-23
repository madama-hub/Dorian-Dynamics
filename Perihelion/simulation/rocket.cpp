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

bool Rocket::valid() const {
    return module>=0 && module<int(modules.size()) && !stages.empty() && stages.size()<=4 && payload>=500 && payload<=10000 &&
        std::fmod(payload,500.)==0 &&
        std::all_of(stages.begin(),stages.end(),[](const Stage& s){ return s.valid(); });
}

double Rocket::mass(int active) const {
    if (active<0 || active>int(stages.size()) || !valid()) return 0;
    double kg=payload+modules[module].addedMass;
    for (int i=active;i<int(stages.size());++i) kg+=stages[i].dryMass()+stages[i].capacity();
    return kg;
}

double Rocket::fuel(int active) const {
    if (active<0 || active>=int(stages.size()) || !valid()) return 0;
    double kg=0;
    for (int i=active;i<int(stages.size());++i) kg+=stages[i].capacity();
    return kg;
}

double Rocket::twr(int active) const {
    const double kg=mass(active);
    return kg>0 && active<int(stages.size()) ? stages[active].thrust()/(kg*9.81) : 0;
}

double Rocket::stageDeltaV(int index) const {
    const double wet=mass(index);
    if (!wet || index>=int(stages.size())) return 0;
    const auto& stage=stages[index];
    // The dry stage is still attached at burnout. Its mass drops only when
    // computing the next stage's initial mass.
    return stage.exhaustSpeed()*std::log(wet/(wet-stage.capacity()));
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
