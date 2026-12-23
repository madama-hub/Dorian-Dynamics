#include "clearance.hpp"

#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace viewer::clearance;
using solar::Aircraft;
using solar::PartKind;
using solar::Rocket;
constexpr double pi=std::numbers::pi;

void require(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

bool pair(const std::vector<Conflict>& found,int a,int b) {
    for (const auto& c:found) {
        if ((c.first==a && c.second==b) || (c.first==b && c.second==a)) {
            require(std::isfinite(norm(c.point)),"Invalid marker");
            return true;
        }
    }
    return false;
}

void stacks() {
    Rocket r;
    r.parts={{PartKind::booster,0,.3,0,0,8}};
    require(check(r).empty(),"Even ring of eight boosters");
    r.parts.push_back({PartKind::booster,0,.3,0,0,8});
    const auto duplicate=check(r);
    require(duplicate.size()==8 && pair(duplicate,0,1),"Coincident booster rings");
    for (auto c:duplicate) require(c.firstCopy==c.secondCopy,"Wrong ring member");
    r.parts[1]={PartKind::fin,0,.3,pi/8,0,8};
    require(check(r).empty(),"Fins between boosters");
    r.parts[1].angle=0;
    require(pair(check(r),0,1),"Fin through booster");
    r.parts[1].stage=1;
    require(check(r).empty(),"Stages share a station but not a position");
    r.parts[1]={PartKind::dropTank,0,.3,.2,0,1};
    require(pair(check(r),0,1),"Off-axis side tank collision");
    r.parts[1].offset=2.3;
    require(check(r).empty(),"Side tank on extended mount");
}

// An independent bound for the widest section of two parallel boosters.
// The inscribed circle guarantees overlap and the outer circle guarantees
// separation. Leave a 1 cm margin on both sides for the contact tolerance.
void ringSweep() {
    Rocket r;
    constexpr double radius=2.2+1.17,diameter=1.96;
    int checked=0;
    for (int k=0;k<200;++k) {
        const double delta=.45+.21*k/200.;
        const double distance=2*radius*std::sin(.5*delta);
        const bool overlap=distance<diameter*std::cos(pi/12)-.01;
        if (!overlap && distance<diameter+.01) continue;
        for (double angle:{-2.,.18,.5,1.3}) {
            r.parts={{PartKind::booster,0,.4,angle,0,1},{PartKind::booster,0,.4,angle+delta,0,1}};
            require(pair(check(r),0,1)==overlap,"Booster separation disagrees with circle bound");
            ++checked;
        }
    }
    std::cout << checked << " bounded booster pairs passed\n";
}

void airplanes() {
    Aircraft d;
    for (int k=0;k<729;++k) {
        int j=k;
        for (int* field:{&d.airframe,&d.wing,&d.engine,&d.gear,&d.tank,&d.tail}) {
            *field=j%3;
            j/=3;
        }
        require(check(d).empty(),"Intentional stock fit rejected");
    }
    d={};
    d.wingStation+=1./11;
    require(check(d).empty(),"Buried canopy falsely obstructs wing");
    d={};
    d.jetStation=d.wingStation;
    require(pair(check(d),jet,wing),"Stock jet inside main wing");
    d={};
    d.tailStation=.70;
    require(pair(check(d),tail,cockpit),"Tail on canopy");
    d={};
    d.parts={{PartKind::jet,0,.78,0,2.1,2}};
    require(check(d).empty(),"Independent mirrored engines");
    d.parts[0].angle=pi/2;
    const auto mirror=check(d);
    require(pair(mirror,0,0) && mirror[0].firstCopy!=mirror[0].secondCopy,"Mirrored centerline");
    d.parts[0]={PartKind::wing,0,.52,0,0,1};
    require(pair(check(d),0,wing),"Extra panel inside main wing");
    d.parts[0]={PartKind::pod,0,.5,-pi/2,1.1,1};
    require(pair(check(d),0,runway),"Pod below runway");
    d.parts[0].angle=pi/2;
    require(check(d).empty(),"Pod moved above fuselage");
    d.parts.push_back({PartKind::jet,0,.5,pi/2,1.1,1});
    require(pair(check(d),0,1),"Nested jet and fuel pod");
    d.parts[0].station=.94;
    require(check(d).empty(),"Moved fuel pod");
}
} // namespace

int main() {
    try {
        stacks();
        ringSweep();
        airplanes();
        std::cout << "Part clearance, symmetric copies, stock fits and runway checks passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Clearance: " << e.what() << '\n';
        return 1;
    }
}
