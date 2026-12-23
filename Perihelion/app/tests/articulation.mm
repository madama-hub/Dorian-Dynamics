#include "aviation.hpp"
#include "models.hpp"
#include "effects.hpp"

#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace viewer::three;
using solar::Deflection;
using solar::Stress;
using solar::Member;

void check(bool valid,const char* message) {
    if (!valid) throw std::runtime_error(message);
}

Mesh aircraft(Deflection def={},Stress stress={},int tail=0) {
    Mesh m;
    solar::Aircraft d;
    d.tail=tail;
    viewer::aviation::airplane(m,d,def,stress);
    return m;
}

// Change only one control at a time. Compare all moved vertices in body
// coordinates so signs are independent of camera or shading.
template<class Motion>
void surface(Deflection def,Motion motion,const char* message,int tail=0) {
    const auto rest=aircraft({},{},tail),moved=aircraft(def,{},tail);
    check(rest.faces.size()==moved.faces.size(),"Surface topology changed");
    int count=0;
    double sum=0;
    auto compare=[&](V a,V b) {
        if (norm(a-b)<1.e-9) return;
        ++count;
        sum+=motion(a,b-a);
    };
    for (auto k=0u;k<rest.faces.size();++k) {
        const auto& a=rest.faces[k];
        const auto& b=moved.faces[k];
        compare(a.a,b.a);
        compare(a.b,b.b);
        compare(a.c,b.c);
    }
    check(count>12 && sum>.005*count,message);
}

void surfaces() {
    surface({.flap=30},[](V,V d){ return -d.y; },"Flaps should lower both trailing edges");
    surface({.aileron=20},[](V p,V d){ return p.z>0?d.y:-d.y; },"Right aileron up, left down");
    for (int tail:{0,1,2}) {
        surface({.elevator=25},[](V,V d){ return d.y; },"Elevator sign",tail);
        surface({.rudder=25},[](V,V d){ return d.z; },"Rudder sign",tail);
    }
}

void vectoring() {
    const Deflection def{.gimbalY=3,.gimbalZ=4};
    const double theta=5*std::numbers::pi/180.;
    const V thrust{.6*std::sin(theta),std::cos(theta),-.8*std::sin(theta)};
    solar::Rocket d;
    Mesh rest,moved;
    rocket(rest,d,0,-1);
    rocket(moved,d,0,-1,def);
    const auto origin=bell(d.stages[0],0);
    const auto joint=gimbal(origin,def);
    const auto pivot=origin+V{0,1.5,0};
    check(norm(joint.apply(origin)-(pivot-1.5*thrust))<1e-12,"Incorrect gimbal axis or pivot");
    check(norm(joint.apply(rest.faces.front().a)-moved.faces.front().a)<1e-12,"Bell did not track gimbal");
    check(rest.faces.size()==moved.faces.size(),"Gimbal topology changed");
    for (auto k=0u;k<rest.faces.size();++k) {
        const auto& a=rest.faces[k];
        if (a.a.y>=3) check(a.a==moved.faces[k].a,"Gimbal moved fixed structure");
    }

    Mesh jet,steered;
    plume(jet,origin,.8,2,.75,123.);
    plume(steered,origin,.8,2,.75,123.,def);
    check(!jet.faces.empty() && jet.faces.size()==steered.faces.size(),"Plume topology changed");
    for (auto k=0u;k<jet.faces.size();++k)
        check(norm(joint.apply(jet.faces[k].a)-steered.faces[k].a)<1e-12,"Bell and plume disagree");
}

void failures() {
    const auto intact=aircraft();
    for (auto member:{Member::wing,Member::tail,Member::airframe}) {
        const Stress stress{member,1.1,-1,1};
        const auto a=aircraft({},stress),b=aircraft({},stress);
        check(a.faces.size()!=intact.faces.size() && a.faces.size()==b.faces.size(),"Missing fracture");
        for (auto i=0u;i<a.faces.size();++i)
            check(a.faces[i].a==b.faces[i].a,"Failure display should be repeatable");
    }
    solar::Rocket d;
    d.parts.push_back({solar::PartKind::fin,0,.4,0,0,2});
    Mesh whole,broken;
    rocket(whole,d,0,-1);
    rocket(broken,d,0,-1,{},{Member::fin,1.05,0,1});
    check(broken.faces.size()>whole.faces.size(),"Missing fin fracture");
}
} // namespace

int main() {
    try {
        surfaces();
        vectoring();
        failures();
        std::cout << "Control signs on three tails, bell and plume alignment, and fracture geometry passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Articulation check failed: " << e.what() << '\n';
        return 1;
    }
}
