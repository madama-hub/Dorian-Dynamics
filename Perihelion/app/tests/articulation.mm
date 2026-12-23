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

void invertedFlight() {
    constexpr double pi=std::numbers::pi,pivot=1.25;
    constexpr V foot{75,30,12},up{0,1,0};
    auto inverted=aircraftPose(foot,solar::Quaternion::fromRotation({pi,0,0}),pivot);
    auto vertical=aircraftPose(foot,solar::Quaternion::fromRotation({0,0,pi/2}),pivot);
    check(norm(inverted.y+up)<1.e-12 && inverted.z.z<-.999,"Inverted axes");
    check(norm(vertical.x-up)<1.e-12 && vertical.y.x<-.999,"Vertical axes");
    for (auto pose:{inverted,vertical}) {
        check(norm(pose.apply(pivot*up)-(foot+pivot*up))<1.e-12,"Pose displaced pivot");
        check(norm(cross3(pose.x,pose.y)-pose.z)<1.e-12,"Aircraft axes lost handedness");
    }
}

void flexion() {
    solar::Rocket d;
    d.stages.push_back({2,1,2,2});
    d.stages.push_back({2,1,2,1});
    const BendChain bends{{{.036,.025},{-.052,.021},{.028,-.017}}};
    for (int active=0;active<4;++active) {
        Mesh rest,moved;
        rocket(rest,d,active,-1);
        rocket(moved,d,active,-1,{},{},bends);
        check(!rest.faces.empty() && rest.faces.size()==moved.faces.size(),"Bending changed topology");
        std::size_t tip=0;
        for (auto k=0u;k<rest.faces.size();++k)
            if (rest.faces[k].a.y>rest.faces[tip].a.y) tip=k;
        check(std::abs(rest.faces[tip].a.y-d.height(active))<1.e-10,"Missing nose");
        // Independent forward kinematics in simulation axes, from the
        // active engine through each interstage pivot to one nose vertex.
        V base{};
        solar::Quaternion q{};
        for (int k=active;k<3;++k) {
            base=base+q.rotate({d.stages[k].height(),0,0});
            q=q*solar::Quaternion::fromRotation({0,-bends[k].yaw,bends[k].pitch});
        }
        const auto p=rest.faces[tip].a;
        const V nose=base+q.rotate({d.height(3),p.x,-p.z});
        check(norm(moved.faces[tip].a-V{nose.y,nose.x,-nose.z})<1.e-10,"Interstage rotation order");
        check(rest.faces.front().a==moved.faces.front().a,"Lower bell displaced by upper joint");
    }
    solar::Fragment core,upper;
    core.kind=solar::Fragment::Kind::core;
    upper.kind=solar::Fragment::Kind::upper;
    upper.stage=2;
    Mesh lower;
    fragmentMesh(lower,d,core,&upper);
    double top=0;
    for (const auto& face:lower.faces) top=std::max(top,face.a.y);
    check(std::abs(top-(d.height()-d.height(2)))<.03,"Fracture lost or duplicated a stage");
}

void jets() {
    check(reactionJets({},{},{},{}).empty(),"Idle RCS emitted a plume");
    auto mesh=[](V b) -> V { return {b.y,b.x,-b.z}; };
    for (auto stage:{solar::Stage{2,1,2,1},solar::Stage{0,3,0,3}}) {
        const V center{.78*stage.height(),-.21,.57};
        for (double sign:{-1.,1.}) {
            const V force=sign*V{1700.,-600.,910.},torque=sign*V{3520.,7140.,-3900.};
            const auto ports=reactionJets(stage,center,force,torque);
            V net{},moment{};
            for (const auto& p:ports) {
                const V thrust=(-p.force)*p.exhaust;
                net=net+thrust;
                moment=moment+cross3(p.exit-mesh(center),thrust);
            }
            check(norm(net-mesh(force))<1.e-9,"RCS translation mismatch");
            check(norm(moment-mesh(torque))<1.e-8,"RCS torque mismatch");
            Mesh plume;
            fireJets(plume,ports,.75);
            check(!plume.faces.empty() && plume.colors.size()==plume.faces.size(),"RCS plume colors");
        }
    }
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
        invertedFlight();
        flexion();
        jets();
        failures();
        std::cout << "Control signs, inverted and vertical pose, gimbal, multi-joint flexion, "
                     "RCS force and torque, and fracture geometry passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Articulation check failed: " << e.what() << '\n';
        return 1;
    }
}
