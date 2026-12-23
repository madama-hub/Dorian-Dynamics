#pragma once

#include "perihelion/binary.hpp"

namespace solar {
namespace rotation {
using perihelion::Vec3;
inline Vec3 cross(Vec3 a,Vec3 b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
inline Vec3 product(Vec3 a,Vec3 b) { return {a.x*b.x,a.y*b.y,a.z*b.z}; }
}

// Active rotation from the vehicle's principal axes to the inertial axes.
// The vehicle nose is +x, with +y east and +z north on the initial pad.
struct Quaternion {
    using Vec3=perihelion::Vec3;
    double w=1;
    Vec3 v{};
    Quaternion conjugate() const { return {w,(-1.)*v}; }
    Quaternion normalized() const {
        const auto n=std::hypot(w,norm(v));
        return {w/n,(1/n)*v};
    }
    Quaternion operator*(Quaternion b) const {
        const double dot=v.x*b.v.x+v.y*b.v.y+v.z*b.v.z;
        return {w*b.w-dot,w*b.v+b.w*v+rotation::cross(v,b.v)};
    }
    Vec3 rotate(Vec3 a) const {
        const auto t=2*rotation::cross(v,a);
        return a+w*t+rotation::cross(v,t);
    }
    static Quaternion fromRotation(Vec3 radians) {
        const double angle=norm(radians);
        const double scale=angle<1e-10 ? .5 : std::sin(.5*angle)/angle;
        return {std::cos(.5*angle),scale*radians};
    }
    Vec3 rotation() const {
        // q and -q represent the same pose. Use the shorter correction.
        const double s=norm(v);
        if (s==0) return {};
        return ((w<0?-2.:2.)*std::atan2(s,std::abs(w))/s)*v;
    }
};

struct Attitude {
    using Vec3=perihelion::Vec3;
    Quaternion orientation{};
    Vec3 omega{}, torque{}; // body coordinates, rad/s and N m

    void advance(Vec3 appliedTorque,Vec3 inertia,double seconds) {
        torque=appliedTorque;
        // Euler's rigid-body equation in principal axes. Inertia is held
        // constant over each short substep. Shed mass carries its own spin.
        auto acceleration=[&](Vec3 rate) {
            const auto net=torque-rotation::cross(rate,rotation::product(inertia,rate));
            return Vec3{net.x/inertia.x,net.y/inertia.y,net.z/inertia.z};
        };
        const auto mid=omega+(.5*seconds)*acceleration(omega);
        orientation=(orientation*Quaternion::fromRotation(seconds*mid)).normalized();
        omega=omega+seconds*acceleration(mid);
    }
};
} // namespace solar
