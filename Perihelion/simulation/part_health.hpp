#pragma once

#include "rocket.hpp"
#include <algorithm>

namespace solar {
struct Ascent;

// Stable identity is (kind, original stage, index, copy). Indices are
// zero-based. For radial mounts index identifies the symmetry group.
struct PartReading {
    enum class Kind { engine, tank, joint, module, fin, booster, dropTank };
    Kind kind;
    int stage,index,copy;
    double temperature=288.15,limit=0;        // K
    double ratio=0;                            // load / hot allowable
    double area=0,capacity=0;                  // m², J/K
    int contact=-1;                            // neighbour in the conductive graph
    double x=0;                                // axial station, m
    double radialY=0,radialZ=0;                // radial attachment direction
    double strength() const;
    double usage() const { return temperature>=limit?std::max(ratio,temperature/limit):ratio; }
    std::string name() const;
    bool operator==(const PartReading&) const = default;
};

struct PartHealth {
    // At most four 5+5 stages, three joints, a payload and 32 eight-way groups.
    static constexpr int maxNodes=44+8*maxAttachments;
    std::vector<PartReading> nodes;
    const PartReading* hottest() const;
    const PartReading* critical() const;
    void reset(const Rocket& rocket,int active);
    void retain(const Rocket& rocket,int active);
    // Mean flight conditions over one translation step, body +x toward nose.
    bool heat(double dt,double flux,double ambient,double density,perihelion::Vec3 flow,
              double thrustFraction);
    Stress evaluate(const Ascent&,const RocketBody&,const RocketLoads&,
                    const RocketBody::Reactions&,double elapsed);
    void write(StateWriter&) const;
    void read(StateReader&,const Rocket&,int active);
};
} // namespace solar
