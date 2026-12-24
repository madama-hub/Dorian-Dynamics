#pragma once

#include "part_health.hpp"
#include "state_io.hpp"

namespace solar {
// Four grid fins share heat with their support at the top tank. The index
// order agrees with the drawing and aerodynamic force pass (+Y, -Z, -Y, +Z).
struct BoosterHeat {
    static constexpr double limit=955.;
    std::array<double,4> temperature{288.15,288.15,288.15,288.15};
    double support=288.15;
    int lost=0;
    bool failedFin(int i) const { return (lost&(1<<i))!=0; }
    void inherit(const PartHealth&);
    void advance(double dt,double flux,double ambient,double density,perihelion::Vec3 flow,
                 double throttle,double dynamicPressure);
    void write(StateWriter&) const;
    void read(StateReader&);
    bool operator==(const BoosterHeat&) const = default;
};

// Synthetic heat shield with a single exposed skin. Mass per unit area is
// consumed only after reaching the phase change temperature.
struct Shield {
    static constexpr double fresh=18.,capacity=12000.,latent=8.e6,
                            pyrolysis=1050.,limit=1480.;
    double temperature=288.15,ablator=fresh;
    bool failed=false;
    void inherit(const PartHealth&);
    void advance(double dt,double flux,double ambient,double density);
    void write(StateWriter&) const;
    void read(StateReader&);
    bool operator==(const Shield&) const = default;
};
} // namespace solar
