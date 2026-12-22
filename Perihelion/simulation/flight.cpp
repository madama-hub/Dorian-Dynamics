#include "flight.hpp"

#include <numbers>
#include <stdexcept>

namespace solar {
bool Orbit::valid() const {
    return altitudeKm>=200 && altitudeKm<=36000 && inclinationTenths>=0 && inclinationTenths<=1800;
}

perihelion::Tracer Orbit::insert() const {
    if (!valid() || initial[earthIndex].id!=399) throw std::invalid_argument("Invalid Earth insertion");
    return perihelion::circularOrbit(initial[earthIndex].state.mu,radius(),
                                      inclinationTenths*std::numbers::pi/1800.);
}

double Orbit::period() const {
    return 2*std::numbers::pi*radius()/norm(insert().velocity);
}
} // namespace solar
