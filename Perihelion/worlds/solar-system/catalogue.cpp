#include "catalogue.hpp"

namespace solar {
const std::array<Entry,9> initial{{
#include "jd2451545.inc"
}};

perihelion::Bodies initialState() {
    perihelion::Bodies bodies;
    bodies.reserve(initial.size());
    for (const auto& entry : initial) bodies.push_back(entry.state);
    return bodies;
}
} // namespace solar
