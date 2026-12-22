#include "catalogue.hpp"

namespace solar {
const std::array<Entry,9> baseline{{
#include "jd2451545.inc"
}};

const std::array<Entry,10> initial{{
#include "lunar.inc"
}};

std::span<const Entry> catalogue(Model model) {
    if (model == Model::baseline) return baseline;
    return initial;
}

perihelion::Bodies initialState(Model model) {
    const auto entries = catalogue(model);
    perihelion::Bodies bodies;
    bodies.reserve(entries.size());
    for (const auto& entry : entries) bodies.push_back(entry.state);
    return bodies;
}
} // namespace solar
