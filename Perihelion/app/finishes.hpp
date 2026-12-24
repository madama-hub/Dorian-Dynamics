#pragma once
#include "mesh.hpp"

// Only opaque hardware uses the high byte as a surface finish. Unmarked
// RGB means enamel. Exhaust and dust use that byte for alpha instead.
// Keep these values in sync with the hardware pass in gpuShaders.hpp.
namespace viewer::three::finish {
constexpr Color metal(Color rgb)    { return 0x01000000u | (rgb & 0xffffffu); }
constexpr Color glazing(Color rgb)  { return 0x02000000u | (rgb & 0xffffffu); }
constexpr Color matte(Color rgb)    { return 0x03000000u | (rgb & 0xffffffu); }
constexpr Color polished(Color rgb) { return 0x04000000u | (rgb & 0xffffffu); }
constexpr Color lamp(Color rgb)     { return 0x05000000u | (rgb & 0xffffffu); }
} // namespace viewer::three::finish
