#pragma once
#include "scene.hpp"
#include <string>
#include <string_view>

namespace viewer {
// Decode into a separate session. The caller only installs a successful result.
struct Snapshot {
    Playback playback;
    Camera camera;
    static constexpr std::size_t maxBytes = 64 * 1024 * 1024;
    static std::string encode(const Playback&, const Camera&);
    static Snapshot decode(std::string_view contents);
};
} // namespace viewer
