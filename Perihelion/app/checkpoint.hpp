#pragma once
#include "display.hpp"

namespace viewer::checkpoint {
inline constexpr std::string_view legacyHeader="Perihelion 8 | mission | SI | LE64\n";
inline constexpr std::string_view v9Header="Perihelion 9 | mission | SI | LE64\n";
inline constexpr std::string_view v10Header="Perihelion 10 | mission | SI | LE64\n";
inline constexpr std::string_view v11Header="Perihelion 11 | mission | SI | LE64\n";
inline constexpr std::string_view v12Header="Perihelion 12 | mission | SI | LE64\n";
inline constexpr std::string_view v13Header="Perihelion 13 | mission | SI | LE64\n";
inline constexpr std::string_view v14Header="Perihelion 14 | mission | SI | LE64\n";
inline constexpr std::string_view v15Header="Perihelion 15 | mission | SI | LE64\n";
inline constexpr std::string_view v16Header="Perihelion 16 | mission | SI | LE64\n";
inline constexpr std::string_view v17Header="Perihelion 17 | mission | SI | LE64\n";
inline constexpr std::string_view v18Header="Perihelion 18 | mission | SI | LE64\n";
inline constexpr std::string_view v19Header="Perihelion 19 | mission | SI | LE64\n";
inline constexpr std::string_view v20Header="Perihelion 20 | mission | SI | LE64\n";
inline constexpr std::string_view header="Perihelion 21 | mission | SI | LE64\n";
inline constexpr std::string_view legacyRocketHeader="Perihelion rocket 1 | SI | LE64\n";
inline constexpr std::string_view v2RocketHeader="Perihelion rocket 2 | SI | LE64\n";
inline constexpr std::string_view rocketHeader="Perihelion rocket 3 | SI | LE64\n";
inline constexpr std::string_view planeHeader="Perihelion plane 1 | SI | LE64\n";
// Two independent histories may coexist during an uncommitted launch.
// Each still has its own 64 MiB limit, including its legacy checksum.
inline constexpr std::size_t maxBytes=3*Snapshot::maxBytes+128*1024*1024;
history::Frame frame(const Atlas&,history::Kind,int scale);
void restoreFrame(Atlas&,const history::Frame&);
inline constexpr std::size_t maxRocketBytes=4096;
inline constexpr std::size_t maxPlaneBytes=4096;

std::string encode(const Atlas&);
Atlas decode(std::string_view);
std::string encodeRocket(const solar::Rocket&);
solar::Rocket decodeRocket(std::string_view);
std::string encodePlane(const solar::Aircraft&);
solar::Aircraft decodePlane(std::string_view);
} // namespace viewer::checkpoint
