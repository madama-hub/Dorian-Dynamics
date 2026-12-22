#include "circle.hpp"

#include <charconv>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace fs = std::filesystem;
using namespace perihelion;

namespace {
constexpr std::array counts{1000, 2000, 4000};

std::ofstream output(const fs::path& path) {
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(path);
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    return out;
}

void record(std::ostream& out, const Simulation& sim) {
    out << sim.steps() << ',' << sim.time_seconds();
    for (std::size_t i = 0; i < sim.bodies().size(); ++i) {
        const auto& b = sim.bodies()[i];
        for (auto v : {b.position, b.velocity, sim.acceleration()[i]}) {
            out << ',' << v.x << ',' << v.y << ',' << v.z;
        }
    }
    out << '\n';
}

void run(const fs::path& directory, int steps, int stride) {
    Simulation sim(circle::initial_state(), circle::period/steps);
    auto out = output(directory / ("trajectory_" + std::to_string(steps) + ".csv"));
    out << "step,time_s";
    for (int id : {1,2}) {
        for (auto [quantity, unit] : {std::pair{"r","m"}, {"v","m_s"}, {"a","m_s2"}}) {
            for (char axis : std::string_view{"xyz"}) {
                out << ',' << quantity << id << '_' << axis << '_' << unit;
            }
        }
    }
    out << '\n';
    record(out, sim);
    for (int k = 1; k <= steps; ++k) {
        sim.step(); // Never gated by sampling or wall time.
        if (k % stride == 0 || k == steps) record(out, sim);
    }
    out.close();
    std::cout << steps << " steps, h = " << std::setprecision(12)
              << sim.step_seconds() << " s, t = " << sim.time_seconds() << " s\n";
}

void manifest(const fs::path& directory, int stride) {
    auto out = output(directory / "manifest.json");
    out << "{\n"
        << "  \"schema\": \"perihelion.binary.0.1\",\n"
        << "  \"model\": \"Idealized isolated Newtonian point masses, no softening\",\n"
        << "  \"frame\": \"Inertial barycentric, right handed, initial separation +x, motion +y\",\n"
        << "  \"epoch\": \"Synthetic t=0 s, elapsed SI seconds\",\n"
        << "  \"solver\": \"Fixed-step velocity Verlet, binary64\",\n"
        << "  \"compiler\": \"" << COMPILER_ID << "\",\n"
        << "  \"seed\": null,\n"
        << "  \"G_m3_kg_s2\": " << circle::G << ",\n"
        << "  \"mu_m3_s2\": [" << circle::mu1 << ", " << circle::mu2 << "],\n"
        << "  \"separation_m\": " << circle::separation << ",\n"
        << "  \"period_s\": " << circle::period << ",\n"
        << "  \"initial_state\": \"step 0 in each trajectory CSV\",\n"
        << "  \"stride_steps\": " << stride << ",\n"
        << "  \"runs\": [\n";
    for (int n : counts) {
        if (n != counts.front()) out << ",\n";
        out << "    {\"steps\": " << n << ", \"h_s\": " << circle::period/n << "}";
    }
    out << "\n  ]\n}\n";
    out.close();
}
} // namespace

int main(int argc, char** argv) try {
    if (argc != 2 && argc != 4) {
        std::cerr << "Usage: orbit01 OUTPUT_DIRECTORY [--stride POSITIVE_INTEGER]\n";
        return 2;
    }
    int stride = 1;
    if (argc == 4) {
        const std::string_view arg = argv[3];
        const auto [end, error] = std::from_chars(arg.data(), arg.data()+arg.size(), stride);
        if (std::string_view(argv[2]) != "--stride" || error != std::errc{} ||
            end != arg.data()+arg.size() || stride <= 0) {
            throw std::invalid_argument("Expected --stride followed by a positive integer");
        }
    }
    const fs::path directory(argv[1]);
    fs::create_directories(directory);
    for (int n : counts) run(directory,n,stride);
    manifest(directory,stride);
} catch (const std::exception& e) {
    std::cerr << "orbit01: " << e.what() << '\n';
    return 1;
}
