#include "snapshot.hpp"
#include "circle.hpp"

#include <iomanip>
#include <locale>
#include <numbers>
#include <sstream>
#include <stdexcept>

namespace viewer {
// FNV-1a is a file corruption check only.
std::uint64_t snapshotChecksum(std::string_view bytes) {
    std::uint64_t n = 14695981039346656037ull;
    for (unsigned char c : bytes) n = (n ^ c) * 1099511628211ull;
    return n;
}

namespace {
constexpr std::string_view many =
    "Perihelion 3 | mutual gravity | barycentric SI | velocity Verlet\n";
constexpr std::string_view header =
    "Perihelion 2 | binary-4-to-1 | barycentric SI | velocity Verlet\n";
constexpr std::string_view legacy =
    "Perihelion 1 | circular-4-to-1 | barycentric SI | velocity Verlet\n";

void require(bool ok) {
    if (!ok) throw std::invalid_argument("Invalid or incompatible Perihelion snapshot");
}
void put(std::ostream& out, Vec3 v) {
    out << ' ' << v.x << ' ' << v.y << ' ' << v.z;
}
void get(std::istream& in, Vec3& v) {
    require(bool(in >> v.x >> v.y >> v.z) && std::isfinite(norm(v)));
}
void expect(std::istream& in, const char* keyword) {
    std::string word;
    require(bool(in >> std::setw(32) >> word) && word == keyword);
}
void writeState(std::ostream& out, const Bodies& pair) {
    for (const auto& b : pair) {
        put(out,b.position);
        put(out,b.velocity);
    }
    out << '\n';
}
Bodies readState(std::istream& in, Bodies pair, Elements settings) {
    for (auto& b : pair) {
        get(in,b.position);
        get(in,b.velocity);
    }
    if (pair.size()>2) {
        const auto frame=barycenter(pair);
        require(norm(frame.position)<1e6 && norm(frame.velocity)<1e-3);
        for (const auto& b : pair)
            require(norm(b.position)<1e16 && norm(b.velocity)<1e7);
        return pair;
    }
    // Energy and the angular momentum vector remain meaningful at any phase.
    const Vec3 r = pair[1].position-pair[0].position;
    const Vec3 v = pair[1].velocity-pair[0].velocity;
    const Vec3 L{r.y*v.z-r.z*v.y,r.z*v.x-r.x*v.z,r.x*v.y-r.y*v.x};
    const double e = settings.eccentricity(), i = settings.inclination();
    const double scale = std::sqrt(circle::mu*Elements::a*(1-e*e));
    const auto expected = scale*Vec3{0,-std::sin(i),std::cos(i)};
    const double energy = .5*dot(v,v)-circle::mu/norm(r);
    require(std::abs(energy/(-circle::mu/(2*Elements::a))-1) < .001 &&
            norm(L-expected) < .001*scale &&
            norm(4*pair[0].position+pair[1].position) < 1 &&
            norm(4*pair[0].velocity+pair[1].velocity) < .001);
    return pair;
}
} // namespace

std::string Snapshot::encode(const Playback& p, const Camera& c) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    if (p.multi()) {
        out << many << "model " << p.count() << ' ' << p.sim_.step_seconds();
        const auto& initial=p.history_.front().bodies();
        for (const auto& b : initial) out << ' ' << b.mu;
        out << "\ninitial";
        writeState(out,initial);
    } else {
        out << header << "model " << circle::mu1 << ' ' << circle::mu2 << ' '
            << p.sim_.step_seconds() << '\n';
        out << "elements " << p.elements_.hundredths << ' ' << p.elements_.degrees << '\n';
    }
    out << "clock " << p.sim_.steps() << ' ' << p.now_%p.stepTicks() << ' '
        << Playback::rates[p.speed_] << '\n';
    out << "camera " << c.target << ' ' << c.azimuth << ' ' << c.elevation
        << ' ' << c.roll << ' ' << c.distance;
    put(out,c.offset);
    out << "\nstate";
    writeState(out,p.sim_.bodies());
    // A snapshot branches at the chosen instant. Discard any *later* history.
    for (std::size_t i=p.multi()?1:0; i<=p.now_/Playback::orbit; ++i) {
        out << (p.multi() ? "window " : "orbit ") << i;
        writeState(out,p.history_[i].bodies());
    }
    const auto sum = snapshotChecksum(out.view());
    out << "check " << sum << '\n';
    return out.str();
}

Snapshot Snapshot::decode(std::string_view data) {
    const bool version1 = data.starts_with(legacy);
    const bool version3 = data.starts_with(many);
    require(data.size() <= maxBytes && (version1 || version3 || data.starts_with(header)));
    const auto footer = data.rfind("check ");
    require(footer != data.npos && data.size()-footer <= 28);
    const auto payload = data.substr(0,footer);
    require(data.substr(footer) == "check "+std::to_string(snapshotChecksum(payload))+"\n");

    Snapshot loaded;
    auto& p = loaded.playback;
    auto& c = loaded.camera;
    std::istringstream in{std::string(payload.substr(version3 ? many.size() : version1 ? legacy.size() : header.size()))};
    in.imbue(std::locale::classic());
    expect(in,"model");
    double h;
    if (version3) {
        int count;
        require(bool(in >> count >> h) && count>=3 && count<=maxBodies);
        Bodies initial(count);
        for (auto& b : initial) require(bool(in >> b.mu) && b.mu>=circle::mu2*.01 && b.mu<=circle::mu);
        require(initial[0].mu==circle::mu1 && initial[1].mu==circle::mu2);
        expect(in,"initial");
        p = Playback(readState(in,std::move(initial),{}));
        require(!p.encounter());
    } else {
        double one,two;
        require(bool(in >> one >> two >> h) && one==circle::mu1 && two==circle::mu2);
        if (!version1) {
            expect(in,"elements");
            Elements settings;
            require(bool(in >> settings.hundredths >> settings.degrees) && settings.valid());
            p = Playback(settings);
        }
    }
    require(h==p.sim_.step_seconds());
    expect(in,"clock");
    Playback::Ticks step, fraction;
    int rate;
    require(bool(in >> step >> fraction >> rate) && step <= p.endTime()/p.stepTicks() &&
            fraction < p.stepTicks());
    const auto now = step*p.stepTicks() + fraction;
    require(now <= p.endTime());
    const auto& rates = Playback::rates;
    const auto found = std::find(rates.begin(),rates.end(),rate);
    require(found!=rates.end());
    p.speed_ = int(found-rates.begin());
    expect(in,"camera");
    require(bool(in >> c.target >> c.azimuth >> c.elevation >> c.roll >> c.distance));
    get(in,c.offset);
    require(c.target>=0 && c.target<=p.count() && std::isfinite(c.azimuth) && std::isfinite(c.roll) &&
            std::abs(c.elevation)<=std::numbers::pi/2 && c.distance>=2e7 && c.distance<=Camera::maxDistance &&
            norm(c.offset) < 1e16);
    expect(in,"state");
    const auto saved = readState(in,p.sim_.bodies(),p.elements_);
    for (std::size_t i=version3?1:0; i<=now/Playback::orbit; ++i) {
        expect(in,version3 ? "window" : "orbit");
        std::size_t index;
        require(bool(in >> index) && index==i);
        const auto bodies = readState(in,p.sim_.bodies(),p.elements_);
        if (!i) require(bodies == p.history_.front().bodies());
        else p.history_.emplace_back(bodies,h,i*p.stepsPerOrbit());
    }
    in >> std::ws;
    require(in.eof());
    // Replay the final partial orbit and check the recorded state before committing.
    p.moveTo(now);
    require(p.current()==now && p.sim_.bodies()==saved);
    p.paused_ = true;
    return loaded;
}
} // namespace viewer
