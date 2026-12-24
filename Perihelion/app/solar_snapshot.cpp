#include "solar_snapshot.hpp"

#include <algorithm>
#include <bit>
#include <numbers>
#include <stdexcept>

namespace viewer {
namespace {
using solar::Timeline;
using Word = std::uint64_t;
// The low word is the RK4 subdivision count. Old snapshots had a zero
// high word. Their recorded impulses must continue using the old field.
constexpr Word shiftBit=Word{1}<<33;
constexpr Word zonalBit=Word{1}<<32;
constexpr std::size_t stateBytes = solar::initial.size()*6*sizeof(Word);

void check(bool valid) {
    if (!valid) throw std::invalid_argument("Damaged or incompatible Solar System snapshot");
}

// Write fields individually. Struct layout, padding and CPU byte order never
// become part of a save file. Preserve all bits of each binary64 coordinate.
struct Writer {
    std::string bytes{SolarSnapshot::header};
    void word(Word n) {
        for (int i=0;i<8;++i) bytes.push_back(char((n>>(8*i))&255));
    }
    void number(double x) { word(std::bit_cast<Word>(x)); }
    void vector(Vec3 v) { number(v.x); number(v.y); number(v.z); }
    void state(const Bodies& bodies) {
        for (const auto& b:bodies) { vector(b.position); vector(b.velocity); }
    }
};

struct Reader {
    std::string_view bytes;
    Word word() {
        check(bytes.size()>=8);
        Word result=0;
        for (int i=0;i<8;++i) result|=Word(static_cast<unsigned char>(bytes[i]))<<(8*i);
        bytes.remove_prefix(8);
        return result;
    }
    double number() {
        double x=std::bit_cast<double>(word());
        check(std::isfinite(x));
        return x;
    }
    bool flag() {
        const auto n=word();
        check(n<=1);
        return n==1;
    }
    Vec3 vector() { return {number(),number(),number()}; }
    Bodies state() {
        auto bodies=solar::initialState();
        for (auto& b:bodies) { b.position=vector(); b.velocity=vector(); }
        return bodies;
    }
};
} // namespace

std::string SolarSnapshot::encode() const {
    return encodeTimeline(time);
}

std::string SolarSnapshot::encodeTimeline(const Timeline& time) const {
    Writer out;
    const auto count=1+time.latestTicks()/Timeline::ticksPerStep/Timeline::perDay;
    const auto& flight=time.run().flight();
    const bool shifted=flight && std::any_of(flight->burns.begin(),flight->burns.end(),
                                           [](const auto& event){return event.shift!=Vec3{};});
    const bool timed=flight && std::any_of(flight->burns.begin(),flight->burns.end(),
                                         [](const auto& event){return event.fraction!=0;});
    if (flight) out.bytes=timed?pulseHeader:flight->launched?launchHeader:
                          flight->burns.empty()?flightHeader:maneuverHeader;
    out.bytes.reserve(1024+count*stateBytes+(flight ? 48*flight->checkpoints.size() : 0));
    out.number(solar::jdTDB);
    out.number(time.run().state().step_seconds());
    out.word(Timeline::ticksPerStep);
    out.word(solar::initial.size());
    for (const auto& body:solar::initial) {
        out.word(body.id);
        out.number(body.state.mu);
    }
    out.word(time.currentTicks());
    out.word(time.latestTicks());
    out.number(time.rate());
    out.word(solar::initial.at(selected).id);
    for (bool flag:{lunar,inner,relativeToEarth,relativeToSun,details,guides,sunFacing}) out.word(flag);
    out.number(camera.azimuth);
    out.number(camera.elevation);
    out.number(camera.roll);
    out.number(camera.distance);
    out.vector(camera.offset);
    out.state(time.run().state().bodies());
    for (Word i=0;i<count;++i) out.state(time.run().checkpoint(i));
    if (flight) {
        out.word(craftView);
        out.number(solar::earthRadius);
        out.word(solar::flightSubsteps | (flight->zonal?zonalBit:Word{0}) | (shifted?shiftBit:Word{0}));
        out.word(flight->insertion);
        out.word(flight->orbit.altitudeKm);
        out.word(flight->orbit.inclinationTenths);
        const auto craft=timed && time.run().inFlight()?time.displayCraft():flight->state;
        out.vector(craft.position);
        out.vector(craft.velocity);
        for (auto sample:flight->checkpoints) {
            out.vector(sample.position);
            out.vector(sample.velocity);
        }
        if (flight->launched || !flight->burns.empty()) {
            if (timed) out.word(flight->launched);
            out.word(flight->burns.size());
            for (const auto& burn:flight->burns) {
                out.word(burn.step);
                if (timed) out.word(burn.fraction);
                out.vector(burn.deltaV);
                if (shifted) out.vector(burn.shift);
            }
        }
    }
    out.word(snapshotChecksum(out.bytes));
    return std::move(out.bytes);
}

SolarSnapshot SolarSnapshot::decode(std::string_view data) {
    const bool timed=data.starts_with(pulseHeader);
    const bool launch=data.starts_with(launchHeader);
    const bool impulses=timed || launch || data.starts_with(maneuverHeader);
    const bool hasFlight=impulses || data.starts_with(flightHeader);
    const auto prefix=timed ? pulseHeader : launch ? launchHeader :
                      impulses ? maneuverHeader : hasFlight ? flightHeader : header;
    check(data.starts_with(prefix) && data.size()>=prefix.size()+8 && data.size()<=Snapshot::maxBytes);
    const auto payload=data.substr(0,data.size()-8);
    check(Reader{data.substr(payload.size())}.word()==snapshotChecksum(payload));
    Reader in{payload.substr(prefix.size())};
    check(in.number()==solar::jdTDB && in.number()==double(solar::day)/Timeline::perDay &&
          in.word()==Timeline::ticksPerStep && in.word()==solar::initial.size());
    for (const auto& body:solar::initial)
        check(in.word()==Word(body.id) && in.number()==body.state.mu);
    const auto now=in.word(), latest=in.word();
    const double rate=in.number();
    check(now<=latest && latest<=Timeline::limit);
    const auto id=in.word();
    const auto& roster=solar::initial;
    const auto body=std::find_if(roster.begin(),roster.end(),[&](const auto& b){return Word(b.id)==id;});
    check(body!=roster.end());
    SolarSnapshot saved;
    saved.selected=int(body-roster.begin());
    saved.lunar=in.flag();
    saved.inner=in.flag();
    saved.relativeToEarth=in.flag();
    saved.relativeToSun=in.flag();
    saved.details=in.flag();
    saved.guides=in.flag();
    saved.sunFacing=in.flag();
    check(!saved.sunFacing || saved.lunar);
    check(saved.lunar ? !saved.inner && (id==301 || id==399)
                      : id!=301 && (!saved.inner || saved.selected<=4));
    check(!saved.relativeToEarth || (saved.lunar && !saved.relativeToSun));
    auto& c=saved.camera;
    c.azimuth=in.number();
    c.elevation=in.number();
    c.roll=in.number();
    c.distance=in.number();
    c.offset=in.vector();
    check(std::abs(c.elevation)<=std::numbers::pi/2 && c.distance>=10. &&
          c.distance<=Camera::maxDistance && norm(c.offset)<=1e18);

    // Deduce the only legal record count before allocating the daily history.
    const auto count=1+latest/Timeline::ticksPerStep/Timeline::perDay;
    check(in.bytes.size()>=(1+count)*stateBytes);
    const auto expected=in.state();
    std::vector<Bodies> history;
    history.reserve(count);
    for (Word i=0;i<count;++i) history.push_back(in.state());
    std::optional<solar::Flight> flight;
    perihelion::Tracer expectedCraft;
    if (hasFlight) {
        saved.craftView=in.flag();
        check(!saved.craftView || (!saved.lunar && !saved.inner && id==399));
        check(in.number()==solar::earthRadius);
        const auto solver=in.word();
        const bool shifted=solver & shiftBit;
        check((solver & ~(zonalBit|shiftBit))==solar::flightSubsteps && (!shifted || impulses));
        auto& f=flight.emplace();
        f.zonal=(solver & zonalBit)!=0;
        f.launched=launch;
        f.insertion=in.word();
        const auto altitude=in.word(), tilt=in.word();
        check(f.insertion<=latest/Timeline::ticksPerStep && altitude<=36000 && tilt<=1800);
        f.orbit={int(altitude),int(tilt)};
        expectedCraft={in.vector(),in.vector()};
        const auto steps=count-f.insertion/Timeline::perDay;
        check(in.bytes.size()>=steps*6*sizeof(Word));
        f.checkpoints.reserve(steps);
        for (Word i=0;i<steps;++i) f.checkpoints.push_back({in.vector(),in.vector()});
        if (impulses) {
            if (timed) f.launched=in.flag();
            const auto count=in.word();
            check((launch || count) && count<=solar::maxBurns &&
                  in.bytes.size()==count*((timed?5:4)+(shifted?3:0))*sizeof(Word));
            f.burns.reserve(count);
            bool fractional=false;
            for (Word i=0;i<count;++i) {
                const auto step=in.word(),fraction=timed?in.word():Word{0};
                f.burns.push_back({step,in.vector(),fraction,shifted?in.vector():Vec3{}});
                fractional|=fraction!=0;
            }
            check(fractional==timed);
        }
    }
    check(in.bytes.empty());
    saved.time=Timeline::restore(now,latest,rate,std::move(history),std::move(flight));
    if (hasFlight) check((timed && saved.time.run().inFlight()?saved.time.displayCraft():
                          saved.time.run().flight()->state)==expectedCraft);
    check(saved.time.run().state().bodies()==expected);
    return saved;
}
} // namespace viewer
