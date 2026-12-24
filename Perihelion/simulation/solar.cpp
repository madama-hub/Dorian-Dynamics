#include "solar.hpp"
#include "earth.hpp"

#include <algorithm>
#include <stdexcept>

namespace solar {
Run::Run(std::uint32_t stepsPerDay, Model model)
    : perDay_(stepsPerDay),
      current_(initialState(model), stepsPerDay ? double(day)/stepsPerDay : 0.),
      daily_{current_.bodies()} {}

void Run::advanceTo(std::uint64_t step) {
    const auto index = std::min<std::uint64_t>(daily_.size()-1, step/perDay_);
    const auto anchor = index*perDay_;
    if (step < current_.steps() || anchor > current_.steps()) {
        current_ = perihelion::Simulation(daily_[index], current_.step_seconds(), anchor);
        if (flight_) {
            const auto startDay=flight_->insertion/perDay_;
            flight_->state=flight_->checkpoints.at(index>startDay ? index-startDay : 0);
            if (inFlight()) flight_->applyBurns(anchor);
        }
    }
    while (current_.steps() < step) {
        if (inFlight() && !flight_->landed())
            flight_->state=flight_->sample(current_,Timeline::ticksPerStep,Timeline::ticksPerStep);
        current_.step();
        if (inFlight() && current_.steps()%perDay_==0 &&
            current_.steps()/perDay_-flight_->insertion/perDay_==flight_->checkpoints.size())
            flight_->checkpoints.push_back(flight_->state);
        // Arrival samples are always saved before impulses at this instant.
        if (inFlight()) flight_->applyBurns(current_.steps());
        if (current_.steps() == daily_.size()*perDay_)
            daily_.push_back(current_.bodies());
    }
}

void Timeline::moveTo(Ticks target) {
    run_.advanceTo(target/ticksPerStep);
    now_ = target;
    latest_ = std::max(latest_, now_);
    if (atStart() || finished()) {
        paused_ = true;
        reverse_ = false;
    }
}

void Timeline::advance(std::chrono::nanoseconds elapsed) {
    if (paused_ || elapsed.count() <= 0) return;
    // ticksPerStep equals nanoseconds/second, so this ratio is integral.
    const Ticks scale = Ticks(rate()*perDay);
    const Ticks room = reverse_ ? now_ : limit-now_;
    const Ticks ns = elapsed.count();
    const Ticks amount = ns > room/scale ? room : ns*scale;
    moveTo(reverse_ ? now_-amount : now_+amount);
}

void Timeline::advanceFlight(std::chrono::nanoseconds time, Ticks& remainder) {
    if (!run_.inFlight() || time.count()<=0 || finished()) return;
    // 28.125 s per step, 10^9 ticks per step. Carry the fractional ticks
    // between display frames, even at 1x. The map stays paused on return.
    static_assert(day*8==225*perDay);
    const Ticks nanos=std::min(Ticks(time.count()),day*ticksPerStep);
    const Ticks units=8*nanos+remainder;
    moveTo(now_+std::min(units/225,limit-now_));
    remainder=units%225;
}

void Timeline::changeSpeed(int direction) {
    speed_ = std::clamp(speed_+direction, run_.flight_ ? 0 : solarMinimum, int(rates.size())-1);
}

void Timeline::toggle() {
    paused_ = !paused_ || finished();
    reverse_ = false;
}

void Timeline::rewind() {
    paused_ = reverse_ || atStart();
    reverse_ = !paused_;
}

void Timeline::seek(double fraction) {
    if (!std::isfinite(fraction)) return;
    paused_ = true;
    reverse_ = false;
    moveTo(fraction<=0 ? 0 : fraction>=1 ? latest_ :
           std::min(latest_, Ticks(std::llround(fraction*latest_))));
}

void Timeline::singleStep(int direction) {
    paused_ = true;
    reverse_ = false;
    const Ticks whole = now_/ticksPerStep;
    const Ticks next = direction>0 ? whole+1 : whole ? whole-1 : 0;
    moveTo(std::min(limit,next*ticksPerStep));
}

void Timeline::place(Orbit orbit) {
    const auto initial=orbit.insert();
    const auto step=run_.current_.steps();
    // Branch at the last displayed whole step. Retain the entire solar past.
    run_.flight_=Flight{orbit,step,{initial},initial};
    run_.daily_.resize(1+step/perDay);
    now_=latest_=step*ticksPerStep;
    speed_=1; // 168.75 simulated seconds per second
    paused_=finished();
    reverse_=false;
}

void Timeline::removeFlight() {
    run_.flight_.reset();
    speed_=std::max(speed_,solarMinimum);
}

bool Timeline::insertLaunch(perihelion::Tracer state, Ticks steps, int inclination, bool rotating) {
    const auto at=run_.current_.steps();
    const auto altitude=(norm(state.position)-earthRadius)/1000;
    if (!(altitude>=100 && altitude<=36000 && norm(state.velocity)<12000) ||
        steps>limit/ticksPerStep-at) return false;
    // A real launch begins on the parked whole solar tick. A synthetic
    // inertial injection already includes any desired velocity offset.
    if (inclination<0 || inclination>180) return false;
    if (rotating) state=earth::inertial(state,(at+steps)*run_.current_.step_seconds(),inclination);
    else state={launchFrame(state.position,inclination),launchFrame(state.velocity,inclination)};
    const Orbit settings{std::max(200,int(std::lround(altitude))),inclination*10};
    run_.flight_.reset();
    run_.daily_.resize(1+at/perDay);
    run_.advanceTo(at+steps);
    run_.flight_=Flight{settings,at+steps,{state},state,{},true};
    now_=latest_=(at+steps)*ticksPerStep;
    speed_=1;
    reverse_=false;
    paused_=true;
    return true;
}

bool Timeline::finishReturn(double elapsedSeconds) {
    if (!run_.inFlight() || !(elapsedSeconds>0 && elapsedSeconds<=day)) return false;
    const auto at=run_.current_.steps();
    const auto duration=Ticks(std::ceil(elapsedSeconds/run_.current_.step_seconds()+double(now_%ticksPerStep)/ticksPerStep));
    if (at+duration>limit/ticksPerStep) return false;
    removeFlight();
    run_.daily_.resize(1+at/perDay);
    latest_=(at+duration)*ticksPerStep;
    moveTo(latest_);
    paused_=true;
    reverse_=false;
    return true;
}

void Timeline::seekInsertion() {
    if (!run_.flight_) return;
    paused_=true;
    reverse_=false;
    moveTo(run_.flight_->insertion*ticksPerStep);
}

perihelion::Tracer Timeline::displayCraft() const {
    if (!run_.inFlight()) throw std::logic_error("No spacecraft at this time");
    const auto& flight=*run_.flight_;
    const auto remainder=now_%ticksPerStep;
    if (!remainder || flight.landed()) return flight.state;
    return flight.sample(run_.state(),remainder,remainder);
}

void Timeline::restart() { *this = Timeline{}; }

Timeline Timeline::restore(Ticks now, Ticks latest, double rate,
                           std::vector<perihelion::Bodies> daily, std::optional<Flight> flight) {
    const auto speed=std::find(rates.begin(),rates.end(),rate);
    if (now>latest || latest>limit || speed==rates.end() ||
        daily.size()!=1+latest/ticksPerStep/perDay || daily.front()!=initialState())
        throw std::invalid_argument("Incompatible Solar System clock or starting epoch");
    for (const auto& states : daily) {
        if (states.size()!=initial.size()) throw std::invalid_argument("Incomplete solar checkpoint");
        for (std::size_t i=0;i<states.size();++i) {
            const auto& b=states[i];
            if (b.mu!=initial[i].state.mu || !(norm(b.position)<1e14 && norm(b.velocity)<1e6))
                throw std::invalid_argument("Invalid solar checkpoint");
            for (std::size_t j=0;j<i;++j)
                if (norm(b.position-states[j].position)<1e6)
                    throw std::invalid_argument("Overlapping solar checkpoint bodies");
        }
    }
    if (flight) {
        const auto start=flight->insertion;
        if (start>latest/ticksPerStep ||
            flight->checkpoints.size()!=daily.size()-start/perDay ||
            !flight->orbit.valid() || (!flight->launched && flight->checkpoints.front()!=flight->orbit.insert()))
            throw std::invalid_argument("Invalid spacecraft insertion or history");
        if (flight->launched) {
            const auto& startState=flight->checkpoints.front();
            const double r=norm(startState.position);
            if (!(r>=earthRadius+100000 && r<=earthRadius+36e6 && norm(startState.velocity)<12000))
                throw std::invalid_argument("Invalid ascent handoff");
        }
        for (auto sample:flight->checkpoints)
            if (!(norm(sample.position)>1e6 && norm(sample.position)<1e16 && norm(sample.velocity)<1e6))
                throw std::invalid_argument("Invalid spacecraft checkpoint");
        if (flight->burns.size()>maxBurns) throw std::invalid_argument("Too many spacecraft impulses");
        auto previous=start*ticksPerStep;
        for (const auto& burn:flight->burns) {
            const auto dv=norm(burn.deltaV);
            if (burn.step>latest/ticksPerStep || burn.fraction>=ticksPerStep ||
                burn.ticks()<previous || burn.ticks()>latest ||
                !((dv>0 || norm(burn.shift)>0) && norm(burn.shift)<=200 && dv<=3000*std::sqrt(3.)+1e-8))
                throw std::invalid_argument("Invalid spacecraft impulse or execution order");
            previous=burn.ticks();
        }
        flight->state=flight->checkpoints.front();
        if (start==0) flight->applyBurns(0);
    } else if (rate<rates[solarMinimum]) {
        throw std::invalid_argument("Invalid solar playback rate");
    }
    Timeline t;
    t.run_.flight_=std::move(flight);
    t.run_.daily_=std::move(daily);
    t.speed_=int(speed-rates.begin());
    t.latest_=latest;
    t.moveTo(now); // rebuild the force cache and replay only the last partial day
    t.paused_=true;
    return t;
}
} // namespace solar
