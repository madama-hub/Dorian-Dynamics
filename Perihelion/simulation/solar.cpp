#include "solar.hpp"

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
    if (step < current_.steps() || anchor > current_.steps())
        current_ = perihelion::Simulation(daily_[index], current_.step_seconds(), anchor);
    while (current_.steps() < step) {
        current_.step();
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

void Timeline::changeSpeed(int direction) {
    speed_ = std::clamp(speed_+direction, 0, int(rates.size())-1);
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

void Timeline::restart() { *this = Timeline{}; }

Timeline Timeline::restore(Ticks now, Ticks latest, double rate,
                           std::vector<perihelion::Bodies> daily) {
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
    Timeline t;
    t.run_.daily_=std::move(daily);
    t.speed_=int(speed-rates.begin());
    t.latest_=latest;
    t.moveTo(now); // rebuild the force cache and replay only the last partial day
    t.paused_=true;
    return t;
}
} // namespace solar
