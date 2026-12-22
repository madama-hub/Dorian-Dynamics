#include "solar.hpp"

#include <algorithm>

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
} // namespace solar
