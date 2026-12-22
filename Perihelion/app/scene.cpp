#include "scene.hpp"

#include <numbers>

namespace viewer {
Playback::Playback(Elements elements)
    : elements_(elements), sim_(elements.initialState(),circle::period/elements.stepsPerOrbit()) {
    if (orbit%stepsPerOrbit()) throw std::logic_error("Step does not fit the integer clock");
    history_.push_back(sim_);
    predictOrbit();
}

void Playback::predictOrbit() {
    // At the start of each revolution, use a private copy for the guide lines.
    auto forecast = history_.at(now_/orbit);
    const auto stepsPerOrbit = this->stepsPerOrbit();
    const int guideStride = stepsPerOrbit==4000 ? 5 : stepsPerOrbit/1024;
    guide_.clear();
    guide_.reserve(stepsPerOrbit/guideStride + 1);
    for (int k = 0; k <= stepsPerOrbit; ++k) {
        if (k % guideStride == 0) {
            guide_.push_back({forecast.bodies()[0].position, forecast.bodies()[1].position});
        }
        if (k < stepsPerOrbit) forecast.step();
    }
}

void Playback::moveTo(Ticks target) {
    const auto index = target/orbit;
    const auto step = target/stepTicks();
    // Restore the nearest earlier checkpoint when going backward or jumping
    // over a known interval. All integration, including rewind, runs forward.
    const auto& anchor = history_[std::min<std::size_t>(index,history_.size()-1)];
    if (sim_.steps() > step || sim_.steps() < anchor.steps()) sim_ = anchor;
    while (sim_.steps() < step) {
        sim_.step();
        if (sim_.steps() == history_.size()*stepsPerOrbit()) history_.push_back(sim_);
    }
    const bool changedOrbit = index != now_/orbit;
    now_ = target;
    latest_ = std::max(latest_,now_);
    if (changedOrbit) predictOrbit();
}

void Playback::advance(std::chrono::nanoseconds elapsed) {
    if (paused_ || elapsed.count() <= 0) return;
    const Ticks available = reverse_ ? now_ : limit-now_;
    const Ticks rate = rates[speed_];
    const Ticks ns = elapsed.count();
    const Ticks amount = ns > available/rate ? available : ns*rate;
    moveTo(reverse_ ? now_-amount : now_+amount);
    if (amount == available) {
        paused_ = true;
        reverse_ = false;
    }
}

void Playback::toggle() {
    paused_ = !paused_ || now_ == limit;
    reverse_ = false;
}

void Playback::playForward() {
    paused_ = now_ == limit;
    reverse_ = false;
}

void Playback::rewind() {
    paused_ = reverse_ || now_ == 0;
    reverse_ = !paused_;
}

void Playback::singleStep(int direction) {
    paused_ = true;
    reverse_ = false;
    const auto tick = stepTicks();
    if (direction < 0) moveTo(now_ ? (now_-1)/tick*tick : 0);
    else moveTo(std::min(limit,(now_/tick+1)*tick));
}

void Playback::seek(double fraction) {
    if (!std::isfinite(fraction)) return;
    paused_ = true;
    reverse_ = false;
    if (fraction <= 0) moveTo(0);
    else if (fraction >= 1) moveTo(latest_);
    else moveTo(std::min(latest_,Ticks(std::llround(fraction*latest_))));
}

Points Playback::positions() const {
    const auto& b = sim_.bodies();
    Points result{b[0].position, b[1].position};
    const auto tick = stepTicks();
    if (now_%tick == 0) return result;
    auto next = sim_;
    next.step();
    const double t = double(now_%tick)/tick;
    for (int i = 0; i < 2; ++i) {
        result[i] = result[i] + t*(next.bodies()[i].position - result[i]);
    }
    return result;
}

Pixel View::project(Vec3 point) const {
    const Vec3 v = point - eye;
    const double depth = dot(v,forward);
    if (depth <= 0) return {0, 0, depth};
    return {cx + focal*dot(v,right)/depth, cy + focal*dot(v,up)/depth, depth};
}

Vec3 View::ray(double x, double y) const {
    Vec3 r = forward + ((x-cx)/focal)*right + ((y-cy)/focal)*up;
    return (1.0/norm(r))*r;
}

View Camera::view(double width, double height, const Points& bodies) const {
    const double ca = std::cos(azimuth), sa = std::sin(azimuth);
    const double ce = std::cos(elevation), se = std::sin(elevation);
    const Vec3 forward{-sa*ce, ca*ce, -se};
    const Vec3 horizontal{ca, sa, 0}, vertical{-sa*se, ca*se, ce};
    const double c = std::cos(roll), s = std::sin(roll);
    const Vec3 center = target ? bodies[target-1] : 0.8*bodies[0] + 0.2*bodies[1];
    return {center + offset - distance*forward,
            c*horizontal - s*vertical, s*horizontal + c*vertical, forward,
            width*0.5, height*(target ? 0.5 : 0.555), 1.65*std::min(height,width/1.35)};
}

void Camera::orbit(double dx, double dy) {
    azimuth = std::remainder(azimuth - dx*0.006, 2*std::numbers::pi);
    elevation = std::clamp(elevation - dy*0.006, -std::numbers::pi/2, std::numbers::pi/2);
}

void Camera::pan(double dx, double dy, const View& view) {
    offset = offset - (distance/view.focal)*(dx*view.right + dy*view.up);
}

void Camera::zoom(double logarithmicChange) {
    distance = std::clamp(distance*std::exp(std::clamp(logarithmicChange,-2.,2.)), 2.0e7, 1.5e9);
}

void Camera::focus(int body) {
    target = std::clamp(body,0,2);
    offset = {};
    distance = target == 1 ? 6.0e7 : target == 2 ? 4.4e7 : 2.55e8;
}
} // namespace viewer
