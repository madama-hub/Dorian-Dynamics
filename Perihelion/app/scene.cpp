#include "scene.hpp"

#include <numbers>

namespace viewer {
namespace {
Points locations(const perihelion::Simulation& sim) {
    Points points;
    points.reserve(sim.bodies().size());
    for (const auto& b : sim.bodies()) points.push_back(b.position);
    return points;
}

// Require at least eight steps per local dynamical time and crossing time.
// A preview and a replay must stop at exactly the same state as live playback.
bool unresolved(const Bodies& bodies, double h) {
    const double window2 = (8*h)*(8*h);
    for (std::size_t i=0; i<bodies.size(); ++i) {
        for (std::size_t j=i+1; j<bodies.size(); ++j) {
            const Vec3 r=bodies[i].position-bodies[j].position;
            const Vec3 v=bodies[i].velocity-bodies[j].velocity;
            const double rr=dot(r,r);
            if (rr <= window2*dot(v,v) ||
                rr*std::sqrt(rr) <= window2*(bodies[i].mu+bodies[j].mu)) return true;
        }
    }
    return false;
}

bool stop(const perihelion::Simulation& sim) {
    return sim.bodies().size()>2 && unresolved(sim.bodies(),sim.step_seconds());
}
} // namespace

Insertion::Insertion(int n) {
    // Spread successive defaults around the original XY plane.
    value[angle]=(125+137*(n-2))%360;
    value[radius]+=30*(n-2);
    value[speed]-=35*(n-2);
    if (n>2) value[mass]=35;
}

Bodies Insertion::initialState(const Bodies& current) const {
    if (current.size()<2 || current.size()>=maxBodies) return {};
    for (int i=0; i<count; ++i)
        if (value[i]<minimum[i] || value[i]>maximum[i]) return {};
    const auto origin=barycenter(current);
    const double theta=value[angle]*std::numbers::pi/180.;
    const double i=value[tilt]*std::numbers::pi/180.;
    const Vec3 radial{std::cos(theta),std::sin(theta),0};
    const Vec3 tangent{-radial.y*std::cos(i),radial.x*std::cos(i),std::sin(i)};
    auto result=current;
    result.push_back({circle::mu2*(value[mass]/100.),
                      origin.position + (value[radius]*1e6)*radial,
                      origin.velocity + value[speed]*tangent});
    if (unresolved(result,circle::period/Playback::multiSteps)) return {};
    // Change the inertial frame once. Every old relative state survives.
    const auto frame=barycenter(result);
    for (auto& b : result) {
        b.position=b.position-frame.position;
        b.velocity=b.velocity-frame.velocity;
    }
    return result;
}

Playback::Playback(Bodies initial)
    : sim_(std::move(initial),circle::period/multiSteps) {
    static_assert(orbit%multiSteps==0);
    if (!multi() || count()>maxBodies) throw std::invalid_argument("Unsupported body count");
    history_.push_back(sim_);
    predictOrbit();
}

Playback Playback::restarted() const {
    return multi() ? Playback(history_.front().bodies()) : Playback(elements_);
}

bool Playback::encounter() const { return stop(sim_); }

Vec3 Playback::center(const Points& positions) const {
    double total=0;
    Vec3 sum{};
    for (int i=0; i<count(); ++i) {
        const double mu=sim_.bodies()[i].mu;
        total+=mu;
        sum=sum+mu*positions[i];
    }
    return (1/total)*sum;
}

double Playback::fitDistance() const {
    if (!multi()) return 2.55e8*(1+.9*elements_.eccentricity());
    const auto origin=barycenter(sim_.bodies());
    double farthest=0;
    for (const auto& b : sim_.bodies())
        farthest=std::max(farthest,norm(b.position-origin.position));
    return std::clamp(3.85*farthest,2.55e8,Camera::maxDistance);
}

Playback::Playback(Elements elements)
    : elements_(elements), sim_(elements.initialState(),circle::period/elements.stepsPerOrbit()) {
    if (orbit%stepsPerOrbit()) throw std::logic_error("Step does not fit the integer clock");
    history_.push_back(sim_);
    predictOrbit();
}

void Playback::predictOrbit() {
    // At the start of each window, use a private copy for the guide lines.
    auto forecast = history_.at(now_/orbit);
    const auto stepsPerOrbit = this->stepsPerOrbit();
    const int guideStride = this->guideStride();
    guide_.clear();
    guide_.reserve(stepsPerOrbit/guideStride + 1);
    for (int k = 0; k <= stepsPerOrbit; ++k) {
        if (k % guideStride == 0) {
            guide_.push_back(locations(forecast));
        }
        if (stop(forecast)) break;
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
        if (encounter()) break;
        sim_.step();
        if (sim_.steps() == history_.size()*stepsPerOrbit()) history_.push_back(sim_);
    }
    if (encounter()) {
        target=sim_.steps()*stepTicks();
        paused_=true;
        reverse_=false;
    }
    const bool changedOrbit = target/orbit != now_/orbit;
    now_ = target;
    latest_ = std::max(latest_,now_);
    if (changedOrbit) predictOrbit();
}

void Playback::advance(std::chrono::nanoseconds elapsed) {
    if (paused_ || elapsed.count() <= 0) return;
    const Ticks available = reverse_ ? now_ : endTime()-now_;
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
    paused_ = !paused_ || now_ == endTime() || encounter();
    reverse_ = false;
}

void Playback::playForward() {
    paused_ = now_ == endTime() || encounter();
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
    else moveTo(std::min(endTime(),(now_/tick+1)*tick));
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
    Points result=locations(sim_);
    const auto tick = stepTicks();
    if (now_%tick == 0) return result;
    auto next = sim_;
    next.step();
    const double t = double(now_%tick)/tick;
    for (int i = 0; i < count(); ++i) {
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

View Camera::view(double width, double height, const Points& bodies, Vec3 barycenter) const {
    const double ca = std::cos(azimuth), sa = std::sin(azimuth);
    const double ce = std::cos(elevation), se = std::sin(elevation);
    const Vec3 forward{-sa*ce, ca*ce, -se};
    const Vec3 horizontal{ca, sa, 0}, vertical{-sa*se, ca*se, ce};
    const double c = std::cos(roll), s = std::sin(roll);
    const Vec3 center = target ? bodies.at(target-1) : barycenter;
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
    distance = std::clamp(distance*std::exp(std::clamp(logarithmicChange,-2.,2.)), 2.0e7, maxDistance);
}

void Camera::focus(int body) {
    target = std::clamp(body,0,maxBodies);
    offset = {};
    distance = target == 1 ? 6.0e7 : target ? 4.4e7 : 2.55e8;
}
} // namespace viewer
