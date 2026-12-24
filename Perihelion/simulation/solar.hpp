#pragma once

#include "flight.hpp"
#include <optional>
#include <chrono>

namespace solar {
inline constexpr std::uint64_t day = 86400;

// Whole-step states only. The calendar, frame and ordered IDs come from the
// immutable catalogue, never from a camera or a number of objects on screen.
class Run {
public:
    explicit Run(std::uint32_t stepsPerDay, Model model = Model::resolved);
    void advanceTo(std::uint64_t step);
    const std::optional<Flight>& flight() const { return flight_; }
    bool inFlight() const { return flight_ && current_.steps()>=flight_->insertion; }
    const perihelion::Simulation& state() const { return current_; }
    std::uint32_t stepsPerDay() const { return perDay_; }
    double julianDate() const { return jdTDB + double(current_.steps())/perDay_; }
    const perihelion::Bodies& checkpoint(std::size_t elapsedDays) const {
        return daily_.at(elapsedDays);
    }

private:
    friend class Timeline;
    std::optional<Flight> flight_;
    std::uint32_t perDay_;
    perihelion::Simulation current_;
    std::vector<perihelion::Bodies> daily_; // one per elapsed day from noon TDB
};

// Only whole world states are published. The flight view alone can sample
// the fractional playhead with a temporary coast for smooth motion.
class Timeline {
public:
    using Ticks = std::uint64_t;
    static constexpr unsigned perDay = 3072; // 28.125 s
    static constexpr Ticks ticksPerStep = 1'000'000'000;
    static constexpr Ticks limit = 73050ULL * perDay * ticksPerStep;
    // Every rate times perDay must be an integer number of steps per second.
    static constexpr int solarMinimum=7;
    static constexpr std::array rates{1./1024,1./512,1./256,1./128,1./64,1./32,1./16,.125,.25,.5,1.,2.,4.,8.,16.,32.,64.,128.,256.,512.};

    void place(Orbit orbit);
    bool insertLaunch(perihelion::Tracer state, Ticks steps, int inclination=0, bool rotating=false);
    bool finishReturn(double elapsedSeconds);
    void removeFlight();
    void seekInsertion();
    CoastArc forecast() const;
    Prediction predict(Maneuver maneuver) const;
    std::optional<Maneuver> circularizeAtApsis(bool apogee) const;
    bool execute(Maneuver maneuver);
    bool pulse(perihelion::Vec3 inertialDeltaV,perihelion::Vec3 referenceShift={}); // m/s, Earth-relative ICRF at the current tick
    perihelion::Tracer displayCraft() const;
    double flightSeconds() const {
        return double(now_)/ticksPerStep*run_.state().step_seconds();
    }
    double minimumRate() const { return run_.flight_ ? rates.front() : rates[solarMinimum]; }
    const Run& run() const { return run_; }
    double rate() const { return rates[speed_]; } // model days per wall second
    double fraction() const { return latest_ ? double(now_)/latest_ : 0; }
    double days() const { return double(run_.state().steps())/perDay; }
    bool paused() const { return paused_; }
    bool reversing() const { return reverse_; }
    bool finished() const { return now_==limit; }
    bool atStart() const { return !now_; }
    void advance(std::chrono::nanoseconds elapsed);
    // Physical duration in nanoseconds for the continuous flight view.
    void advanceFlight(std::chrono::nanoseconds simulationTime, Ticks& remainder);
    void changeSpeed(int direction);
    void toggle();
    void rewind();
    void seek(double fraction);
    void singleStep(int direction);
    void restart();
    Ticks currentTicks() const { return now_; }
    Ticks latestTicks() const { return latest_; }
    // Synchronize an independent coasting tracer with the world clock,
    // including forward samples beyond the last previously viewed instant.
    void sampleAt(Ticks target) {
        moveTo(target<limit?target:limit);
        paused_=true;
        reverse_=false;
    }
    void seekTicksExact(Ticks target) {
        moveTo(target<latest_?target:latest_);
        paused_=true;
        reverse_=false;
    }
    void discardFuture() {
        if (run_.inFlight() && now_<latest_) branchFlight();
    }
    static Timeline restore(Ticks now, Ticks latest, double rate,
                            std::vector<perihelion::Bodies> daily, std::optional<Flight> flight = {});

private:
    Run run_{perDay};
    Ticks now_ = 0, latest_ = 0;
    int speed_ = solarMinimum+6;
    bool paused_ = false, reverse_ = false;
    void branchFlight();
    Ticks planningFraction() const;
    void moveTo(Ticks target);
};
} // namespace solar
