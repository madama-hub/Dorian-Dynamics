#pragma once

#include "catalogue.hpp"
#include <chrono>

namespace solar {
inline constexpr std::uint64_t day = 86400;

// Whole-step states only. The calendar, frame and ordered IDs come from the
// immutable catalogue, never from a camera or a number of objects on screen.
class Run {
public:
    explicit Run(std::uint32_t stepsPerDay, Model model = Model::resolved);
    void advanceTo(std::uint64_t step);
    const perihelion::Simulation& state() const { return current_; }
    std::uint32_t stepsPerDay() const { return perDay_; }
    double julianDate() const { return jdTDB + double(current_.steps())/perDay_; }
    const perihelion::Bodies& checkpoint(std::size_t elapsedDays) const {
        return daily_.at(elapsedDays);
    }

private:
    friend class Timeline;
    std::uint32_t perDay_;
    perihelion::Simulation current_;
    std::vector<perihelion::Bodies> daily_; // one per elapsed day from noon TDB
};

// Fractions are accumulated in integer ticks. Only whole states are published,
// so the clock, telemetry and markers always refer to the same instant.
class Timeline {
public:
    using Ticks = std::uint64_t;
    static constexpr unsigned perDay = 3072; // 28.125 s
    static constexpr Ticks ticksPerStep = 1'000'000'000;
    static constexpr Ticks limit = 73050ULL * perDay * ticksPerStep;
    static constexpr std::array rates{.125,.25,.5,1.,2.,4.,8.,16.,32.,64.,128.,256.,512.};

    const Run& run() const { return run_; }
    double rate() const { return rates[speed_]; } // model days per wall second
    double fraction() const { return latest_ ? double(now_)/latest_ : 0; }
    double days() const { return double(run_.state().steps())/perDay; }
    bool paused() const { return paused_; }
    bool reversing() const { return reverse_; }
    bool finished() const { return now_==limit; }
    bool atStart() const { return !now_; }
    void advance(std::chrono::nanoseconds elapsed);
    void changeSpeed(int direction);
    void toggle();
    void rewind();
    void seek(double fraction);
    void singleStep(int direction);
    void restart();
    Ticks currentTicks() const { return now_; }
    Ticks latestTicks() const { return latest_; }
    static Timeline restore(Ticks now, Ticks latest, double rate,
                            std::vector<perihelion::Bodies> daily);

private:
    Run run_{perDay};
    Ticks now_ = 0, latest_ = 0;
    int speed_ = 6;
    bool paused_ = false, reverse_ = false;
    void moveTo(Ticks target);
};
} // namespace solar
