# Where we left off

**Active** · Perihelion 0.33.0 · Experiment 01 · Local source only

**Published** · Pushed [0.32 at dabfbe6](https://github.com/madama-hub/Dorian-Dynamics/commit/dabfbe6) to `origin main` with `git push origin main` under the configured author, with no coauthor trailer. The push reported `e1abcef..dabfbe6`. The installed bundle remains 0.32.

**0.33 changes** · Each tank has a damped liquid mode. Aircraft have three independent wheel contacts, suspension, steering, brake and tire dynamics, retraction, gear failure and rollout. The flight recorder covers input changes, propulsion, attitude, debris, orbital insertion and return. Mission 14 and aircraft flight 6 add their restart records. [Flight guide and future build commands](Perihelion/experiments/01-solar-system/REWIND.md) · [Code map](STRUCTURE.md) · [Save format](Perihelion/app/TIMELINE.md).

**Controls** · Aircraft V gear, hold B brakes, A/D steering. U inspects tank motion. Comma rewinds, period returns to latest, Space pauses or replays. The clock opens a scrubber. Take control or steer to branch. Save before abandoning a flight.

**Evidence** · No build, test, launch, installation or verification run for 0.33, at the owner's request. No new measured results. Tire loads, damping and slosh limits are provisional. The tracking station can advance past recorded pilot history and retains the last hardware across those gaps. Legacy saves have no earlier pilot history.

**Next** · When testing resumes, build the Mac target, revisit fixtures assuming fixed record lengths and instantaneous landing, and compare save, rewind and replay across gear contact, staging, insertion and RCS. Repeat the wheel and liquid tests at smaller steps. Keep private notes, saves and generated media out of commits.
