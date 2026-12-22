# Where we left off

**Active** · Perihelion 0.7 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app`. The moving Solar System starts at 8 simulated days/s from JD 2451545.0 TDB. F and S change speed, J rewinds, Space pauses or resumes, and the timeline seeks through recorded time. Use 0 / I for full / inner, 1–9 to select, G for vectors and T for orbital guides. P switches to the sandbox and back. [Controls](Perihelion/app/README.md) · [Physics and 54 comparisons](Perihelion/experiments/01-solar-system/SOLAR.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.5 mutual gravity](https://github.com/madama-hub/Dorian-Dynamics/commit/9c07854fad4c507437b44be46e6da01629b08f44) and [0.6 Solar System reference](https://github.com/madama-hub/Dorian-Dynamics/commit/7548fb2fc05262c43f90091cf2e3bbc907e4e8c4) are on main. Preserve the small JPL archives and control data. Keep private notes, snapshots, builds and generated output out of Git.

**Design** · [Stock vehicle study](Perihelion/design/KSP-STUDY.md) · [Engine architecture](Perihelion/engine/ARCHITECTURE.md) · [Interactive fuel exercise](Perihelion/design/feed-study.html). The [solar session](Perihelion/simulation/solar.hpp) implements the first milestone. Vehicles, powered flight and missions remain proposals.

## Repeat on the configured Mac

Start in Dorian Dynamics. The configured environment includes SciPy 1.17.1 for analysis only. For a fresh install follow the [environment setup](Perihelion/experiments/01-solar-system/README.md#run-on-this-mac). Quit any old copy before installation. The report target regenerates eight daily histories and `comparison.csv` in `Perihelion/experiments/01-solar-system/outputs/solar/`.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/epoch01
cmake --build Perihelion/build --target solar_report
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
```

## Evidence and limits

- All 24 tests passed in both Release builds (`build` and `build/check-07`). All 19 rendered views matched between builds and the clean build reproduced all seven 0.1 CSVs byte for byte. Installed version 0.7.0 matched the built executable and passed signature verification.
- Live checks covered 8 → 32 → 16 d/s, Neptune, rewind, pause, dragging to 27 January 2000, Sun-relative vectors, preserving the date across a sandbox visit, and restart. Dedicated checks matched direct integration at simulated 24, 60 and 120 Hz. The separate `Perihelion/build/solar_time_tests limit` check passed through 224,409,600 steps and replayed the final state exactly. Solar history is memory-only, capped at 73,050 days. File snapshots still apply to the sandbox. Sustained frame performance remains unmeasured.
- The [catalogue](Perihelion/worlds/solar-system) and external [comparison archive](Perihelion/experiments/01-solar-system/reference/year-v1) use SSB, geometric ICRF, TDB, DE441 states and DE440 GM. Only the starting epoch reaches the simulator. The Sun moves. Body 3 includes Earth and Moon.
- Stage 6 passed at 28.125 s. Across 54 comparisons, the largest final refinement was 760.35 m. Tightening DOP853 changed positions by at most 9.33 m. The final Verlet and DOP853 trajectories differed by at most 252.85 m. At day 365 the largest JPL position discrepancy was Venus at 98.55 km. Earth–Moon differed by 56.23 km. Accuracy beyond 365 days has not been checked.

## Next useful step

Stage 7 replaces the aggregate 3 with 399 and 301. Check their reconstructed barycenter against 3, compare independent Earth and Moon trajectories with held-out dates, refine the grid and add a view at lunar distances. Keep a mission-free world. No spacecraft or atmospheric model yet.
