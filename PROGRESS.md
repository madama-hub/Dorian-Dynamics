# Where we left off

**Active** · Perihelion 0.8 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app`. The Moon view starts at 2 simulated days/s from JD 2451545.0 TDB. The inset follows the Earth–Moon center around the Sun. **M** returns to the pair, **E** gives Earth-relative vectors, **G** restores the inset. **I** and **0** change scale, **5** selects Mars. **F / S** change speed, **J** rewinds, **Space** pauses or resumes. **P** switches to the sandbox. [Controls](Perihelion/app/README.md) · [Physics and all 72 comparisons](Perihelion/experiments/01-solar-system/LUNAR.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.7](https://github.com/madama-hub/Dorian-Dynamics/commit/710af73520362745479a6ec2fbde4c7fa0623db1) was pushed to main and verified on GitHub under the configured author with no coauthor trailer. 0.8 is local. Preserve the JPL archives and control data. Keep private notes, snapshots, builds and generated output out of Git.

**Design** · [Stock vehicle study](Perihelion/design/KSP-STUDY.md) · [Engine architecture](Perihelion/engine/ARCHITECTURE.md) · [Interactive fuel exercise](Perihelion/design/feed-study.html). The [solar session](Perihelion/simulation/solar.hpp) implements the first milestone. Vehicles, powered flight and missions remain proposals.

## Repeat on the configured Mac

Start in Dorian Dynamics. The configured environment includes SciPy 1.17.1 for analysis only. For a fresh install follow the [environment setup](Perihelion/experiments/01-solar-system/README.md#run-on-this-mac). Quit any old copy before installation. The report target regenerates eight daily histories and `comparison.csv` in each of `Perihelion/experiments/01-solar-system/outputs/lunar/` and `outputs/solar/`.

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

- All 27 tests passed in both Release builds (`build` and `build/check-08`). All 24 rendered views matched byte for byte. Installed version 0.8.0 matched the built executable and passed signature verification. Live launch confirmed the Moon selected and the date advancing at the requested 2 d/s setting. A window change interrupted the manual shortcut check. The automated tests covered selection, camera, scale changes, relative vectors, speed, rewind and replay.
- The [ten-body catalogue](Perihelion/worlds/solar-system) replaces ID 3 with 399 and 301. Its reconstructed starting center missed by 0.0323 mm. Geometric ICRF states from DE441 and DE440 GM use the Solar System barycenter and TDB. The app receives only the starting instant. The stage 6 control still runs with `--baseline`.
- Stage 7 passed at 28.125 s. The largest last refinement was 760.43 m. Tightening DOP853 changed positions by at most 78.15 m. The two solvers differed by at most 252.82 m. At day 365 the Moon relative to Earth differed from Horizons by 19.45 km. The reconstructed center differed by 60.77 km compared with 56.23 km in 0.7. Accuracy past the first year is untested.
- `Perihelion/build/render_tests lunar-benchmark` rendered 3,600 paced frames offscreen at 1920 × 1080. The 95th percentile fell from 29.14 ms to 11.28 ms after caching and shading adjustments. Final measured rate was 2.00 d/s with 59.33 MiB peak process memory. The slowest frame took 71.75 ms.
- The separate `Perihelion/build/check-08/solar_time_tests limit` check passed through 224,409,600 steps in 76.97 s and replayed the final state exactly. The Solar System timeline stays in memory for up to 73,050 days. File snapshots apply to the sandbox. The close-up enlarges the markers and uses illustrative surfaces. No spacecraft or atmospheric model yet.

## Next useful step

Measure live window performance and replay a full exploration session including Earth, the Moon, Mars and rewind. Keep the world usable without a mission. Address persistent Solar System replay before the first spacecraft study.
