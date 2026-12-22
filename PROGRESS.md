# Where we left off

**Active** · Perihelion 0.6 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app` and press P. Inspect the Sun and eight planetary systems at JD 2451545.0 TDB. Select with 1–9, compare SSB and Sun coordinates, press I for inner or 0 for full view, then Escape to return to the synthetic simulation. B adds a body there. [Epoch walkthrough](Perihelion/experiments/01-solar-system/EPOCH.md) · [Controls](Perihelion/app/README.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · This revision adds the 0.6 Solar System reference after [0.5 mutual gravity](https://github.com/madama-hub/Dorian-Dynamics/commit/9c07854fad4c507437b44be46e6da01629b08f44). Preserve the small versioned JPL archives and control data. Keep private notes, local instructions, snapshots, builds and generated output out of Git.

## Repeat on the configured Mac

Start in Dorian Dynamics. Quit the old app before installing a rebuilt copy. The final target regenerates the seven CSV files, manifest and two figures in `Perihelion/experiments/01-solar-system/outputs/`.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/epoch01
ctest --test-dir Perihelion/build -R solar_ -V
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
cmake --build Perihelion/build --target demo01
```

## Evidence and limits

- Apple M1 Pro, Apple Clang 21, C++20 and Objective-C++ with AppKit and Core Graphics. CMake/CTest 4.5.1 and Matplotlib 3.11.2 run in the project-local Python 3.11 environment. The Finder app has a verified local ad hoc signature and needs no Python at runtime.
- All 22 tests passed in the working and clean `Perihelion/build/check-06` Release builds. `shasum -a 256 -c Perihelion/build/first-run.sha256` verified the seven original binary CSVs byte for byte. Installed version 0.6.0 passed signature verification and matched the working build executable.
- The [shared catalogue](Perihelion/worlds/solar-system) checks requests, raw files, units, target numbers, geometric ICRF axes, SSB origin, TDB epoch and GM. DE441 supplies positions and velocities. The NAIF DE440 kernel supplies GM. Mercury and Venus requests 1 and 2 returned 199 and 299. Both IDs are retained and corresponding GM pairs agree. ID 3 includes both Earth and Moon.
- The largest relative round-trip errors for position, velocity and GM were 7.00545 × 10⁻¹⁷, 6.41523 × 10⁻¹⁷ and 8.62879 × 10⁻¹⁷. The same-date Sun-relative Earth–Moon query agreed within 4.38 × 10⁻⁵ m and 1.51 × 10⁻¹² m/s. All 20 invalid fixtures were rejected. No later dates were fetched.
- Live checks covered P, switching scales, Neptune, Mars, changing the origin, wheel zoom and reset. Escape restored the paused secondary at step 598. Automated rendering also verified that a rewinding three-body session survives. The reference is fixed. The [0.5 sandbox](Perihelion/experiments/01-solar-system/MUTUAL-GRAVITY.md) still supports 2–9 synthetic point masses with rewind and save. No collision model or sustained display benchmark.
- Before publication, separate Release builds of the 0.5 and 0.6 source trees passed 19 and 22 tests respectively. All 14 views for 0.5 and 17 for 0.6 matched their saved rendering tests byte for byte. Both reproduced the seven original CSVs.

## Direction for later work

Build toward a playable scientific spaceflight game. The player should design a vehicle, plan a flight, execute it and compare attempts with the same physics used for analysis. [Mars example and design goals](Perihelion/DESIGN.md#how-missions-should-play). Spacecraft construction and flight are future features.

## Next useful step

Stage 6 starts from `solar::initialState()` in the original SSB frame. Keep the Sun free. Test 3,600, 1,800 and 900 s steps and refine further against the 1 km numerical target. Independently cross-check with DOP853. Keep the six later dates for comparison only, report all 54 residuals, and add an astronomical playback clock to the map.
