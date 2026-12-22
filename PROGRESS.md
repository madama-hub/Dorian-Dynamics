# Where we left off

**Active** · Perihelion 0.5 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app` and press B. Set mass, distance, azimuth, speed and tilt, then choose Add & run. Each addition starts a new timeline from the last completed step. Save the previous one with ⌘S first. G toggles acceleration arrows. Click a body or use 1–9 for its individual pulls, 0 to center, J to rewind and E for a fresh binary. [Worked example and errors](Perihelion/experiments/01-solar-system/MUTUAL-GRAVITY.md) · [Controls](Perihelion/app/README.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · This revision adds mutual gravity after [0.4](https://github.com/madama-hub/Dorian-Dynamics/commit/5ce599f90e88ff6a4341e10fc298df92f2f7e016). Keep private notes, local instructions, snapshots, builds and generated output out of Git.

## Repeat on the configured Mac

Start in Dorian Dynamics. Quit the old app before installing a rebuilt copy. The final target regenerates the seven CSV files, manifest and two figures in `Perihelion/experiments/01-solar-system/outputs/`.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/nbody_tests
Perihelion/build/scene_tests many
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
cmake --build Perihelion/build --target demo01
```

## Evidence and limits

- Apple M1 Pro, Apple Clang 21, C++20 and Objective-C++ with AppKit and Core Graphics. CMake/CTest 4.5.1 and Matplotlib 3.11.2 run in the project-local Python 3.11 environment. The Finder app has a verified local ad hoc signature and needs no Python at runtime.
- All 19 tests passed in the working and clean `Perihelion/build/check-05-final` Release builds. An initial comparison caught signed zeros in the binary acceleration export. After preserving their signs, `shasum -a 256 -c Perihelion/build/first-run.sha256` verified all seven CSVs byte for byte. The installed bundle reported 0.5.0 and passed signature verification.
- Every pair contributes to both bodies at one time. A tilted equilateral triangle of side 100,000 km gave maximum vertex errors of 4,987.87, 1,246.98 and 311.746 m at 1,000, 2,000 and 4,000 steps. Order was 2.00. The worst scaled acceleration difference for 24 orderings of four unequal bodies was 1.506 × 10⁻¹⁶.
- In the app, three to nine bodies use fixed steps of 39.27 s. For the default insertion at circular step zero, maximum differences between successive resolutions through the first 16,000 steps were 2,615 m and 654 m. These are convergence measurements. Arbitrary systems have no comparable accuracy guarantee.
- The installed Mac app accepted keyboard adjustments, third and fourth bodies, focus, 2× playback, rewind and centering. The offscreen app tests checked mouse targets, slider limits, invalid placement, cancel, restart and a four-body file round trip. A three-body format 3 snapshot at step 39,665.5 replayed exactly through step 54,665. A nine-body round trip and older binary formats passed too.
- Limits include synthetic point masses, tangential insertion, enlarged display sizes and 4,000 windows of multi-body history. The guard pauses at under-resolved encounters and permits rewind. No collision model, real ephemerides, cross-platform replay guarantee or sustained display benchmark.

## Next useful step

Stage 5 of the roadmap introduces a small frozen real-data example with explicit epoch, time scale, origin, axes, units, IDs and mass provenance. Validate conversions and reject mismatched inputs before attempting a Solar System run.
