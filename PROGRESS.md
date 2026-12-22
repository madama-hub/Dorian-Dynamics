# Where we left off

**Active** · Perihelion 0.2 · Experiment 01 · 22 December 2026

**Ready on this Mac** · Open `Perihelion/Perihelion.app`. Drag to orbit, scroll to zoom, click either body to follow, press Space to pause or `R` to reset the camera. [Controls and camera walkthrough](Perihelion/app/README.md) · [Project structure](STRUCTURE.md) · [Physics](Perihelion/experiments/01-solar-system/WALKTHROUGH.md) · [Design](Perihelion/DESIGN.md)

## Repeat on the configured Mac

Start in Dorian Dynamics. Quit the old app before installing a rebuilt copy. The final target regenerates the seven CSV files, manifest and two figures in `Perihelion/experiments/01-solar-system/outputs/`.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
cmake --build Perihelion/build --target demo01
```

## Evidence and limits

- Apple M1 Pro, Apple Clang 21, C++20 and Objective-C++ with AppKit and Core Graphics. CMake/CTest 4.5.1 and Matplotlib 3.11.2 run in the project-local Python 3.11 environment. The Finder app has a verified local ad hoc signature and needs no Python at runtime.
- All nine tests passed, including a clean Release build in `Perihelion/build/check-02`. At step 4,000 the positions and velocities from 24, 60 and 120 Hz simulated display schedules exactly matched a headless run. The first interpolated midpoint for the secondary differed from a half-step integration by 24.674 m. Interpolation affects only the display.
- Checked the running app with camera drag, zoom in and out at paused step 40, body focus, reset, speed and restart. Inspected four offscreen views. Physical trackpad pinch and rotation remain untested. No sustained frame-rate measurement.
- [Benchmark results](Perihelion/experiments/01-solar-system/README.md#measured-results) reproduced all seven 0.1 CSVs byte for byte. One circular period with 1,000 / 2,000 / 4,000 fixed velocity Verlet steps gave relative-position errors of 8,268.216 / 2,067.077 / 516.771 m and orders 1.999984 and 1.999996. Worst peak relative energy error was 3.896 × 10⁻¹⁰.
- The system has two synthetic point masses. The surfaces are illustrative and enlarged. The viewer can run for many revolutions, but scientific validation covers one. No checkpointing, general many-body dynamics, real ephemerides or GPU simulation yet.

## Next useful step

For 0.3, extend the existing playback controls with snapshots and rewind. Compare a resumed run with uninterrupted integration at the same step. The [next physics benchmark](Perihelion/DESIGN.md#roadmap) is an inclined eccentric binary.

Build the explorable Solar System first. Later studies cover the Roadster, Mars transfers, booster catches, three-body chaos and a wind tunnel. Vector and Aether retain separate physical models.
