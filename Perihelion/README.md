# Perihelion

**0.7 · Interactive Solar System for macOS**

Double-click **Perihelion.app** in this folder. The planets are already moving. The run starts from [JPL data](experiments/01-solar-system/EPOCH.md) at noon TDB on 1 January 2000. It works offline.

- **F / S** speed up or slow down. **J** rewinds. **Space** pauses or resumes. Drag the timeline to inspect history. Return restarts from the epoch.
- **0** fits the full system. **I** fits the inner planets. Drag to rotate, Shift-drag to pan, scroll to zoom and press **R** to reset the camera.
- Use **1–9** or click a planet to select it. Press **G** for live position and velocity, **B** for the barycentric origin and **H** for the Sun. **T** toggles the thin orbital guides and bright past trajectories.
- The [year-long comparison](experiments/01-solar-system/SOLAR.md) explains the 28.125 s integration step, daily checkpoints and all 54 comparisons with JPL. Earth and its Moon share one marker and mass.

## Orbit sandbox

Press **P** to switch between the Solar System and the synthetic sandbox. The inactive run waits in memory. The following editing and snapshot controls apply to the sandbox. Solar history lasts until restart or quit.

Press `B` to **Add body**. Adjust mass, distance, azimuth, speed and tilt. **Add & run** keeps the existing relative motion and starts a fresh timeline with one more body. Repeat up to nine bodies. Save the previous run with ⌘S first if you want to keep it. Press `G` and select a body with `1` through `9` to see the contribution of each neighbor to its acceleration. Press `0` to return to the center of mass. [Try the experiment and check the math](experiments/01-solar-system/MUTUAL-GRAVITY.md).

Press `E` to open **Edit orbit** or **New binary**. The sliders cover eccentricity 0.00 to 0.80 and inclination 0° to 180°. The **0.50 / 30°** preset starts with the bodies 50,000 km apart. **Start orbit** creates a fresh timeline at periapsis. Cancel or Escape keeps your previous run. Save before editing to preserve the old timeline on disk. [Read the derivation and measured errors](experiments/01-solar-system/ELLIPSE.md).

Press `F` for faster playback or `S` for slower, from 0.25× to 128×. Press `J` to rewind. Drag the timeline to seek without clearing history. Use ⌘S to save the run, then ⌘O to open a `.perihelion` file. Opening replaces the session and pauses at the saved instant. The camera, speed, orbital settings and earlier checkpoints are restored. Older 0.3 snapshots open with the original circular settings.

[Timeline and snapshot walkthrough](app/TIMELINE.md) · [Controls and camera mathematics](app/README.md) · [Detailed project tour](../STRUCTURE.md) · [Design and roadmap](DESIGN.md)

The [C++ engine](engine/README.md) advances the same synthetic binary in the Mac app and the [command-line experiment](experiments/01-solar-system/README.md). The default run shares its initial conditions with the circular benchmark. The editor uses [ellipse.hpp](experiments/01-solar-system/ellipse.hpp) to construct new starting states. The viewer computes positions as you watch. The experiment exports numerical states for Python to compare with the [exact solution](experiments/01-solar-system/WALKTHROUGH.md). The [benchmark](experiments/01-solar-system/BENCHMARK.md) describes the thresholds.

**Design notes** · [Explore a fuel and staging example](design/feed-study.html) · [Study the stock vehicle files](design/KSP-STUDY.md) · [Read the engine architecture proposal](engine/ARCHITECTURE.md)

## Build and test on this Mac

The Finder copy runs without Python or Terminal. To rebuild after a source edit, quit the running copy and start in **Dorian Dynamics**, one directory above this file. The existing project environment has the required tools. For another checkout, first follow the [environment setup](experiments/01-solar-system/README.md#run-on-this-mac).

```sh
source Perihelion/.venv/bin/activate
uv pip install --no-cache --python Perihelion/.venv/bin/python -r Perihelion/requirements.txt
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
```

CMake builds a local app bundle and gives it an ad hoc signature. The install step copies it from `build/` to this folder. It stays local to the project. This version uses Apple's AppKit and Core Graphics for the Mac interface and C++ for the solver, camera and sphere shading.

All 24 tests passed on this Mac. Run `cmake --build Perihelion/build --target solar_report` for the solar comparisons. Run `Perihelion/build/epoch01` to inspect the SI catalogue and `ctest --test-dir Perihelion/build -R solar_ -V` to repeat the import and map checks. Run `Perihelion/build/nbody_tests` for the triangle and four-body checks, then `Perihelion/build/scene_tests many` for the insertion and replay tests. Run `Perihelion/build/ellipse_tests` for the numerical comparisons and `Perihelion/build/scene_tests elements` for snapshot compatibility and replay. The rendering tests write sample views including `insertion.png` and `gravity.png` into `Perihelion/build/`. To regenerate the three reference runs, error tables and plots, run the following command after the build. It replaces the generated files in `experiments/01-solar-system/outputs/`.

```sh
cmake --build Perihelion/build --target demo01
```

## Experiments

- [01 · Solar system](experiments/01-solar-system/README.md)
- [02 · The Roadster](experiments/02-roadster/README.md)
- [03 · Routes to Mars](experiments/03-mars-transfers/README.md)
- [05 · Three-body chaos](experiments/05-three-body/README.md)

[Full series](../README.md) · [Current progress](../PROGRESS.md)
