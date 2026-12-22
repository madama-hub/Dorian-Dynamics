# Perihelion

**0.6 · Interactive gravity simulator for macOS**

Double-click **Perihelion.app** in this folder. The two bodies start moving immediately. Drag to rotate, scroll to zoom, Shift-drag to pan and click a body to follow it. Try Space to pause, `.` to advance one step and `R` to reset the view. Press `?` for help.

Press `P` for **Solar System**. The map shows [one fixed JPL epoch](experiments/01-solar-system/EPOCH.md) for the Sun and eight planetary systems. Choose **Inner** or **Full**, select a body and compare **SSB** with **Sun** in the vector panel. The circles show distances. Escape returns to your synthetic run. All reference data is included in the app and works offline.

Press `B` to **Add body**. Adjust mass, distance, azimuth, speed and tilt. **Add & run** keeps the existing relative motion and starts a fresh timeline with one more body. Repeat up to nine bodies. Save the previous run with ⌘S first if you want to keep it. Press `G` and select a body with `1` through `9` to see the contribution of each neighbor to its acceleration. Press `0` to return to the center of mass. [Try the experiment and check the math](experiments/01-solar-system/MUTUAL-GRAVITY.md).

Press `E` to open **Edit orbit** or **New binary**. The sliders cover eccentricity 0.00 to 0.80 and inclination 0° to 180°. The **0.50 / 30°** preset starts with the bodies 50,000 km apart. **Start orbit** creates a fresh timeline at periapsis. Cancel or Escape keeps your previous run. Save before editing to preserve the old timeline on disk. [Read the derivation and measured errors](experiments/01-solar-system/ELLIPSE.md).

Press `F` for faster playback or `S` for slower, from 0.25× to 128×. Press `J` to rewind. Drag the timeline to seek without clearing history. Use ⌘S to save the run, then ⌘O to open a `.perihelion` file. Opening replaces the session and pauses at the saved instant. The camera, speed, orbital settings and earlier checkpoints are restored. Older 0.3 snapshots open with the original circular settings.

[Timeline and snapshot walkthrough](app/TIMELINE.md) · [Controls and camera mathematics](app/README.md) · [Detailed project tour](../STRUCTURE.md) · [Design and roadmap](DESIGN.md)

The [C++ engine](engine/README.md) advances the same synthetic binary in the Mac app and the [command-line experiment](experiments/01-solar-system/README.md). The default run shares its initial conditions with the circular benchmark. The editor uses [ellipse.hpp](experiments/01-solar-system/ellipse.hpp) to construct new starting states. The viewer computes positions as you watch. The experiment exports numerical states for Python to compare with the [exact solution](experiments/01-solar-system/WALKTHROUGH.md). The [benchmark](experiments/01-solar-system/BENCHMARK.md) describes the thresholds.

Each point mass feels the gravity of every other body. The app starts with a synthetic binary. The camera moves through three dimensions. Body sizes and surface features are illustrative. The next stages lead toward an explorable Solar System with a choice of missions.

## Build and test on this Mac

The Finder copy runs without Python or Terminal. To rebuild after a source edit, quit the running copy and start in **Dorian Dynamics**, one directory above this file. The existing project environment has the required tools. For another checkout, first follow the [environment setup](experiments/01-solar-system/README.md#run-on-this-mac).

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
```

CMake builds a local app bundle and gives it an ad hoc signature. The install step copies it from `build/` to this folder. It stays local to the project. This version uses Apple's AppKit and Core Graphics for the Mac interface and C++ for the solver, camera and sphere shading.

All 22 tests passed on this Mac. Run `Perihelion/build/epoch01` to inspect the SI catalogue and `ctest --test-dir Perihelion/build -R solar_ -V` to repeat the import and map checks. Run `Perihelion/build/nbody_tests` for the triangle and four-body checks, then `Perihelion/build/scene_tests many` for the insertion and replay tests. Run `Perihelion/build/ellipse_tests` for the numerical comparisons and `Perihelion/build/scene_tests elements` for snapshot compatibility and replay. The rendering tests write sample views including `insertion.png` and `gravity.png` into `Perihelion/build/`. To regenerate the three reference runs, error tables and plots, run the following command after the build. It replaces the generated files in `experiments/01-solar-system/outputs/`.

```sh
cmake --build Perihelion/build --target demo01
```

## Experiments

- [01 · Solar system](experiments/01-solar-system/README.md)
- [02 · The Roadster](experiments/02-roadster/README.md)
- [03 · Routes to Mars](experiments/03-mars-transfers/README.md)
- [05 · Three-body chaos](experiments/05-three-body/README.md)

[Full series](../README.md) · [Current progress](../PROGRESS.md)
