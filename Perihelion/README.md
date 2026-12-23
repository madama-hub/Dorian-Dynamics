# Perihelion

**0.25 · Build, launch and return in 3D on macOS**

Double-click **Perihelion.app** in this folder. The Moon starts moving at two simulated days per second from noon TDB on 1 January 2000. Watch the blue dot in the left panel as the Moon moves across the main view. The dot shows their shared center of mass orbiting the Sun. Perihelion runs offline.

### Fly a mission

[Fly the continuous mission](experiments/01-solar-system/CONTINUOUS-FLIGHT.md). To open the pad directly from this folder, run `open -n Perihelion.app --args --flight`.

- **W** opens vehicle assembly. Choose parts, counts, payload and stages. **A** changes staging mode. **Return** takes the design to the pad.
- **O** opens the configured launch directly. **Return** ignites the engines. **J** separates stages in flight. **A** controls guidance. **H** hides the instruments. **U** on a planet or the Moon inspects its solid surface.
- **V** opens the landing range. Try a guided hop with **Return**. Use **A** to toggle guidance, arrows to change throttle and tilt, and **R** to reset.
- The 3D view continues into orbital coast automatically. **D** then **Return** deorbits from the current position. **M** or **Return** in orbit commits the flight to the map. **Z** there returns to the 3D view.
- In flight, **B** previews an impulse. Choose a delay and velocity change. **Return** executes and pauses. Try **B**, **A** to circularize at apogee or **B**, **P** at perigee. **D** opens the capsule return exercise from a suitable low orbit.
- **Esc** backs out of an uncommitted exercise. Finishing a return removes the flight. Save before replacing a flight or changing recorded history.

[Follow the complete flight and inspect the physics](experiments/01-solar-system/FLIGHT.md). The launch, hop and atmospheric descent have separate local clocks. Save and rewind are available on the solar timeline. Snapshot compatibility for new maneuvers and launches awaits a dedicated pass.

### Put a spacecraft in orbit

1. Press **C** or click **Place spacecraft**. Time holds while you adjust altitude and inclination. Compare **1** (Low), **2** (Polar) and **3** (High). **Escape** cancels.
2. Press **Return** to start at the selected date. The default 400 km, 51.6° orbit takes about 33 seconds to watch at 168.75×. Drag to rotate and scroll to zoom. **T** hides the orbit guide.
3. Press **M** to see Earth and the Moon, then **C** to return to the probe. In the spacecraft map, **Return** goes to insertion and pauses. **N** lets you replace the orbit. Save first to preserve the old flight and any later history.

One unpowered probe feels gravity from all ten sources. [Work through the initial velocity and check one day of flight](experiments/01-solar-system/SPACECRAFT.md).

### Explore the Solar System

- **⌘S** saves a `.perihelion` file. Reopen with **⌘O** or double-click the saved file. It opens paused. **J** rewinds, **Latest** goes to the furthest recorded time, and **Space** resumes. [How replay works](app/TIMELINE.md#solar-system-snapshots-in-09)
- **L** turns the lunar camera toward the Sun. **K** lines up the Moon behind Earth. Earth becomes translucent during overlap, and the Moon stays labeled and selectable. Press **R** to return to the tilted view.
- Press **M** to frame the pair and select the Moon. **E** shows its position and velocity relative to Earth. **G** restores the overview. **4** selects Earth.
- Press **I** to see the inner planets and **0** for the full system. **1–9** select the Sun and planets. Drag to rotate, Shift-drag to pan and scroll to zoom. **R** resets the camera and **T** toggles the guides.
- **F / S** speed up or slow down. **J** rewinds. **Space** pauses or resumes. Drag the timeline to inspect history. In Moon, Inner and Full views, **Return** clears history, including any flight, and restarts in the current view.
- Read [the Earth–Moon walkthrough](experiments/01-solar-system/LUNAR.md) for the physics, enlarged markers and year-long measurements. The [nine-body baseline](experiments/01-solar-system/SOLAR.md) is available for comparison with `--baseline`.

## Orbit sandbox

Press **P** to switch between the Solar System and the synthetic sandbox. The inactive run waits in memory. The following editing and snapshot controls apply to the sandbox. Save a snapshot of each world you want to keep before restarting or quitting.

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

The 0.10 build passed its 35 tests. The 0.25 pass focused on `Perihelion/build/spacecraft_tests launch` and `ctest --test-dir Perihelion/build -R '^(continuous_flight|flight_controls)$' -V`. Run `ctest --test-dir Perihelion/build -R spacecraft -V` to repeat the flight checks and create `Perihelion/build/First-orbit.perihelion`. Run `cmake --build Perihelion/build --target solar_report` for the solar comparisons. Run `Perihelion/build/epoch01` to inspect the SI catalogue and `ctest --test-dir Perihelion/build -R 'lunar_|solar_' -V` to repeat the import and map checks. Run `Perihelion/build/nbody_tests` for the triangle and four-body checks, then `Perihelion/build/scene_tests many` for the insertion and replay tests. Run `Perihelion/build/ellipse_tests` for the numerical comparisons and `Perihelion/build/scene_tests elements` for snapshot compatibility and replay. The rendering tests write sample views including `sunward.png`, `behind-earth.png`, `lunar.png`, `insertion.png` and `gravity.png` into `Perihelion/build/`. To regenerate the three reference runs, error tables and plots, run the following command after the build. It replaces the generated files in `experiments/01-solar-system/outputs/`.

```sh
cmake --build Perihelion/build --target demo01
```

## Experiments

- [01 · Solar system](experiments/01-solar-system/README.md)
- [02 · The Roadster](experiments/02-roadster/README.md)
- [03 · Routes to Mars](experiments/03-mars-transfers/README.md)
- [05 · Three-body chaos](experiments/05-three-body/README.md)

[Full series](../README.md) · [Current progress](../PROGRESS.md)
