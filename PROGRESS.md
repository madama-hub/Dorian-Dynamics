# Where we left off

**Active** · Perihelion 0.3 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app`. F speeds up, S slows down, J rewinds and Space pauses or plays forward. Drag the timeline to seek. Save with ⌘S, load with ⌘O. `Perihelion/Five orbits.perihelion` is a local example. [Timeline and results](Perihelion/app/TIMELINE.md) · [Controls](Perihelion/app/README.md) · [Project guide](STRUCTURE.md) · [Design](Perihelion/DESIGN.md)

**Version control** · [0.2 on GitHub](https://github.com/madama-hub/Dorian-Dynamics/commit/5c8ae52495f5184e1f1fb2c90866a12402158df6) was verified on main before 0.3 work began. This revision includes 0.3. Snapshots, private notes, local collaboration instructions, build products, the app and generated data stay out of Git.

## Repeat on the configured Mac

Start in Dorian Dynamics. Quit the old app before installing a rebuilt copy. The final target regenerates the seven CSV files, manifest and two figures in `Perihelion/experiments/01-solar-system/outputs/`.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/scene_tests long
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
cmake --build Perihelion/build --target demo01
```

## Evidence and limits

- Apple M1 Pro, Apple Clang 21, C++20 and Objective-C++ with AppKit and Core Graphics. CMake/CTest 4.5.1 and Matplotlib 3.11.2 run in the project-local Python 3.11 environment. The Finder app has a verified local ad hoc signature and needs no Python at runtime.
- All 13 tests passed in the working and clean `Perihelion/build/check-03` Release builds. The seven 0.1 benchmark CSVs still matched byte for byte. [Original one-period results](Perihelion/experiments/01-solar-system/README.md#measured-results) show 516.771 m closing error at 4,000 velocity Verlet steps.
- Integer playback from 0.25× through 128× retains the 157.079633 s solver step. Each nominal period adds a checkpoint. Snapshots save history through the chosen time and reload paused. A rewind snapshot at step 14,300.5 matched the uninterrupted run after replay to 15,300.5. After 100 periods the restored and uninterrupted states agreed at step 400,000. Analytical relative-position errors were 51,677.076 and 12,919.303 m for 4,000 and 8,000 steps per period.
- Live checks covered 128× playback, S/F shortcuts, reverse, timeline dragging and Save/Open across a quit and relaunch. The bracket shortcut conflicted with zoom on the tested layout. Use S/F or the buttons. The example reopened at step 21,157 and rewound normally.
- Snapshot format 1 supports only the synthetic circular binary. History stops at 100,000 orbits. This is a storage bound. No long-term accuracy guarantee, cross-platform replay verification or sustained frame-rate measurement. No real ephemerides, mission events or general many-body integration yet.

## Next useful step

The [next physics benchmark](Perihelion/DESIGN.md#roadmap) is an inclined eccentric binary. Compare an independent Kepler solution with the integrator near periapsis, and repeat the replay checks when the new scenario is supported. Keep the Solar System explorable before adding missions.
