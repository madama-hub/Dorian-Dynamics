# Where we left off

**Active** · Perihelion 0.4 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app` and press E. Drag the sliders, use the arrows or try 0.50 / 30°. Start orbit replaces the current timeline at 1×. Cancel preserves the run. ⌘S saves, ⌘O restores, F/S change speed, J rewinds. [Ellipse physics](Perihelion/experiments/01-solar-system/ELLIPSE.md) · [Controls](Perihelion/app/README.md) · [Structure](STRUCTURE.md) · [Design](Perihelion/DESIGN.md)

**Version control** · [0.3 on GitHub](https://github.com/madama-hub/Dorian-Dynamics/commit/417a3a23c18577662883c84ddd97cac6c3b4d991) verified on main before the 0.4 edits. This revision includes 0.4. Keep private notes, local instructions, snapshots, builds and generated output out of Git.

## Repeat on the configured Mac

Start in Dorian Dynamics. Quit the old app before installing a rebuilt copy. The final target regenerates the seven CSV files, manifest and two figures in `Perihelion/experiments/01-solar-system/outputs/`.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/ellipse_tests
Perihelion/build/scene_tests elements
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
cmake --build Perihelion/build --target demo01
```

## Evidence and limits

- Apple M1 Pro, Apple Clang 21, C++20 and Objective-C++ with AppKit and Core Graphics. CMake/CTest 4.5.1 and Matplotlib 3.11.2 run in the project-local Python 3.11 environment. The Finder app has a verified local ad hoc signature and needs no Python at runtime.
- All 16 tests passed in the working and clean `Perihelion/build/check-04` Release builds. Seven original CSVs still matched byte for byte. The installed bundle reports 0.4.0 with a verified local signature.
- Fixed 4:1 mass ratio and 100,000 km relative semimajor axis. Eccentricity 0–0.80, inclination 0–180°. The solver takes 4,000 steps for circles and 16,384 to 65,536 for ellipses. At 0.50 / 30°, 128 Kepler comparisons over one period gave maximum errors of 10,544.651 / 2,636.132 / 659.031 m at 4,096 / 8,192 / 16,384 steps. At 100 periods peak relative energy error was 3.997 × 10⁻⁷ and angular error at return −0.001318 rad. At 0.80 / 147° the 100-period return position error reached 352.315 km.
- Live Mac checks confirmed the editor, keyboard adjustments and Escape. Window automation later lost access during mouse and file-panel checks. The offscreen tests checked slider hit areas, bounds, presets, cancellation, applying settings and restart. Direct Mac file checks loaded the original `Five orbits.perihelion` at 21,157 and verified a 0.50 / 30° save, reload and replay at step 40,448. Snapshot format 2 saves both elements. Format 1 still opens.
- Limits remain two synthetic point masses, selected error checks, 100,000 nominal periods of history and no cross-platform replay guarantee. No external ephemerides or sustained display performance measurements.

## Next useful step

The next [physics benchmark](Perihelion/DESIGN.md#roadmap) generalizes gravity to three and more bodies. Start with a tilted rotating equilateral triangle, confirm force superposition and keep the two-body tests as regression checks.
