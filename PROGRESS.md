# Where we left off

**Active** · Perihelion 0.9 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app`. ⌘S saves the active run. ⌘O opens a snapshot paused. **J** rewinds, **Latest** goes to the furthest recorded time, **Space** plays. **L** faces the Sun in the lunar map. **K** puts the Moon behind translucent Earth, **R** restores the tilted view. **I** and **0** change scale, **M** returns to the pair, **P** switches to the sandbox. [Controls](Perihelion/app/README.md) · [Solar snapshots](Perihelion/app/TIMELINE.md#solar-system-snapshots-in-09) · [Physics](Perihelion/experiments/01-solar-system/LUNAR.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.8](https://github.com/madama-hub/Dorian-Dynamics/commit/289543f96152d966ab0a155a6f1d22ba05ad4186) was pushed to main and verified under the configured author with no coauthor trailer. 0.9 is local. Preserve the JPL archives and control data. Keep private notes, snapshots, builds and generated output out of Git.

**Design** · [Stock vehicle study](Perihelion/design/KSP-STUDY.md) · [Engine architecture](Perihelion/engine/ARCHITECTURE.md) · [Interactive fuel exercise](Perihelion/design/feed-study.html). The [solar session](Perihelion/simulation/solar.hpp) implements the first milestone. Vehicles, powered flight and missions remain proposals.

## Repeat on the configured Mac

Start in Dorian Dynamics. The configured environment includes SciPy 1.17.1 for analysis only. For a fresh install follow the [environment setup](Perihelion/experiments/01-solar-system/README.md#run-on-this-mac). Quit any old copy before installation. The report target regenerates eight daily histories and `comparison.csv` in each of `Perihelion/experiments/01-solar-system/outputs/lunar/` and `outputs/solar/`.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/epoch01
ctest --test-dir Perihelion/build -R 'solar_snapshot|solar_files|lunar_geometry' -V
cmake --build Perihelion/build --target solar_report
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
```

## Evidence and limits

- All 32 tests passed in both Release builds (`build` and `build/check-09`). All 30 generated views and six test snapshot files matched byte for byte. Installed version 0.9.0 matched the built executable and passed signature verification. The existing 0.8 window was left running to protect its in-memory run. Its old bundle was moved to `Perihelion/build/Previous-0.8.app`.
- Separate save and load processes reproduced the exact clock, positions, velocities and acceleration cache through step 1,160,228. Tests also cover corrupt files, independent sandbox sessions, background Sun tracking over 52 weeks, label attachment and both overlap directions. In a separate live test copy, cold launch restored step 870,475 with endpoint 1,146,576. The native ⌘S and ⌘O panels saved and restored a January 8 run and rewind reached January 5. The temporary test app was removed.
- `Perihelion/build/solar_snapshot_tests limit` saved 73,050 days in 35,065,373 bytes. Decoding took 71 ms excluding disk I/O. Rewind and replay matched at step 224,409,600. Snapshots are manual, open paused and save only the active world. Earlier sandbox formats retain their previous behavior.
- The ten-body model is unchanged. The solver uses geometric SSB/ICRF states from DE441 and DE440 GM at JD 2451545.0 TDB with 28.125 s steps. At 365 days the Moon relative to Earth differed from Horizons by 19.45 km. Accuracy beyond one year remains untested. The visual transparency is for enlarged markers and does not model eclipses.
- The 0.8 offscreen benchmark reached a 95th percentile of 11.28 ms at 1920 × 1080. Live display timing is still open.

## Next useful step

Measure live window performance during a repeatable camera path with save, quit, reopen and rewind. Keep the world usable without a mission before moving on to the first spacecraft study.
