# Where we left off

**Active** · Perihelion 0.27.0 · Sage Flats Space Center · Experiment 01

**On this Mac** · `open -n Perihelion/Perihelion.app`. Click a building or press **W** for rocket assembly, **A** for aircraft or **M** for tracking. In a hangar, press **Return** twice to roll out and launch. **⌘S** saves a design or flight. **⌘O** opens it. Recovery on normal quit remains available. In flight **M** toggles the live trajectory. **K** in orbit keeps the flight on the solar timeline. **B** keeps it and opens maneuver planning. **Esc** exits the map first, then discards an uncommitted flight. Synthetic exercises are outside the spaceflight interface.

[Flight lesson and measured results](Perihelion/experiments/01-solar-system/SPACE-CENTER.md) · [Restart](Perihelion/app/TIMELINE.md) · [Controls](Perihelion/app/README.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.16–0.25](https://github.com/madama-hub/Dorian-Dynamics/commit/8ee7779ec8225ae446e04ef7c265549143031d2d) was pushed to main. This revision includes 0.26, the graphics pass and 0.27. Keep private notes, personal saves and generated output outside Git.

## Repeat from Dorian Dynamics

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target PerihelionApp center_tests aircraft_tests resume_tests render_tests spacecraft_tests
ctest --test-dir Perihelion/build -R '^(aircraft_dynamics|space_center|resume_write|resume_reopen|solar_files|snapshot_file|spacecraft_map|spacecraft_dynamics|flight_controls|continuous_flight|solar_map|lunar_map)$' --output-on-failure
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict Perihelion/Perihelion.app
```

## Evidence and limits

- All 12 focused checks passed. The offscreen space center test checked the buildings and cards, designs, takeoff, save and exact continuation, switching maps during ascent, reopening on the map, insertion with the map open and explicit commit. A separate Metal run in `Perihelion/build/hangars` used `../center_tests legacy.perirocket ../metal-look/Low-Earth-orbit.perihelion` and imported both 0.26 files. Inspected full and compact renders. Signed 0.27.0 verified and launched. Previous bundle in `Perihelion/build/Previous-0.26-graphics.app`. No full regression or manual Finder walkthrough.
- At 30 s of default guided takeoff the 120, 240 and 480 Hz results differed in forward distance by 9.02 cm then 4.50 cm. The 120 Hz app uses a local flat runway and a point mass. The map shows a gravity-only coast estimate. Aircraft stay local. Attachments are fixed. The Survey and Cargo modules add mass and geometry. No science activities or deployment yet.
- 0.26 introduced portable designs, flight recovery on normal quit, procedural clouds, projected shadows and new vehicle lighting. The previous flight preview and reference checkpoint remain in `Perihelion/build/metal-look/`. The [graphics report](Perihelion/experiments/01-solar-system/CONTINUOUS-FLIGHT.md#026-graphics-pass) records timings. The baseline rocket reached 284.263 km after 956.25 s. Rewind remains on the solar timeline. Independent ascent validation is open.

## Next useful step

Add editable attachment points and paired placement, starting with wings. Show how moving a part shifts the mass balance. Define the pitch moment and verify a trim case before using placement to change stability.
