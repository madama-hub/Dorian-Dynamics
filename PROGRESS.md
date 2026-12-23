# Where we left off

**Active** · Perihelion 0.28.0 · Placement and tracking · Experiment 01

**On this Mac** · `open -n Perihelion/Perihelion.app`. **W** opens the rocket hangar. **A** opens the aircraft hangar. **P** enters placement. Drag a part onto the vehicle. **X** cycles symmetry and **G** toggles snapping. **Return** finishes placement, rolls out and launches on successive presses. **⌘S** saves a design or flight. **⌘O** reopens either.

From the center press **M**. Double-click Earth to follow it with the Moon in frame. Double-click the Moon to follow it. Scroll out through solar scales. **Space** pauses physics. In flight, **M** toggles the live trajectory. **K** in orbital coast accepts the flight on the solar timeline.

[Controls and physics](Perihelion/experiments/01-solar-system/WORKSHOP.md) · [Restart](Perihelion/app/TIMELINE.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.26 and 0.27](https://github.com/madama-hub/Dorian-Dynamics/commit/6e3c4c2e51158a95ad43c75bda187cc16607d9ec) pushed together and verified on main under madama-hub, no coauthor trailer. This revision covers 0.28. Keep private notes, personal saves and generated output outside Git.

## Repeat from Dorian Dynamics

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target PerihelionApp tracking_tests center_tests aircraft_tests resume_tests render_tests spacecraft_tests
ctest --test-dir Perihelion/build -R '^(continuous_tracking|aircraft_dynamics|space_center|resume_write|resume_reopen|solar_files|snapshot_file|spacecraft_map|spacecraft_dynamics|flight_controls|continuous_flight|solar_map|lunar_map)$' --output-on-failure
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict Perihelion/Perihelion.app
```

## Evidence and limits

- All 13 focused tests passed. Checked radial and mirrored layouts, stage routing, dragging, design and mid-flight saves, legacy 0.26/0.27 imports, and double-click tracking through paused and moving views. A local AppKit harness exercised the actual event handlers. Inspected full and compact renders and the added rocket fuel gauge. Metal PNGs and sample vehicles in `Perihelion/build/workshop/test/`. Installed, verified the signature and launched 0.28.0. Previous bundle in `Perihelion/build/Previous-0.27.app`.
- Four boosters on the default rocket produced 502,000 kg, 7.8 MN and 372,000 kg first-stage propellant. Mirrored panels, jets and fuel pods on the reference aircraft reached 171.4246 m after 30 s at 120 Hz. Step halving to 240 and 480 Hz reduced successive height differences from 2.84 cm to 1.42 cm.
- The core stack is axial. Mounted parts can overlap. Ring inertia and the displayed full-tank mass center are estimates. No off-axis thrust moments or structural solver. Aircraft retain local point-mass flight. One natural satellite. The ten-body tracking scene enlarges small markers and draws approximate orbit guides. No full regression or physical trackpad walkthrough.

## Next useful step

Use the mount positions to compute force moments, first with a bench check for mirrored cancellation and asymmetric thrust. Add clearance and intersection checks before treating arbitrary layouts as flightworthy.
