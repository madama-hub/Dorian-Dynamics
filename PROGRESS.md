# Where we left off

**Active** · Perihelion 0.29.0 · Asymmetric flight and part clearance · Experiment 01

**On this Mac** · `open -n Perihelion/Perihelion.app` from the repository root. **W** for rockets, **A** for planes, **M** for tracking. Double-click Earth to follow it with the Moon. In either hangar **C** toggles the centers and **P** opens placement. **X** cycles symmetry, **F** compares fuel loads and **S** cycles rocket stages. Review red contacts before rollout. **Return** finishes placement, rolls out and launches on successive presses. **⌘S** saves a draft or flight. **⌘O** opens one.

[Force lab](Perihelion/experiments/01-solar-system/FORCES.md) · [Placement and tracking](Perihelion/experiments/01-solar-system/WORKSHOP.md) · [Restart](Perihelion/app/TIMELINE.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.28](https://github.com/madama-hub/Dorian-Dynamics/commit/431268f27c93bd2d7d84a98a6acea50200e6c4a0) pushed and verified on main under madama-hub, no coauthor trailer. 0.29 remains local. Keep private notes, saves and generated output outside Git.

## Repeat from Dorian Dynamics

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build -R '^(rocket_forces|aircraft_forces|part_clearance|continuous_tracking|aircraft_dynamics|space_center|resume_write|resume_reopen|solar_files|snapshot_file|spacecraft_map|spacecraft_dynamics|flight_controls|continuous_flight|solar_map|lunar_map)$' --output-on-failure
python3 Perihelion/experiments/01-solar-system/analysis/force_steps.py
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict Perihelion/Perihelion.app
```

## Evidence and limits

- All 16 focused checks passed. The native AppKit harness exercised center, stage and tank toggles, placement and tracking. Metal renders and example vehicles are in `Perihelion/build/forces/`. Legacy 0.26–0.28 designs and flights loaded. Installed, verified and launched 0.29.0 with `Right-jet.periplane`. Backup in `Perihelion/build/Previous-0.28.app`. No full regression.
- Single booster at 4.37 m gave −691,092.76 N·m about body Y, with 8.1e−11 N·m residual for a pair. With one added right jet the aircraft turned 13.45° left and moved 111.28 m left at 24 s. Mirrored jets gave zero lateral motion. Halving the time step twice reduced successive lateral differences from 11.76 cm to 3.26 cm for the aircraft and from 0.294 mm to 0.151 mm for a 10 s rocket run.
- A forward-wing layout passed clearance but struck its tail at 7.82 s. Moving the extra wings aft reached 92.78 m at 20 s. Clearance passed 696 bounded booster comparisons and 729 stock planes. Convex envelopes omit intentional joints and mounts. Aircraft strikes sample a flat ground plane. Aerodynamics, diagonal aircraft inertia and trim are approximate. Mounted rockets stop at 4 rad/s. No debris collisions or structural breakup.

## Next useful step

Record the signed applied and controller moments together with angle of attack and body rates. Replay a short pitch disturbance at constant trim to distinguish passive stability from controller effort.
