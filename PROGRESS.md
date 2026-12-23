# Where we left off

**Active** · Perihelion 0.30.0 · Flight controls, static pitch stability and structural failure · Experiment 01

**On this Mac** · `open -n Perihelion/Perihelion.app --args --flight-lab` from the repository root. **T** toggles the lab, **V** shows the tail or engines, **S** selects a rocket stage. From the space center **W** opens rockets, **A** aircraft and **M** tracking. In either hangar **C** toggles centers and **P** opens placement. In flight **F** cycles aircraft flaps, **Q/E** bias the rudder and **V** centers it. **G** controls aircraft guidance or rocket gimbal lock. Rocket guidance uses **A**. **⌘S** saves and **⌘O** opens designs and flights.

[Flight lab and replay](Perihelion/experiments/01-solar-system/CONTROLS.md) · [Forces](Perihelion/experiments/01-solar-system/FORCES.md) · [Placement](Perihelion/experiments/01-solar-system/WORKSHOP.md) · [Restart](Perihelion/app/TIMELINE.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.29](https://github.com/madama-hub/Dorian-Dynamics/commit/11ae0b23f965ec53ad9232d152b557a6817ad42e) pushed and verified on main under madama-hub, no coauthor trailer. 0.30 remains local. Keep private notes, saves and generated output outside Git.

## Repeat from Dorian Dynamics

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build -R '^(lab|articulation|aircraft_controls|rocket_controls|rocket_forces|aircraft_forces|part_clearance|continuous_tracking|aircraft_dynamics|space_center|resume_write|resume_reopen|solar_files|snapshot_file|spacecraft_map|spacecraft_dynamics|flight_controls|continuous_flight|solar_map|lunar_map)$' --output-on-failure
python3 Perihelion/experiments/01-solar-system/analysis/force_steps.py --refine
mkdir -p Perihelion/build/controls
(cd Perihelion/build/controls && ../lab_tests)
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict Perihelion/Perihelion.app
```

## Evidence and limits

- All 20 focused checks passed. The native AppKit harness exercised both labs, slider dragging, camera, firing stage, flaps, rudder and gimbal lock. Imported example files from 0.26–0.29. Installed, signature verified and launched 0.30.0. Backup in `Perihelion/build/Previous-0.29.app`. No full regression.
- Metal images and samples are in `Perihelion/build/controls/`. Open `Gimbal-in-motion.perihelion` and press **Space**. At 47.25 s fin 1.1 reached 116.6% in both resumed and uninterrupted runs. `Surfaces-in-motion.perihelion` resumes partway through flap deployment. Mission format 11 and aircraft flight record 3 retain actuator positions and critical loads.
- At 75 m/s, moving the stock wing 0.715 m forward changed the fixed-control pitch slope from −117,613 to +125,498 N·m/rad. At 10 s one booster gave 3.952 m lateral motion with steering and 49.605 m locked. Across five resolutions the finest runs differed from the default by 1.72 mm for the steered rocket and 7.4 cm for the aircraft. Successive differences did not decrease consistently. The default guided rocket circularized at 284,215 m after 956.25 s.
- The lab uses sea-level density and rated thrust. Aerodynamics, maximum loads and control gains are illustrative. Static pitch slope does not establish dynamic stability. Neutral geometry clearance omits the hinge sweep. The first overload stops flight with visible damage. No vibration, fatigue or independently simulated debris.

## Next useful step

Log angle of attack, pitch rate, commanded and actual surface angles and torque during a pitch disturbance. Compare fixed controls with guidance and vary the actuator and translation steps independently.
