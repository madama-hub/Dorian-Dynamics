# Where we left off

**Active** · Perihelion 0.31.0 · Dynamic stability, SAS, flex, debris and atmosphere · Experiment 01

**On this Mac** · `open -n Perihelion/Perihelion.app --args --dynamics` from the repository root. **T** toggles the lab in either hangar, **D** selects dynamics. In flight **T** switches aircraft assistance or cycles rocket hold, prograde, rate and direct modes. **A** restores rocket guidance. **I** opens air data. **Tab** cycles detached bodies. **M** toggles the map. **⌘O** opens a sample and **Space** resumes.

[Dynamic experiment](Perihelion/experiments/01-solar-system/DYNAMICS.md) · [Flight lab](Perihelion/experiments/01-solar-system/CONTROLS.md) · [Restart](Perihelion/app/TIMELINE.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.30](https://github.com/madama-hub/Dorian-Dynamics/commit/16b5d6c9af54df0612805bcedbd5dcc44e2dafc2) pushed and verified on main under madama-hub with no coauthor trailer. 0.31 is local. Keep private notes, saves and generated output outside Git.

## Repeat from Dorian Dynamics

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build -R '^(stability|atmosphere|debris|flex|lab|articulation|aircraft_controls|rocket_controls|rocket_forces|aircraft_forces|part_clearance|continuous_tracking|aircraft_dynamics|space_center|resume_write|resume_reopen|solar_files|snapshot_file|spacecraft_map|spacecraft_dynamics|flight_controls|continuous_flight|solar_map|lunar_map)$' --output-on-failure
cmake --build Perihelion/build --parallel --target flight_film
mkdir -p Perihelion/build/dynamics
(cd Perihelion/build/dynamics && ../lab_tests && ../stability_tests --csv > pitch.csv)
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict Perihelion/Perihelion.app
```

## Evidence and limits

- All 24 focused checks passed. Native AppKit inputs and Metal views checked. Imported example files from 0.26–0.30. Mission 12 and aircraft record 4 retain SAS and hardware state. Installed, signature verified and launched 0.31.0. Backup in `Perihelion/build/Previous-0.30.app`. No full regression.
- `Perihelion/build/dynamics/` holds Metal captures, `pitch.csv` and `Flight-dynamics.mp4`. Rendered with `../flight_film Flight-dynamics.mp4 --dynamics` in that folder. Verified 15 s, 24 fps and 1280 × 800. The exporter requires a new filename. Open `Air-data.perihelion`, `Before-staging.perihelion`, `Interstage-test.perihelion` or `Fin-release.perihelion` for interactive examples.
- From a +3° pitch offset at fixed speed the aircraft settled in 0.975 s and the rocket in 1.933 s under SAS. At 64 Hz the forced-joint angle error was 1.28 × 10⁻⁷ rad. A tall stack broke at 12 s and 3.403° bend. The fin landed after 359.59 s. Independent fragment orbit error fell from 2.89 cm to 0.72 cm at twice the rate. Reference launch reached 327,497.619 m at 1,068.75 s.
- Pressure and density within 0.05% at ten reference heights. Thin-air extension beyond 86 km, drag curve, nozzle gain and joint capacities are illustrative. One flexible interface, pitch-only lab and no fragment collisions. Debris ends at handoff to the solar timeline. Aircraft failures still stop at first overload.

## Next useful step

Compare the one-mode prediction with a free-flight pitch pulse and measured body rates. Test lateral stability and bending of more than one interface before expanding to coupled vehicle dynamics.
