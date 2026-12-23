# Where we left off

**Active** · Perihelion 0.32.0 · Six degrees of freedom · Experiment 01

**On this Mac** · `open -n Perihelion/Perihelion.app --args --aircraft` from the repository root. Press Return twice for guided takeoff. ↑ / ↓ pitch, ← / → roll, A / D yaw. Z / X full power and cut. G guidance, T SAS, Y wheels, R rocket RCS, U fuel, / data and M live map. B separates on ascent and plans a maneuver in orbit. Return keeps the orbit. P previews return from a flown rocket.

[Loop, banked reversal and RCS](Perihelion/experiments/01-solar-system/PILOT.md) · [Flight lab](Perihelion/experiments/01-solar-system/DYNAMICS.md) · [Restart](Perihelion/app/TIMELINE.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.31](https://github.com/madama-hub/Dorian-Dynamics/commit/e1abcef63c731a8ffed5a1beca79a4a364381bbb) pushed and verified on main under madama-hub with no coauthor trailer. 0.32 is local. Keep private notes, saves and generated output outside Git.

## Repeat from Dorian Dynamics

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build -R '^(orbit_impulse|orbit_control|actuators|stack|aircraft_motion|stability|atmosphere|debris|flex|lab|articulation|aircraft_controls|rocket_controls|rocket_forces|aircraft_forces|part_clearance|continuous_tracking|aircraft_dynamics|space_center|resume_write|resume_reopen|solar_files|snapshot_file|spacecraft_map|spacecraft_dynamics|flight_controls|continuous_flight|solar_map|lunar_map)$' --output-on-failure
cmake --build Perihelion/build --parallel --target flight_film
mkdir -p Perihelion/build/flight32
(cd Perihelion/build/flight32 && ../lab_tests && ../flight_film Pilot.mp4 --pilot)
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict Perihelion/Perihelion.app
```

## Evidence and limits

- All 29 focused checks passed. The initial resume UI check expected the old buttons. It now checks the flight menu and Save command. Verified simultaneous keys, key release, throttle modifiers, focus loss and RCS using native AppKit events. Inspected Metal captures at compact and normal sizes. Opened examples from 0.26 through 0.31.
- Installed and verified the signed 0.32.0 bundle. Retained `Perihelion/build/Previous-0.31.app`. Launched `Turn-practice.perihelion`. The ignored `Perihelion/build/flight32/` folder holds this save, `Ready-for-loop.perihelion`, `Orbit-RCS.perihelion` and `Perihelion-0.32.mp4`. Verified 360 frames at 24 fps and 15 s duration. Use another filename for a new render.
- Powered loop 18.68 s. Banked turn 180.06° at 120 Hz, 180.92° at 480 Hz. Relative angular momentum drift over 8 s fell from 1.65 × 10⁻⁶ to 1.03 × 10⁻⁷. Stock insertion 327.496 km at 1068.75 s. A three-stage joint failed at 12.375 s. Orbital RCS replay passed 230 pulses across a gravity step.
- Mission 13, aircraft 5, solar 8 with timed impulses. The map replays trajectory but retains the last accepted pilot and fuel state. 4,096 impulses per mission. Legacy spacecraft assume full tanks. Runway motion is constrained. Aircraft aerodynamics, jet geometry, tank settling, instantaneous transfer and small-angle bending remain approximations. The old flight lab isolates pitch. The simulator uses original C++ and references selected control and actuator values from local text configuration.

## Next useful step

Record hardware-state checkpoints alongside orbital events so scrubbing also restores fuel, wheel momentum and attitude. Then compare a banked turn and loop against independent reference data.
