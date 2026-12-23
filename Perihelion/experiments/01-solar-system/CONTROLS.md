# Can this vehicle correct its own pitch? · Perihelion 0.30

This page records version 0.30. See [dynamic response and breakup in 0.31](DYNAMICS.md) for updated flight results and replays.

From the repository root, open the aircraft lab directly.

```sh
open -n Perihelion/Perihelion.app --args --flight-lab
```

From the space center, choose **A** for aircraft or **W** for rockets. Press **T** in either hangar, including while placing parts. The lab tests a copy of the conditions with guidance out of the loop. Changes to the sliders leave the design, flight controls and fuel on the pad untouched.

## Try this in the hangar

1. **Find the effect of moving the wing.** Start with the Swift and Gull wing. Press **R** in the lab for full fuel, neutral controls and 75 m/s. Watch the slope at zero angle of attack. Press **T**, then **P** to edit the design. Select the main wing and move it about 70 cm toward the nose. Press **T** again. The same small increase in angle of attack now increases the nose-up moment. Check the clearance markers separately before trying to fly.
2. **Find the load limit.** Restore the default design and return to the lab. Drag the orange point along the plot to +12°. Raise the airspeed from 75 to 110 m/s without changing anything else. The wing root goes from 62% to 134% of its modeled capacity. The load scales approximately with speed squared because the dynamic pressure is `q = ρV²/2`. Try deflecting the ailerons to see how the two wings can carry different loads.
3. **Inspect the mechanism.** Press **V** and drag to rotate. Move the elevator, ailerons, flaps and rudder individually. In the rocket lab, **V** frames the engines and **S** selects the firing stage. Drag Y all the way over, then move Z. Both axes share one 6° cone. The nozzle points opposite the thrust vector.

**R** resets test conditions. **T**, **Esc** or **Return** leaves the lab. The stage and fuel controls change the mass distribution. A test always uses rated thrust even at zero fuel, which represents the limiting geometry just before depletion. The air is stationary at sea level, ρ = 1.225 kg/m³. The speed range extends beyond the useful range of the simplified aerodynamics.

### Reading the curve

The horizontal axis is angle of attack α, the angle between the nose and the air-relative velocity in the pitch plane. The vertical axis is total nose-up moment M about the center of mass. The amber mark is the selected condition. The mint mark estimates the nearest zero of M by interpolating between samples spaced 0.5° apart. Zero moment alone says nothing about whether lift balances weight. A flat zero curve has no unique balance angle.

The heading reports the local **static pitch response near 0°**, holding every control fixed. A central difference estimates `[M(+h) − M(−h)] / (2h)` with h = 0.0001 rad for the aircraft and 0.00001 rad for the rocket. A constant thrust moment cancels in that difference. The plot still includes it. Multiply the slope in N·m/rad by π/180, then divide by 1,000 for the display in kN·m/°.

- A negative slope gives a nose-down **change** in moment as α increases. A positive slope reinforces the disturbance.
- A vehicle can have a correcting slope and a large unbalanced torque at the same time. Look at where the curve crosses zero. The slope can change near stall.
- The lab does not predict whether an oscillation will die out. That question also involves inertia, rate damping, actuator travel, airspeed and guidance. The test only sweeps pitch.

## What moves in flight

On the aircraft, **W/S** change the pitch target, **A/D** change bank and **↑/↓** change throttle. **Q/E** adjust rudder bias in 5° steps and **V** centers the bias. **F** cycles the flap target through 0°, 15° and 30°. **G** switches flight guidance. The instrument bars report actual angles. A controller still translates manual attitude targets into surface commands.

| Part | Travel | Maximum rate | Physical effect |
| --- | --- | --- | --- |
| Elevator | ±25° | 80°/s | Changes tail force and pitch moment |
| Ailerons | ±20° | 110°/s | Opposite outboard forces create roll |
| Rudder | ±25° | 90°/s | Side force at the tail produces yaw |
| Flaps | 0–30° | 10°/s | Increase lift and drag and change pitch |
| Core engine cluster | 6° cone | 24°/s | Redirects thrust about a pivot 1.5 m from the base |

On the rocket, **G** locks or releases the gimbal. Locking slews the engines back to center. **A** switches guidance. **Q/E** change launch inclination before liftoff. During ascent use **←/→** for pitch, **Q/E** for yaw, **Z/X** for roll and **↑/↓** for throttle. Side boosters stay fixed. Idealized jets supply roll and coast steering without a separate propellant budget.

Each force contributes `(application point − mass center) × force`. Steering the core adds a lateral force and reduces the forward component. The rocket solver uses the full inertia tensor, an explicit midpoint translation step of 1/8 s and eight attitude substeps. Body +X points along the rocket. At liftoff +Y is local east and +Z is north in the uninclined launch frame. The aircraft uses +X forward, +Y up, +Z right, diagonal inertia, a flat runway, and a 1/120 s step. The force update samples the current surface positions before advancing the actuators. Both clocks count time from launch and run independently of rendering. These tests are deterministic.

## What breaks

The gauge names the member with the greatest ratio of applied load to capacity at the current sample. The amber tick is 80%. At or above 100% in flight the first detected overload stops the run, records the member and displays the damage. In the lab you can continue adjusting the sliders. **Fin 1.1** means group one, copy one.

| Member | Illustrative capacity |
| --- | --- |
| Main half-wing root | 205 kN·m × wing mass / 460 kg |
| Tail | 110 kN·m × tail scale, 1 for Fin, 0.8 for V-tail and 1.35 for Twin |
| Aircraft attachment or airframe | 35 kN·m per mount or 6.5 g for the airframe |
| Rocket fin root or side mount | 420 kN·m or 5.5 MN·m respectively |
| Rocket stage or core engine frame | 1.8 MN profile drag or lateral force equal to 14% of rated core thrust |

These are fictional capacities. The approximation uses instantaneous bending and force estimates. The mounts include relief from the shared translational acceleration. The solver omits flex, fatigue, vibration, progressive tearing and independently flying fragments. A brief peak between samples can be missed. Editor clearance checks the neutral hardware, so inspect moving surface clearance visually.

### Replay a failure

After generating the samples below, use **⌘O** to open `Perihelion/build/controls/Gimbal-in-motion.perihelion`. Press **Space**. The rocket has two aft fins on long mounts. At 46 s a manual command increased the pitch target by 34°. The checkpoint is 125 ms into that maneuver. At 47.25 s the first fin reached 116.6% and separated in the failure view. The resumed and uninterrupted simulations agreed exactly on the terminal translational state and overload record.

Open `Surfaces-in-motion.perihelion` to resume a turn with flaps still deploying. The wing damage image uses a separate imposed test at 250 m altitude with 110 m/s horizontal speed and 12° pitch. Its load was 129.6%, below the sea-level lab result because air density falls with altitude.

## Repeat the checks

After a [Release build](../../README.md#build-and-test-on-this-mac), run from the repository root. The lab executable writes examples in the working directory. Running it again replaces generated examples with the same names.

```sh
ctest --test-dir Perihelion/build -R '^(aircraft_controls|rocket_controls|articulation|lab|space_center|resume_write|resume_reopen)$' -V
mkdir -p Perihelion/build/controls
(cd Perihelion/build/controls && ../lab_tests)
python3 Perihelion/experiments/01-solar-system/analysis/force_steps.py --refine
```

| Check | Measured result on this Mac |
| --- | --- |
| Stock wing station 0.485 → 0.550 of an 11 m fuselage at 75 m/s | −117,613 → +125,498 N·m/rad |
| Fixed surface derivative, independent half-width 0.1° → 0.05° | Absolute difference from the lab estimate fell from 0.0161 to 0.00399 N·m/rad |
| 10° aileron at 75 m/s, altitude 250 m | 15,933.2 N·m roll moment, within 2 × 10⁻¹² N·m of the force couple |
| 6 MN thrust tilted 3° toward +Y | −7,286,058 N·m about +Z, within 2 × 10⁻⁹ N·m of the pivot calculation |
| Aft fin pair at 100 m/s | −4,829,242 N·m/rad, relative difference 1.7 × 10⁻¹¹ from the linearized plate model |
| Default guided rocket | Circularized at 284,215 m after 956.25 s, about 48 m lower than 0.29 |

The following runs halve the translation interval each row. The aircraft has one extra right jet. The rocket has one side booster. Both rocket columns use the same vehicle and differ only in gimbal lock.

| Plane Hz | Plane z at 24 s, m | Rocket Hz | Rocket z at 10 s, m | Locked z, m |
| ---: | ---: | ---: | ---: | ---: |
| 120 | −111.62313 | 8 | 3.952045 | 49.604564 |
| 240 | −111.58950 | 16 | 3.952265 | 49.618923 |
| 480 | −111.57296 | 32 | 3.952986 | 49.622528 |
| 960 | −111.56995 | 64 | 3.953484 | 49.623431 |
| 1920 | −111.54906 | 128 | 3.953765 | 49.623657 |

With the gimbal locked, successive differences fell by about four each time. With steering active they first increased, then decreased. The aircraft's last change was also larger than the preceding one. The finest runs differ from the shipping steps by 1.72 mm for the steered rocket and 7.4 cm for the aircraft. These are sensitivity measurements. They do not establish an error bound or validate the coefficients against real vehicles.

### Source guide

[controls.hpp](../../simulation/controls.hpp) defines angles, loads and stability. [aircraft.cpp](../../simulation/aircraft.cpp) and [rocket.cpp](../../simulation/rocket.cpp) evaluate the same forces for the lab and flight. [ascent.cpp](../../simulation/ascent.cpp) steers the core. [lab.mm](../../app/lab.mm) draws the controls and curve. [aircraft_models.cpp](../../app/aircraft_models.cpp) and [models.cpp](../../app/models.cpp) articulate the hardware. [The timeline](../../app/TIMELINE.md) describes checkpoint compatibility.
