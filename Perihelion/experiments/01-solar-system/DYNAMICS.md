# Perihelion 0.31 · What happens after a disturbance?

Start at the repository root on macOS. This opens a fresh aircraft in the dynamic Flight lab.

```sh
open -n Perihelion/Perihelion.app --args --dynamics
```

In the space center use **A** for aircraft or **W** for rockets. In either hangar press **T** for the lab and **D** to switch between the [static test](CONTROLS.md) and dynamic response. **R** resets the test and **T** returns to the editor.

## Read the two curves

The yellow curve shows the vehicle with the selected controls held fixed. The green curve shows how the stability augmentation system (SAS) commands an elevator or gimbal to bring the nose back. Drag the chart to inspect a time. The 3D preview follows the assisted trial. Compare command and actual angle to see the actuator's finite travel rate.

Try the stock aircraft at full fuel, neutral controls and 75 m/s. The rig releases it 3° above the selected angle of attack, with zero pitch rate. Even when the yellow curve first crosses zero, the vehicle is still turning. The green curve counters that motion before it overshoots as far. Repeat with the main wing moved about 70 cm forward.

The rig holds speed, fuel, sea-level density and rated thrust constant. Translation, yaw and roll are constrained. A constant balancing torque cancels the starting moment at the selected reference angle. This allows comparison even if the design cannot trim in free flight. The rocket test treats the stack as rigid. Check actual bending during launch.

- **Static stability** asks which way the change in moment acts. A restoring pitch slope near the reference angle gives positive stiffness `k = −∂M/∂α`.
- **Dynamic stability** asks how the disturbance evolves. With pitch inertia `I` and local damping `c = −∂M/∂ω` the linearized equation is `I θ″ + c θ′ + k θ = 0`. θ is the pitch offset in radians. A positive stiffness allows a damping ratio `ζ = c/(2√(kI))`. The graph integrates nonlinear moments, including actuator limits, with explicit midpoint steps at 120 Hz.
- **Settling** requires the offset to stay within ±0.15° and rate within ±0.25°/s through the end of the eight-second trace, including at least the last 0.5 s. A red endpoint marks overload, 30° excursion or 180°/s rotation. The graph covers one pitch experiment. It cannot certify stability of a free, flexible vehicle in all axes.

| Default vehicle | Fixed controls | Assisted settling |
| --- | --- | ---: |
| Swift, 75 m/s | ζ = 0.111, still 0.370° from target at 8 s | 0.975 s |
| Two-stage rocket, 150 m/s | No fins, pitch offset stayed at 3° | 1.933 s |

## Fly under different control laws

1. **Aircraft** — press **T** during flight to switch between SAS and direct control. With SAS active, **W/S** change target pitch and **A/D** target bank. With SAS off they command elevator and aileron angles. **Q/E** control rudder and **V** centers it. **F** cycles the flaps. **G** toggles automatic guidance. Enabling guidance also engages SAS.
2. **Rocket** — press **T** to leave guidance and capture your current attitude. Further presses cycle through prograde, rate control, direct control and back to hold. **A** restores the pitch program. **G** separately locks the gimbal. **I** switches between flight and air data during ascent or capsule return.
3. **Separation** — **J** releases the current stage. **Tab** cycles the camera between the surviving vehicle and separated pieces in 3D or on the **M** map. The map projects an instantaneous gravity-only coast. The live simulation continues to include drag. **Space** pauses or resumes. Save with **⌘S**. Reopening with **⌘O** restores the selected body, actuator state, joint motion and fragment trajectories.

| Rocket mode | What the keys command |
| --- | --- |
| Hold | Local pitch, yaw and roll angles. **←/→** pitch, **Q/E** yaw, **Z/X** roll. |
| Prograde | Follow the velocity direction above 2 m/s. Pitch or yaw input returns to hold. |
| Rate | Angular rates up to ±20°/s. **0** requests zero angular velocity. |
| Direct | Open-loop control effort. **0** centers the stick. Existing rotation can continue. |

Try a short pitch command in direct mode, center with **0**, then press **T** to capture the attitude. A gimbal can supply torque only while thrust is available. The cone and speed limits from 0.30 still apply. The model uses idealized jets for roll and for coast steering.

## Replays on this Mac

Open the following samples from `Perihelion/build/dynamics/` and press **Space**. These files are local build products. The commands below regenerate them.

| File | Observe |
| --- | --- |
| `Air-data.perihelion` | At 52 s and 7.47 km, 332.0 m/s is Mach 1.07. Static pressure is about 38.47 kPa and dynamic pressure is 30.82 kPa. |
| `Before-staging.perihelion` | One second before staging. Press **Tab** after separation to follow the 30 t booster. The upper stage remains under guidance. |
| `Interstage-test.perihelion` | A tall three-stage test vehicle received a 45° increase in pitch target at 5 s. The save starts at 11 s. At 12 s the joint bent 3.403° and reached 100.27% of capacity. |
| `Fin-release.perihelion` | The selected fin broke off at 47.125 s. It contacted terrain after 359.59 s of independent flight at 14.92 m/s. Use **F** and **S** to change playback speed. |

### Why the rocket bends

The bottom active interstage is a two-axis rotational spring and damper. The upper stack is one rigid member. Each axis uses `I θ″ + 2ζ√(kI) θ′ + kθ = M`. Inertia includes the distance to the joint. The forcing includes aerodynamic load and acceleration of the moving interface. Bending shifts the center of mass to first order, changing the lever arms of external forces. At separation the upper stage inherits the joint angle and angular rate.

The model solves the damped response exactly for a constant load during each 1/64 s angular substep. Translation uses midpoint integration at 8 Hz. Stiffness is 300 MN·m/rad, damping ratio 0.16 and resultant reaction limit 30 MN·m. These are illustrative values. The model omits torsion, multiple simultaneous flexible interfaces, plastic yielding and fatigue.

### Why the fragments drift apart

A spring gives the spent stage and upper stack a relative speed of 0.8 m/s. The impulses are equal and opposite, with magnitude `J = m₁m₂ Δv/(m₁+m₂)`. Early staging carries unspent propellant away. The launcher reference point remains continuous at separation. The model places the released stage below this interface and approximates the release torque.

A structural failure splits the rocket into a retained section and a detached member. Afterward each body has its own mass, position, velocity, orientation and spin. The integrator applies gravity in two half steps around a drag update. With local density and projected area fixed over that update, quadratic drag scales speed by `1/(1+k v Δt)`. A tumbling fin can slow substantially without reversing because of a large numerical drag impulse.

The air and ground models are deterministic, with a spherical nonrotating Earth. At launch +X points up, +Y east and +Z north before the chosen launch-plane rotation. The launch clock starts at ignition. Fragments stop at their first estimated cylinder-to-terrain contact. No mutual impacts, rebound or secondary fragmentation are modeled. Debris belongs to the local launch and is retired when the vehicle enters the solar timeline. Aircraft overloads still end the flight at first failure.

## Atmosphere and propulsion

[atmosphere.hpp](../../simulation/atmosphere.hpp) implements the seven lower layers of the [U.S. Standard Atmosphere, 1976](https://ntrs.nasa.gov/citations/19770009539) using the [geopotential boundaries and temperature gradients](https://www.pdas.com/atmosdef.html). Geometric altitude z in metres is mapped to geopotential height `H = Rz/(R+z)`. Hydrostatic balance with the ideal gas law gives a pressure power law when temperature varies linearly and an exponential in constant-temperature layers.

Local sound speed is `√(1.4 R_air T)`. Mach number is speed divided by that sound speed. Dynamic pressure `q = ρV²/2` sets aerodynamic load scale. Ambient static pressure affects the nozzle. Above about 86 km, a simple isothermal extension fades to vacuum from 130 to 150 km. The flight display suppresses Mach and temperature in that extension. This model omits wind, real weather, upper-atmosphere chemistry and long-term orbital drag.

Rocket and debris profile drag uses an illustrative smooth multiplier of 1 through Mach 0.6, 1.55 at Mach 1.08 and 1.12 from Mach 3 onward. All fictional rocket engines use the same pressure gain `1 + 0.02(1 − p/101325)` on thrust and effective exhaust speed. Their ratio, hence nominal propellant flow at a given throttle, stays constant. The builder's ideal Δv is a sea-level estimate. The guided 422 t reference vehicle staged at 150 s and circularized at 327,497.619 m at 1,068.75 s with the original pitch program and an ideal insertion burn. The 0.30 reference was 284,215 m. Those two runs differ in several physics models.

## Reproduce the checks

After a [Release build](../../README.md#build-and-test-on-this-mac), run from the repository root. The movie exporter requires an unused destination name.

```sh
source Perihelion/.venv/bin/activate
cmake --build Perihelion/build --parallel --target flight_film
cd Perihelion/build
ctest -R '^(atmosphere|stability|debris|flex|lab|spacecraft_dynamics|resume_write|resume_reopen)$' -V
mkdir -p dynamics
cd dynamics
../lab_tests
../stability_tests --csv > pitch.csv
../flight_film Flight-dynamics.mp4 --dynamics
```

| Check | Measured result |
| --- | --- |
| Ten heights from 0 to 86 km against [rounded SI reference data](https://www.pdas.com/atmosTable1SI.html) | Maximum differences of 0.0484% pressure, 0.0436% density and 0.0386 m/s sound speed |
| Hydrostatic balance at 5 km, 200 m → 100 m difference half-width | Residual 0.000429 → 0.000104 Pa/m |
| Damped pitch oscillator compared with its analytic solution at 60, 120 and 240 Hz | Peak angle errors 0.000846°, 0.000211°, 0.0000527° |
| Forced joint at 32, 64 and 128 Hz | Angle errors after 1 s of 5.08 × 10⁻⁷, 1.28 × 10⁻⁷ and 3.20 × 10⁻⁸ rad |
| Early separation | Linear momentum residual 7.45 × 10⁻⁹ kg·m/s |
| Fragment in circular vacuum orbit for 1,200 s, 8 → 16 Hz | Position error 0.02886 → 0.00721 m |

These checks test the equations and integration. Real vehicle coefficients and failure loads would require independent experimental data. Follow the [source guide](../../../STRUCTURE.md) and [save format](../../app/TIMELINE.md) for implementation details.
