# 01 · Solar system

**Goal** — Build an interactive Solar System that can be explored on its own and later host missions. First establish how closely a simulated orbit matches one we can solve on paper.

## Perihelion 0.45 · Sage Flats runway

From Sage Flats, press **A → Return → Space** with the stock plane. Press **L** when **Land 36** appears, around 13–14 seconds into the flight. The plane takes off, flares, touches down and brakes on the same runway. For a longer inbound flight choose **Final approach** in the aircraft hangar.

**Esc** opens the pause menu over your current view. Choose **Resume**, **Controls**, **Action groups**, a file action, **Space Center** or **Quit Perihelion**. Space launches or stages a vehicle. Older flight studies describe the shortcuts of their release. Use the current bindings below.

[Runway lesson](RUNWAY45.md) · [Vehicle controls](KEYS45.md) · [How structures flex and fail](STRUCTURE45.md)

The application test `pause_menu` launches a stock aircraft, engages landing guidance at 13.4 s, saves and reloads in the air, then checks rewind and rollout. A separate final approach starts between planetary steps with three parked spacecraft. Recovery must preserve the fleet epoch exactly and the sampled position of the first ship to within 10 micrometres.

## Perihelion 0.44.1 · Ground and orbit

[Zoom down to the working launch site](MAPS44.md) and back out through the lunar orbit. The same test checks apparent planet sizes, surface rotation, camera stability on rewind and selecting buildings from Tracking Station.

## Perihelion 0.44 · Station operations and orbital views

[Run an outpost](OUTPOST44.md) with several visiting spacecraft. Test a new arm, remove a lab and redistribute fuel and battery charge. The [arm and supply study](ARMS44.md) checks the inertia tensor, docking and inventory conservation. The [map comparison](MAPS44.md) follows the same pilot through two view changes. Sage Flats has a movable 3D camera and four clickable destinations.

## Perihelion 0.43 · Modular stations

[Construct a station](ASSEMBLY43.md) over multiple launches, then compare the four port choices in Mission Control. The [inertia study](INERTIA43.md) checks an independent cylinder calculation, conservation at capture and time-step convergence in torque-free rotation. At the standard 0.125 s control interval, the measured angular velocity error after 30 s was 9.14 × 10⁻⁷ rad/s.

## Perihelion 0.42 · Mission Control and smooth flight

[Fly three independent vehicles](FLEET42.md) by running `open -n Perihelion/Perihelion.app --args --fleet` from the repository root. Read the [fractional motion derivation](MOTION42.md) and [frame timing results](PERFORMANCE42.md). The launch camera moved on all 60 scheduled callbacks in the new test while the ascent integrator still committed eight steps.

## Perihelion 0.41 · A station across launches

[Build the station, return to Sage Flats and dock a second rocket](STATION41.md). Inspect the [original payload](HABITAT41.md) and [two-burn targeting study](TARGET41.md). The headless study measures the difference between refinements. The application test checks the actual crew fuel ledger, arrival time, capture, release, save files and rewind. For a quick flight, run `open -n Perihelion/Perihelion.app --args --approach` from the repository root and press **Space**.

## Perihelion 0.40 · Docking, contact and vehicle systems

[Start the assisted rendezvous](FLIGHT40.md), refuel, separate and rewind across docking. This release combines the planned 0.37–0.40 work. Run the independent studies on [compliant touchdown and fragment impacts](CONTACT40.md), [propellant and battery balance](RESOURCES40.md) and [fin damage, ablation and stall](DAMAGE40.md). From the repository root use `open -n Perihelion/Perihelion.app --args --docking` then **Resume**.

## Perihelion 0.36 · Flight on a rotating Earth

[Fly the reference mission and repeat the measurements](PHYSICS36.md). The live orbit and map use the same gravity solver, including J₂. The flight study covers [six-degree-of-freedom recovery](BOOSTER36.md), [wing drag compared with measured glides](AERO36.md) and [heat and structural loads on individual rocket parts](PARTS36.md). The older entries below record the models and results of their respective releases.

## Perihelion 0.35.1 · Light, materials and flight

[Fly through the cloud layer](GRAPHICS.md). Watch the ground through gaps in the deck, then turn the camera to see sunlight move across the engine bells. The graphics changes leave flight dynamics and saved designs intact.

[Compare the flight models](../../design/KSP-STUDY.md#comparing-the-flight-models-in-0351) and [measure how much the orbit moves when other bodies pull on a probe](SPACECRAFT.md#what-changes-if-we-keep-only-earth). The control uses the existing spacecraft test.

## Perihelion 0.35 · Rendering and performance

[Follow a frame through the renderer](GRAPHICS.md). Compare moving ascent at 1× and 2× output, inspect launch and orbital stills, or export the 29-second film. These timings include the simulation step and the instrument overlay in an offscreen context.

## Perihelion 0.34 · Recover the first stage

[Launch, switch stages, land and rewind](RECOVERY.md). The default 0° ascent put its upper stage in a 242.48 km orbit and landed the first stage 1.79 m from the center of the fixed downrange pad. The map shows both stages on the same solar system.

## Perihelion 0.33 · Landing and replay

[Fly a landing and rewind the approach](REWIND.md). The new source models liquid motion, moving mass properties and three independent wheel contacts. Recorded flight states include attitude, fuel and the changing landing gear. The 0.34 recovery and aircraft tests exercise the recorder and wheel contact.

## Perihelion 0.32 · Six degrees of freedom

[Fly a loop, reverse course and use RCS in orbit](PILOT.md). Includes the current controls, the force and torque equations, fuel distribution and test results. Older walkthroughs describe the keys and calibration of their original release.

## Perihelion 0.31 · Dynamic flight

[Compare fixed controls and SAS, inspect air data and follow debris](DYNAMICS.md). **T** opens the lab in either hangar. Press **D** to see a pitch disturbance and scrub the response. The walkthrough includes replay files, a film export command and measured errors.

## Perihelion 0.30 · Flight controls and structural limits

[Open the Flight lab and replay an overload](CONTROLS.md). Press **T** in either hangar. Compare the pitch response before and after moving a wing, watch the controls deflect and see which member reaches its limit. The walkthrough includes analytic checks and a five-resolution comparison.

## Perihelion 0.29 · Asymmetric flight

[Try one extra engine, then mirror it](FORCES.md). Follow the mass, thrust and lift markers, resolve part collisions and read the moments in flight. The lab includes force checks, sample vehicles, aircraft ground strikes and a comparison at three step sizes.

## Perihelion 0.28 · Part placement and continuous tracking

[Try radial symmetry, mirror a wing and follow Earth](WORKSHOP.md). Press **P** inside either hangar. In the tracking station, double-click a moving body or its row to follow it. The Earth–Moon preset now lives in the same scene as the planets. The [measured step comparison](WORKSHOP.md#repeat-the-checks) uses an aircraft with three mirrored attachment groups.

## Perihelion 0.27 · Space center

[Build a plane or rocket, fly and inspect the trajectory](SPACE-CENTER.md). **W** opens rocket assembly, **A** opens the aircraft hangar and **M** opens tracking. During flight **M** toggles the live trajectory. **K** keeps a newly inserted orbit. The versions below document earlier controls. Use the tracking station for planetary exercises. The synthetic gravity editors are retired from the app.

## 0.26 graphics pass

The [3D flight renderer](CONTINUOUS-FLIGHT.md#026-graphics-pass) now shows clouds at a separate altitude, a curved atmospheric limb, textured relief, smoother vehicle shading and expanding exhaust. The same test reaches 284.263 km after 956.25 s.

## Perihelion 0.26 · Save and resume

**W → ⌘S** saves a stack. **⌘S** during launch saves the mission. Quit in flight, reopen the app, choose **File → Resume Last Flight** and choose **Resume**. [The restart study](../../app/TIMELINE.md#saving-rockets-and-resuming-flights-in-026) compares separate writer and reader processes with an uninterrupted flight through staging, orbital coast and terrain contact.

## Perihelion 0.25 · Build and fly in 3D

[Continuous flight](CONTINUOUS-FLIGHT.md) covers versions 0.16–0.25, including rocket assembly, the Metal renderer, a shared terrain model and the transition between powered ascent and ten-body orbital coast. The default flight reached 284.263 km. On a direct return after an orbital coast, the capsule landed at 7.84 m/s on terrain 1,428.15 m above the reference sphere. The separate transfer exercise reached 640.29 km and returned at 7.33 m/s.

## Perihelion 0.11 through 0.15 · Launch, maneuver and return

[Follow a two-burn transfer](FLIGHT.md) from Sage Flats or press **C** to choose the starting orbit. The connected flight check reached 284.27 km, circularized near 640.3 km after two burns and returned under a parachute. The 0.26 restart study checks file replay. Flight convergence remains a separate question.

## Perihelion 0.10 · Place a spacecraft in Earth orbit

Press **C**, choose altitude and inclination and press **Return**. The first probe starts in a locally circular orbit in the same ten-body world. A 400 km orbit has a predicted two-body period of 92.56 minutes. At hourly samples over one day, the largest Earth-relative position difference from an independent DOP853 solution was 0.10408 m. [Read the derivation and repeat the three step sizes](SPACECRAFT.md). Run `ctest --test-dir Perihelion/build -R spacecraft -V` after building.

## Perihelion 0.9 · Reopen and rewind

Save a run with **⌘S** and open it with **⌘O**. A [two-process replay](../../app/TIMELINE.md#solar-system-snapshots-in-09) matched uninterrupted integration through step 1,160,228. Press **K** for an edge-on crossing or **L** to see the Sun from the Earth–Moon system. The solver and the stage 7 inputs are unchanged.

## Perihelion 0.8 · Two orbital scales

**M** opens the [Earth–Moon view](LUNAR.md) with a simultaneous Sun-centered overview. **E** shows Earth-relative vectors. The ten-body solution recovers the starting barycenter within 0.033 mm. At day 365 the Moon relative to Earth differs from Horizons by 19.45 km. The combined center differs by 60.77 km, compared with 56.23 km in 0.7. [Reproduce the two runs](LUNAR.md#repeat-on-macos).

## Perihelion 0.7 · One year of motion

The 0.7 app opened on the inner planets at 8 days per second. Press **0** for the whole system, **F** and **S** to change speed, **J** to rewind, **Space** to pause and **G** for live vectors. The largest change on halving the step to 28.125 s was 760.35 m at the six comparison dates. At day 365 the Earth–Moon barycenter was 56.23 km from JPL. [See every result and repeat the study](SOLAR.md).

## Perihelion 0.6 · The first JPL epoch

Click **Start** to return to the [starting epoch](EPOCH.md) at JD 2451545.0 TDB. The largest relative round-trip difference across all positions, velocities and GM was 8.63 × 10⁻¹⁷. The tests rejected 20 altered or incomplete catalogues. The exercises below document the original gravity studies.

## Perihelion 0.5 · Mutual gravity

[Add up to seven more bodies](MUTUAL-GRAVITY.md) with `B`. Use `G` and follow a body to inspect the accelerations. A tilted three-body triangle gave a maximum vertex error of 1,246.98 m at 2,000 steps over one period. The independent four-body acceleration comparison passed in all 24 input orders. Repeating the default app insertion at finer steps also showed second-order convergence over the first time window.

## Perihelion 0.4 · Inclined ellipses

Open **Edit orbit** with `E`. Try the **0.50 / 30°** preset. Starting replaces the current timeline. The [ellipse walkthrough](ELLIPSE.md) derives the starting state, explains how to adjust it and reports the measured errors. The finest 16,384-step trial for the preset had a maximum sampled position error of 659.031 m over one period. The 100-period angular error was −0.001318 rad. Run `Perihelion/build/ellipse_tests` and `Perihelion/build/scene_tests elements` after building to see the physics and replay results.

## Perihelion 0.3 · Time and replay

Use F and S to change speed, J to rewind and ⌘S / ⌘O to save and open simulations. All 13 tests passed. A snapshot replay matched the uninterrupted run at step 400,000. After 100 nominal periods, relative-position error against the exact circle was 51,677.076 m at 4,000 steps per period and 12,919.303 m at 8,000. The [timeline walkthrough](../../app/TIMELINE.md) describes the procedure and its limits.

## Perihelion 0.2 · Explore the orbit

Double-click **Perihelion.app** in the Perihelion folder. Drag the background to change viewing angle, scroll to zoom and press Esc for the pause menu. The [interactive guide](../../app/README.md) explains the camera and timing. The [project tour](../../../STRUCTURE.md) shows how the viewer and the experiment share one solver.

## Perihelion 0.1 · A circular binary

Two unequal point masses orbit their common center of mass. The C++20 engine advances both in three dimensions. A separate Python evaluator compares every sample with the exact orbit. This is a synthetic Newtonian test in an inertial frame with no external force, collision model, randomness or astronomical date.

[Study the walkthrough](WALKTHROUGH.md) · [Check the prediction and limits](BENCHMARK.md) · [See the roadmap](../../DESIGN.md#roadmap)

## Run on this Mac

Start in the Dorian Dynamics folder. The local environment already contains CMake, CTest and Matplotlib. The following commands were verified with Apple Clang 21, CMake 4.5.1, Python 3.11.18 and Matplotlib 3.11.2 on the M1 Pro.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
cmake --build Perihelion/build --target solar_report
cmake --build Perihelion/build --target demo01
```

On a fresh checkout with the same Homebrew Python 3.11 and `uv`, prepare the environment once before the commands above. These packages stay inside the project.

```sh
uv venv --no-cache --python /opt/homebrew/bin/python3.11 Perihelion/.venv
uv pip install --no-cache --python Perihelion/.venv/bin/python -r Perihelion/requirements.txt
```

To run the stages separately after activation and build, use these commands in order. The last line alone redraws the figures from a complete recorded and evaluated run.

```sh
Perihelion/build/orbit01 Perihelion/experiments/01-solar-system/outputs
python Perihelion/experiments/01-solar-system/analysis/measure.py
python Perihelion/experiments/01-solar-system/analysis/plot.py
```

The executable takes an output directory and optionally `--stride 37` to record every 37th step plus both endpoints. Use a separate directory for sparse exports. Full error histories require stride 1. The demo overwrites its generated files on each run. No window, network or GPU is needed after setup.

## Measured results

Release build on this Mac, 22 December 2026. $R=10^8$ m, $T=628{,}318.530718$ s, $h=T/N$. We compare the position of body 2 relative to body 1 with its exact value at each matched time. The error is a vector distance. Its final value can differ from its maximum.

| Steps | Step (s) | Predicted final (m) | Measured final (m) | Maximum (m) | Peak step | Reduction | Order |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1,000 | 628.318531 | 8,268.340 | 8,268.216 | 8,639.239 | 863 | — | — |
| 2,000 | 314.159265 | 2,067.085 | 2,067.077 | 2,159.833 | 1,726 | 3.999955× | 1.999984 |
| 4,000 | 157.079633 | 516.771 | 516.771 | 539.960 | 3,452 | 3.999989× | 1.999996 |

| Steps | Peak relative energy error | Signed final ΔE / abs(E₀) | Peak relative angular momentum error | Peak center drift (m) | Peak momentum residual (kg m/s) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1,000 | 3.8962 × 10⁻¹⁰ | +2.6418 × 10⁻¹⁵ | 2.6932 × 10⁻¹⁵ | 0 | 0 |
| 2,000 | 2.4350 × 10⁻¹¹ | +4.2563 × 10⁻¹⁵ | 3.2704 × 10⁻¹⁵ | 0 | 0 |
| 4,000 | 1.5415 × 10⁻¹² | +1.5558 × 10⁻¹⁴ | 1.0773 × 10⁻¹⁴ | 0 | 0 |

All six original CTest cases passed in 0.1, including paired runs with interleaved steps and a comparison of strides 1 and 37. A second Release build in a fresh directory reproduced all seven CSVs byte for byte. The exact zero momentum and center residuals reflect the special binary ratio on this build. A separate asymmetric 3D test showed a center residual of about $1.02\times10^{-15}$ m. The [walkthrough](WALKTHROUGH.md) explains the energy pattern and why a small energy error does not guarantee timing accuracy.

## Where to look

- [`circle.hpp`](circle.hpp) specifies the initial conditions. [`main.cpp`](main.cpp) runs the three independent fixed-step simulations and writes the data.
- [`measure.py`](analysis/measure.py) evaluates every step and enforces the benchmark limits. [`plot.py`](analysis/plot.py) renders the measured data.
- `outputs/orbits.png` and `outputs/position-error.png` are 2240 × 1280 images. Open them in Preview. White dashes denote the analytic paths. The markers are enlarged for visibility.
- `outputs/manifest.json` records the protocol. Each `trajectory_N.csv` records step, seconds, position (m), velocity (m/s) and acceleration (m/s²) for both bodies. The row at step zero records initial conditions.
- `diagnostics_N.csv` contains matched reference coordinates, radial and tangential error, energy, angular momentum error, center drift and momentum residuals. `summary.csv` contains peak steps, measured errors and convergence. All generated outputs are ignored by Git.

## Limits

The tables cover one idealized circular period. The 0.3 test adds a separate 100-period endpoint check. The 0.4 study checks selected bound ellipses separately. The 0.5 checks cover selected many-body cases. The 0.7 and 0.8 checks cover six later dates up to 365 days. Close encounters beyond the fixed-step resolution, accuracy after the first year and sustained interactive display rates remain unvalidated. Gravity rejects coincident point masses at evaluated states. It does not detect all collisions between steps. Exports used binary64 round-trip precision. Different compilers or hardware can change the last digits.

## From the first orbit to the interactive Solar System

The 0.2 build passed all nine tests. Driving the viewer with simulated 24, 60 and 120 Hz callbacks gave exactly the same positions and velocities as the headless simulation at step 4,000. A fresh 0.2 build also reproduced the seven 0.1 CSVs byte for byte. These comparisons test the separation of playback from physics. They do not measure screen performance.

The mission-free map now supports Earth and Moon, Mars selection and rewind. The next check is sustained performance in a live window during a repeatable camera path. Solar snapshots can include one unpowered spacecraft. The latest build also includes powered launch and a local landing challenge. See the [interactive milestones](../../DESIGN.md#roadmap).
