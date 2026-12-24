# Perihelion 0.36 · From a rotating launchpad to orbit

## Follow one flight on macOS

From the repository root, launch the [installed app](../../README.md#build-and-test-on-this-mac).

```sh
open -n Perihelion/Perihelion.app --args --flight
```

Leave recovery enabled, keep the launch plane at 0° and press **Return**. The rocket starts at rest relative to the pad. The map already sees it moving east at 465.101 m/s. The two velocities describe the same vehicle in different frames.

| Time from liftoff | What to try | What the reference flight did |
| --- | --- | --- |
| 100 s | Press **/** to inspect the hottest part and the one carrying the highest fraction of its allowable load. | The first engine skin was about 362 K. |
| 142.5 s | Press **Tab** to fly the first stage. Open **M** to see both vehicles. | The booster carried 15,000 kg of reserved propellant. |
| 490 s | Use **G** for manual control. Use **V** for the legs. Leave guidance on for a reference landing. | This is where the `--recovery` shortcut starts, paused. The booster clock counts from separation. |
| 523.725 s | Compare the first contact with the center of pad 02. | The center was 0.861 m short. The lowest foot moved at −1.093 m/s vertically and 0.037 m/s horizontally. 2,669 kg of propellant remained. |
| 1,096.875 s | Switch back with **Tab**. Open **M** to inspect the coast. | The upper stage entered orbit at 338.454 km. Its altitude continues to change. |

These are results of the default simulation on the app's terrain. A different payload, reserve, heading or steering input can change them. Save with **⌘S**, reopen paused, then use **comma** to rewind and **period** to return to the latest state. Start flying from a past state to replace the future.

## 1 · Why the launchpad is moving

[Earth](../../simulation/earth.hpp) uses $R=6{,}378{,}137$ m, $\omega=7.292115\times10^{-5}$ rad/s and $J_2=0.00108262982$ from the [WGS 84 reference constants](https://gpspp.sakura.ne.jp/ppp/JAXA_PPP_20191206a.pdf#page=8). The gravitational parameter comes from the same [catalogue](../../worlds/solar-system/catalogue.hpp) as the ten massive bodies. Coordinates are SI. At JD 2451545.0 TDB the launch meridian lies along ICRF +X. The pole stays along +Z. This is a fixed-pole approximation without a UT1 conversion, precession or polar motion. The contact surface remains spherical with terrain relief.

Rotate the launch axes through the selected angle about the initial pad radius to obtain Earth-fixed coordinates. Let $Q$ rotate those axes through $\omega t$ about +Z. A subscript F denotes Earth-fixed coordinates and I denotes Earth-relative inertial coordinates.

$$
\mathbf r_I=Q\mathbf r_F, \qquad
\mathbf v_I=Q\mathbf v_F+\boldsymbol\omega\times\mathbf r_I.
$$

A point fixed on the equator therefore has inertial speed $\omega R$. The [launch handoff](../../app/orbital_flight.mm) rotates the attitude and adds the frame rate in body axes. The [entry model](../../simulation/entry.cpp) subtracts the spin velocity for drag, heating and parachute deployment. It rotates the point back to the ground longitude at the contact time to query terrain.

While the rocket is in the rotating frame, its acceleration contains the Coriolis term $-2\boldsymbol\omega\times\mathbf v_F$ and centrifugal term $-\boldsymbol\omega\times(\boldsymbol\omega\times\mathbf r_F)$. They also act on the released stage and debris. The aircraft runway and hop exercises still use local flat dynamics. Only their map positions are projected onto the rotating globe.

The launch plane specifies a heading relative to the ground. The achieved inclination also depends on the inherited eastward velocity. In the first westbound trial with recovery enabled, the vehicle reached only 193.445 km. The [guidance program](../../simulation/ascent.cpp) now adds up to 2° of loft to the westward component during the upper turn. A sine-squared envelope makes the adjustment and its slope zero at both ends. The 180° test reached 208.575 km without changing fuel or the 200 km minimum. This trim is an empirical choice for this launcher.

## 2 · Why a booster can tip even at low speed

[Booster dynamics and tests](BOOSTER36.md) follow three coordinates and three rotations. A gimballed engine produces a force and a torque about the changing center of mass. Grid fins need airflow. Jets consume propellant. Each leg tip has the velocity of the mass center plus the contribution from rotation. A slow descent with a fast roll can still strike a foot hard.

The equatorial target stayed 621.700 km east of the pad. The controller predicts where it will come down and can trim the range using brake thrust. The 0.861 m result above applies to one guided descent. The flat-shelf solver test in the booster report has different terrain. There is no general crossrange return planner or spring-damper simulation of the legs yet.

## 3 · What the wing measurements establish

[The aerodynamic study](AERO36.md) digitizes 39 points from [Richard Johnson's Grob 103 Twin II flight report](https://thesoaringpage.com/docs/G103%20Johnson%20Report.pdf#page=2). Sixteen from the first day determine the drag polar. The other 23 test how well it predicts sink rate. On those held-out measurements the RMS error was 0.126 m/s versus 0.136 m/s for the earlier efficiency law with refitted profile drag. Maximum absolute error was 0.300 m/s.

The [wing model](../../simulation/polar.hpp) applies the measured lift-dependent loss together with each panel's geometry. Transferring that term to fictional jets remains an estimate. These data cover steady glides on one aircraft. Powered flight, stall, compressibility and rocket drag still need independent observations.

## 4 · Why two identical parts can fail at different times

[Part temperatures and structural cuts](PARTS36.md) are tracked by stage, type, index and symmetry copy. Heating depends on exposure, cooling and conduction. The load through a tank includes what it supports above it. Bending raises the stress on one side. When the material gets hot its allowable load falls, so it can fail below the thermal limit.

The part graph currently follows attached ascent hardware. Surviving parts keep their history at staging. Detached stages, orbit, aircraft and reentry have no continuing per-part heat graph. Strength, capacity, heat distribution and breakup rules are engineering assumptions. A radiation-only cooling test against an exact solution checks the integration independently of those choices.

## 5 · Why the orbital path no longer closes perfectly

The [tracer solver](../../engine/src/tracer.cpp) advances a massless spacecraft. For every other body it subtracts that body's acceleration of Earth from its acceleration of the vehicle. The ten massive bodies still interact as point masses. The leading correction for Earth's equatorial bulge adds the following acceleration to the spacecraft, with $r=|\mathbf r|$ and $u=5z^2/r^2$.

$$
\mathbf a_{J_2}=\frac{3\mu J_2 R^2}{2r^5}
\begin{pmatrix}x(u-1)\\y(u-1)\\z(u-3)\end{pmatrix}.
$$

At the equator this adds inward gravity. At the pole it reduces the inward pull. An inclined orbit experiences a torque. The ascending node, where it crosses the equator heading north, moves west for the 51.6° example. The [first-order secular prediction](https://ocw.mit.edu/courses/12-540-principles-of-the-global-positioning-system-spring-2012/2e7e22888dd18714ed32cbd3a592c520_MIT12_540S12_lec5.pdf#page=14) for an initially circular orbit is $\dot\Omega=-1.5nJ_2(R/a)^2\cos i$. The Earth-only test predicted −5.00234° in a day. Direct integration gave −5.00083°. Halving the step changed that by about 0.000000002°. The formula averages over short-period changes.

[The map](../../app/flight_map.mm) requests a [gravity-only coast](../../simulation/flight.cpp) from the exact orbital clock, including pulses already executed within the current step. The forecast covers about one instantaneous period, capped at one day or sampled surface impact. The mint path is the main vehicle, coral the booster and gold the ascent already flown. The map uses sampled extrema. The cockpit period and maneuver summary use instantaneous two-body estimates. During ascent or return the curve answers what gravity alone would do from here. It cannot anticipate powered steering, atmospheric forces or later commands.

### Three different checks

1. **Replay.** In a synthetic 400 km, 51.6° orbit, apply an impulse at 11.25 s and predict at 16.25 s. All 199 future positions matched resumed playback exactly. The same test passed with legacy point gravity. This checks shared code paths.
2. **Independent integration.** In a fresh unpowered orbit with the same initial conditions, [SciPy DOP853](analysis/spacecraft.py) evolves all solar states and the spacecraft simultaneously. It evaluates the quadrupole by differentiating the potential. Tightening its tolerance changed hourly positions by at most 0.000478 m. The production world uses velocity Verlet, with four RK4 tracer substeps for each world step. These are maximum differences across 25 hourly samples.

| World steps per day | Spacecraft step (s) | Position difference (m) | Velocity difference (m/s) |
| ---: | ---: | ---: | ---: |
| 1,536 | 14.0625 | 2.37587 | 0.002694 |
| 3,072 | 7.03125 | 0.10506 | 0.0001191 |
| 6,144 | 3.515625 | 0.00523 | 0.00000592 |

3. **Changing the force model.** Keeping the same initial state and other bodies, the independent solutions with and without J₂ were 1,112.24 km apart after one day. That distance includes along-track phase drift as well as a change of plane. With J₂ off, the other bodies alone gave the [earlier 48.156 m difference from a perfect circle](SPACECRAFT.md#what-changes-if-we-keep-only-earth). Neither distance measures error against a tracked satellite. Drag during orbital coast, higher gravity harmonics, radiation pressure and precise Earth orientation remain omitted.

## Reproduce the results

Use the project's Python environment for analysis. The native app does not load Python. The tests use fixed initial conditions without a random seed.

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 7
ctest --test-dir build -R '^(earth|spacecraft_day|booster|part_health|aero_flight_data)$' -V
ctest --test-dir build -j 4 --output-on-failure
cmake --install build --prefix "$PWD"
codesign --verify --strict Perihelion.app
mkdir -p build/036 outputs
python3 experiments/01-solar-system/analysis/spacecraft.py build/spacecraft_tests build/epoch01 outputs/Orbit-0.36.png
python3 experiments/01-solar-system/analysis/aero_polar.py build/aero_polar_tests outputs/Glide-0.36.png
(cd build/036 && ../recovery_tests pictures && ../render_tests continuous)
```

Mission format 16 preserves the new thermal state, rigid booster and history fields. Old orbital saves retain their point-gravity solver for replay. Older local flights can resume with reconstructed fields, including new parts initialized at 288.15 K. Their future trajectories can change under the new forces. Keep the originals when comparing releases.

[Proposed experiments for the remaining vehicle systems](../../design/KSP-STUDY.md#after-036)
