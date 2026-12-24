# Perihelion 0.40 · Dock, refuel and separate

This release combines the four studies originally planned for 0.37 through 0.40. They share the Solar System, controls and flight recorder. Starting the app normally still lets you explore the planets with no mission.

## Try the reference flight

From the repository root on macOS, launch the [installed app](../../README.md#build-and-test-on-this-mac).

~~~sh
open -n Perihelion/Perihelion.app --args --docking
~~~

Press **Space**. The orange rings start 24 m apart. The service module fires its thrusters, slows as it approaches and locks onto the upper stage. **U** opens Systems. The module replenishes the upper stage's RCS tank, then the flow stops. Click **Undock** or press **O**. A spring pushes the vehicles apart. Save with **⌘S** or rewind with **comma** and switch vehicles before capture.

The shortcut runs the ordinary two-stage mission, advances over the day side, fires the upper stage’s reaction-control jets for four seconds and pauses with an assisted approach ready. Its launch history is available all the way back to the pad. You can also press **O** or click **Rendezvous** after achieving orbit with your own rocket. That action introduces one service module with a prescribed nearby initial state. The encounter is a close-range exercise. There's no second launch or long-range rendezvous planner.

| During the encounter | Control |
| --- | --- |
| Begin or cancel assisted approach, then release when joined | **O** |
| Switch between upper stage and service module while separate | **F** |
| Pitch, yaw, roll | **W/S**, **A/D**, **Q/E** |
| Move forward/back, sideways, or down/up | **H/N**, **J/L**, **I/K** |
| Enable upper-stage jets | **R**. The module's jets are enabled independently. |
| Isolate or connect the joined power and RCS lines | **U**, then click the sharing control |
| Monitor module charge, propellant and capture loss | **/** |
| View the same trajectory, then return to the cockpit | **M** |
| Resume single-vehicle planning or descent | Undock, then click **End encounter**. This dismisses the service module. |

Switching to the service module cancels assistance. The navball follows the selected attitude. The top strip shows port separation, relative port speed and face angle. The main orbital speed and altitude readouts refer to the upper stage or the combined center of mass. The full-screen map uses the same primary trajectory and shows the module separately when the markers are far enough apart. The map can stay open during capture. Parking a single orbit, maneuver planning and reentry require ending the encounter.

## Three other experiments in this release

| Study | How to run it | One measured outcome |
| --- | --- | --- |
| [Landing, friction and debris impacts](CONTACT40.md) | Launch with **--recovery**, press **Space**, then **/**. Watch the lowest foot meet the pad and the load change as the booster rocks. | First touch T+523.725 s, maximum stroke 0.180 m, settled T+536.711 s at 0.931 m from pad center. |
| [Fuel and charge](RESOURCES40.md) | Launch with **--flight**. Press **U**, isolate crossfeed, switch off the generator, then launch with **Return**. | At 50 s the aft tank emptied with 200,000 kg still isolated. Reopening crossfeed restored thrust. The 1× and 64× results agreed. |
| [Fin damage, reentry and aircraft stall](DAMAGE40.md) | Use **P** after insertion, then **Return** and **/**. In the aircraft hangar compare direct control and stabilization at large incidence. | A 400 km test return consumed 12.56 kg/m² of shield. With only 0.1 kg/m² initially, the shield failed and impact speed rose from 7.00 to 67.87 m/s. |

These are separate controlled cases. The unmodified stock launcher reaches orbit and returns without the deliberately induced failures. The braking and thermal models use illustrative hardware parameters.

## From two trajectories to one

[Docking](../../simulation/docking.hpp) stores the module's inertial attitude and the differences $\mathbf d=\mathbf r_2-\mathbf r_1$ and $\mathbf u=\mathbf v_2-\mathbf v_1$. Positions are in metres, velocities in m/s and angular rates in rad/s in the [0.36 frame convention](PHYSICS36.md). The reference mission starts at JD 2451545.0 TDB, uses SI internally and has no random input.

The primary follows the usual ten-body and Earth J₂ tracer solution. For the relative state, subtract Earth's local gravity at the two centers. The approximation omits differential gravity from distant sources over this small separation. The model holds the primary position fixed over one 0.125 s relative step, uses a kick, drift and kick for gravity and target thrust, then subtracts the primary's resolved velocity impulse. Leaving the 100 km local volume or reaching Earth's reference sphere ends the encounter.

The service module has a 4,200 kg dry mass, 120 kg of RCS propellant initially, finite thruster force and an equivalent spherical inertia of $3.5m_2$ kg·m² with mass in kg. These are design assumptions. Its solar arrays provide a constant illustrative 1,450 W. The exercise omits eclipse and panel incidence. Guidance requests up to 0.72 m/s of closing speed and 0.32 m/s² of acceleration. A lateral error over 0.42 m or misalignment over 0.095 rad commands a 2 m stand-off. Attitude control also consumes propellant.

A rotating port moves at $\mathbf v+\boldsymbol\omega\times\boldsymbol\rho$, where $\boldsymbol\rho$ points from the center to the port. The capture gate requires closing motion, axial gap at most 0.09 m, total port error below 0.19 m, relative speed at most 0.32 m/s, face angle below 0.09 rad and relative spin below 0.06 rad/s. These are game settings. A failed strike in the port area uses a center-line rebound with restitution 0.2. There is no general mesh collision solver for the orbital hulls or arrays.

### Capture and release

For incoming masses $m_1,m_2$, define $M=m_1+m_2$, $f=m_2/M$ and $\mu=m_1m_2/M$. The orbital reference changes at capture by

$$
\Delta\mathbf r=f\mathbf d,\qquad \Delta\mathbf v=f\mathbf u.
$$

The renderer places the two bodies around that center. The new inertia includes the parallel-axis term $\mu[(\mathbf d\cdot\mathbf d)I-\mathbf d\mathbf d^T]$. Express all quantities in the same axes and solve for the angular velocity after the latch closes.

$$
I_{\rm joined}\boldsymbol\omega_{\rm joined}
= I_1\boldsymbol\omega_1+I_2\boldsymbol\omega_2+\mu\mathbf d\times\mathbf u.
$$

Wheel and internal liquid momentum carry through unchanged at that instant. An inelastic latch can dissipate energy while conserving both momenta. On release the two centers inherit the assembly's angular motion. A spring adds 0.22 m/s of relative speed along the line of centers with equal and opposite impulses.

The joined vehicle can use the upper-stage actuators. The service link transfers up to 0.5 kg/s of RCS propellant to the rocket and balances charge at up to 1,200 W. The assembly's inertia is recomputed as propellant moves. The link closes on separation. This model connects one rocket nose and one service module. Arbitrary multi-port stations and main engine fuel exchange remain open work.

[The orbital timeline](../../simulation/flight.cpp) records a reference shift alongside the velocity impulse. [Mission format 17](../../app/checkpoint.mm) saves port geometry, controls, resource ledgers, shield, fin damage and leg state. Replaying a recorded encounter advances hardware but does not apply the same orbital impulse twice. Older saves initialize missing systems with defaults. New forces can change future trajectories from those older starting points.

## Checks and measurements

- [Momentum test](../../simulation/tests/docking.cpp). In an offset, spinning capture the linear momentum residual was zero to reported precision. The angular momentum residual about the incoming bus center was $1.36\times10^{-12}$ kg·m²/s. The latch dissipated 53.685 J. A head-on case separately checks the exact inelastic energy loss $\mu u^2/2$. Tests reject fast and offset approaches and check for a port crossing between ticks.
- **Refinement.** Against a 1/128 s reference with the Earth anchor fixed for the test, 60 s relative coast errors were 2.47 × 10⁻⁷ m, 6.15 × 10⁻⁸ m and 1.52 × 10⁻⁸ m at 0.25, 0.125 and 0.0625 s. This isolates integration of the relative equation. It cannot measure the effect of omitting external tides or using an approximate inertia.
- [Integrated flight](../../app/tests/recovery.mm). The day-side approach latched at 37.25 s with 0.082 m port separation and dissipated 16.98 J. The rocket received 3.40 kg of RCS propellant. Saving ten seconds into approach, reopening, capturing, releasing and rewinding across the event reproduced the orbital states. A separate save during leg compression reached the same settled state.
- The [aircraft data comparison](DAMAGE40.md) retains a large post-stall error near 18°. The drag continuation above Mach 0.82 is an extrapolation. These checks do not establish an overall accuracy ranking against another simulator.

## Reproduce on macOS

From the repository root, with the [existing environment](../../README.md#build-and-test-on-this-mac), run

~~~sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 7
ctest --test-dir build -R '^(contact|debris|resources|damage|docking|recovery)$' -V
ctest --test-dir build -j 4 --output-on-failure
cmake --install build --prefix "$PWD"
codesign --verify --strict Perihelion.app
open -n Perihelion.app --args --docking
~~~

For the local movie, stills and practice saves, choose a fresh output directory. The film consumes three simulation seconds per screen second and runs for 20 s at 24 frames per second.

~~~sh
cmake --build build --target flight_film --parallel 7
out=$(mktemp -d "$PWD/build/flight40.XXXXXX")
(cd "$out" && ../recovery_tests pictures && ../flight_film Docking.mp4 --docking)
echo "$out"
~~~
