# 0.33 · Landing, moving fuel and flight history

These are the design and controls for the local 0.33 source. The build, calibration and replay comparisons are pending. The existing app bundle is from 0.32.

## Fly it on macOS

When ready to build, run these commands from the repository root. They leave the previous app in place and launch the new bundle in the build directory.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --target PerihelionApp --parallel
open -n Perihelion/build/Perihelion.app --args --aircraft
```

Press **Return** to roll out and again to start the takeoff run. **A / D** steer. After liftoff use **V** to retract or extend the wheels. **B** applies the main wheel brakes while held. Those two keys keep their previous meanings on a rocket. Open **U** for the selected tank and **/** for flight data.

| While flying | Effect |
| --- | --- |
| Comma | Start rewinding, or stop rewinding |
| Clock button | Open or close the history strip |
| Drag on the strip | Pause at a chosen point |
| Space | Pause or play the recorded flight forward. At the end, resume live flight |
| Home / End or period | Home returns to the first recorded instant. End and period jump to the latest |
| Take control or steer | Replace the future after the selected point |
| ⌘S / ⌘O | Save or reopen a mission with its recorded history |

Save a named copy before branching if you want to compare two approaches. A camera move, map toggle or fuel inspection leaves the future in place. Reset starts another attempt. The recording belongs to the flight, so save before leaving a result or committing a completed return.

## Why some fuel moves

For a partially filled tank, a lateral acceleration pushes the free surface out of level in the vehicle frame. Treat each liquid centroid displacement **x** as a damped oscillator transverse to the tank axis. The first mode obeys

$$
\ddot{\mathbf x} + 2\zeta\omega\dot{\mathbf x}+\omega^2\mathbf x
= -\mu\,\mathbf a_{\perp}, \qquad
\omega^2 = (0.24\,\mathrm{s}^{-1})^2 +
|a_{\parallel}|\,k\tanh(kh), \qquad k=1.84118/R.
$$

Here `h` is fill depth in metres, `R` is effective radius, `μ` is a dimensionless participation factor and `ζ` is damping. The forcing uses specific acceleration, including the effect of rotation at the tank. During free fall the shell and liquid accelerate together under gravity. Applying local gravity again to the liquid would produce a fictitious settling force.

[slosh.hpp](../../simulation/slosh.hpp) solves each fixed-load substep analytically and bounds motion at a wall. Empty and full tanks have no mobile mode. The displaced liquid changes mass center, inertia and angular momentum. A moving centroid can keep rotating the vehicle after the pilot releases the stick. The tank view marks the reference and moving centroid. The enlarged reticle is projected on screen, while the millimetre readout uses all three components.

The mode represents an equivalent circular tank. Damping, travel, the weak coast restoring term and mobile fraction are model choices. It does not resolve free-surface breakup, propellant pickup, cavitation or the transient due to instantaneous orbital circularization.

## What happens at touchdown

The aircraft uses a local flat runway with +X forward, +Y up and +Z right at rollout. Each wheel has its own contact location. For a hub at **r** relative to the mass center, the rigid part of its velocity is **v** + **ω** × **r**. A banked arrival can load one main wheel first, creating a roll moment **r** × **F**. A single altitude threshold cannot produce this response.

The strut spring responds to compression and the damper responds to compression speed. Grip depends on normal load, longitudinal slip and sideways motion. The tire's surface speed depends on wheel radius and spin. Brakes oppose spin on the main wheels. Nose steering takes time to turn. A safe contact begins rollout, which still permits motion and braking. Excessive loads or an airframe strike can end the flight. Retraction takes 2.8 seconds. The rendered hubs, tires and struts follow the physics state.

The aircraft solver runs at 120 Hz. Tire coefficients and failure limits are illustrative. This is a dry, flat runway model. Landing legs for a reusable rocket, wet pavement and a deformable runway are outside this version.

## Rewind without reversing friction

A vehicle at the right altitude and speed can still have the wrong future. Two examples are identical aircraft with opposite wheel spins and two half-full tanks whose centroids are crossing the center in opposite directions. A useful restart needs both positions and rates.

[history.mm](../../app/history.mm) records a state at pilot input changes, phase transitions and regular intervals. The largest ordinary gaps are 2 s for aircraft and hops, 8 s for ascent, 16 s for return and 60 s for orbital flight. Quarter-nanosecond units keep quarter speed integral. The recorder seeks to the nearest earlier state and advances the same dynamics forward. There is no random seed. Recorded input is separate from the keyboard held now.

The ascent solver uses 8 outer steps per second and liquid substeps. In orbit the 8 Hz controller uses four substeps per command. The solar trajectory already contains the accepted translation impulses. Replaying a command advances propellant, angular momentum and attitude while the trajectory supplies its recorded change in velocity. Branching discards later commands and impulses together.

The active flight map opened with **M** uses the same flight clock. After accepting an orbit, the independent tracking station can advance planetary time without sampling the vehicle controls. On return to flight, the recorder reuses the recorded hardware where available. Across a map-only gap it preserves the last hardware and joins the two recorded segments at a cut. The existing point-mass return uses its own thermal and parachute state with the prior upper stage parked.

## Evidence still needed

For a later run, save during a bank with unequal fuel loads, during wheel compression and after an RCS pulse. Compare the same physical tick after rewind, replay and reopening. Include quaternion sign equivalence, body rates, tank masses, liquid offsets and velocities, wheel spin and stroke, and impulse count. A second approach should branch before contact. Compare a static spring load and a damped free decay with analytic solutions, then repeat at half the step. No error or runtime measurements are reported for 0.33.
