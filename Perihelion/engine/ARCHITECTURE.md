# Perihelion’s physics engine

**Architecture proposal · review after 0.6**

**0.10 update.** [The first spacecraft](../experiments/01-solar-system/SPACECRAFT.md) implements the unpowered case. A separate [test particle](include/perihelion/tracer.hpp) feels gravity from the ten sources. [Flight](../simulation/flight.hpp) stores the orbit, insertion step and replay states. Powered vehicles, part assembly and mission events remain proposals.

**0.7 update.** [The first world session](../simulation/solar.hpp) now drives [the moving Solar System](../experiments/01-solar-system/SOLAR.md) and its command-line experiment. The first implementation milestone below is complete. Vehicle and mission sections remain proposals.

[Current implementation](README.md) · [Evidence from the stock file study](../design/KSP-STUDY.md) · [Interactive tank example](../design/feed-study.html) · [Development sequence](#implementation-order)

Imagine placing a probe in orbit. You plan an eight-second burn and see the new path. Then you close a valve. The spacecraft still carries the tank, but the engine can reach only three seconds of propellant. The path should change **before you commit to the maneuver**. Rewind, release the tank and try again. The engine runs for the same three seconds, yet the lighter craft gains more speed.

That one decision exercises vehicle design, mechanical connections, fuel supply, flight dynamics, prediction and replay. It also gives us an answer we can calculate on paper. This is the kind of test we should design around.

## 1. One universe that runs on its own

The first product is a world that advances with zero players, vehicles or missions. Adding a spacecraft should require a starting state and commands. The same run should work in the Mac application, a command-line test or a batch of mission attempts.

**Already working in 0.6.** [The C++ library](src/binary.cpp) advances mutually gravitating point masses with fixed-step velocity Verlet. [The sandbox playback code](../app/scene.cpp) already computes guides on copies and rewinds by restoring earlier states. [The catalogue](../worlds/solar-system/catalogue.hpp) provides a single verified starting epoch. The astronomical map shows that fixed instant. The other sections below describe future work.

```text
     Mac controls       scripted pilot       batch search
           └───────────────────┼───────────────────┘
                       timed commands
                               ↓
 world definition ───────→ Session ←────── optional vehicle designs
                         clock • log
                       checkpoints • IDs
                               │ asks for a candidate state
                               ↓
            ┌──────────── C++ dynamics ─────────────┐
            │ Massive bodies → gravitational field  │
            │ Tank network → thrust → flight state  │
            │ Events → split, stop or continue      │
            └──────────────────┬────────────────────┘
                               ↓
                    accepted state + events
                ┌──────────────┼──────────────┐
             map view     mission scoring    recorder
                                                ↓
                                     independent analysis
```

Read the arrows as a flow of data. Code dependencies point inward. The C++ library can be tested without windowing, file dialogs, mission rules, Python or a game installation. A mission may request a burn or an end to a run. Only the session can commit the resulting state.

### Where each decision lives

| Owner | Inputs and outputs | Boundary |
| --- | --- | --- |
| `worlds/solar-system/` | Validated body IDs, gravitational parameters, epoch and initial vectors → immutable world definition | Keep held-out dates inside experiment tests. A synthetic world can supply the same fields with an arbitrary time origin. |
| `engine/` | Current physical state and force inputs → proposed state, diagnostics and event candidates | Own gravity, propagation, frames and later vehicle equations. Preserve the existing C++ library and public binary tests. |
| `simulation/`, proposed | World, vehicle designs and ordered commands → independent session, checkpoints and recorded events | Own simulation time, identity, branching and recovery. No camera or keyboard knowledge. |
| `app/` | Read-only state, forecast and camera → pixels. Player actions → commands | Keep windows, input mapping, time requests, file dialogs and optional display interpolation here. |
| `experiments/` | Scenario, guidance, scoring rules and reference checks | A mission can be removed without stopping the Solar System. A planner must submit the same commands as the player. |

Keep a small set of C++ value types and functions. Add a new library or directory only when its first user exists. A parts catalogue, vehicle editor and flight integrator can arrive at different times.

### The boundary to change first

Today [`Playback`](../app/scene.hpp) chooses the synthetic clock from the body count. More than two bodies imply 16,000 steps per **reference binary period**. [Insertion](../app/scene.cpp) shifts to a new center of mass. Those are sensible rules for the current exercise. Applying them to a dated Solar System would give its clock the wrong meaning and could change its reference frame.

For the next world, pass an explicit schedule and frame into a headless session. Keep the existing sandbox as a compatibility client. Start at `solar::initialState()` and preserve catalogue IDs alongside the ordered solver array. A ninth body, a camera shortcut and a catalogue ID are three different concepts. The astronomical view and command-line runner should read the same session API. A session with no spacecraft needs only the current gravity solver.

## 2. State, identity and units

The following are proposed contracts. A definition answers *what can this object do?* A state answers *what is happening to this particular object now?*

| Record | Contents | Lifetime |
| --- | --- | --- |
| `WorldDefinition` | Model version, initial epoch, frame, time scale, source IDs, constants, initial SI states, integration settings | Immutable across attempts |
| `PartSpec` | Dry mass in kg, attachment frames, capacities and optional engine, tank, control or separation capabilities | Shared immutable data with a version and source |
| `VehicleDesign` | Installed part IDs, reference to each spec, poses, joints, named ports, directed resource routes and initial loads | A checked blueprint. Editing creates a new revision. |
| `WorldState` | Ordered planet states, elapsed time, vehicle states, current ID allocator | Owned independently by each branch |
| `VehicleState` | Vehicle ID, position, velocity, current members, active connections, valve states, tank contents, selected modes and control settings | Changes with flight. Add attitude, angular rate and actuator state only when modeled. |
| `Command` | Effective simulation instant, sequence, target ID, action, frame and parameters in SI | A request such as igniting a specific engine. Store the accepted order. |
| `Event` | Actual time, cause, affected IDs, pre/post quantities and any failure reason | An observation such as fuel exhaustion. Recompute and compare on replay. |

Use distinct ID types for celestial bodies, vehicles, installed parts and designs. Never use a display name or array index as a durable identity. Assign IDs deterministically. Keep part IDs across staging. Retire a split vehicle ID and issue one new ID per connected component, with parentage recorded. A command addressed to a retired vehicle must fail visibly. The camera can follow the component containing the selected part. Camera selection cannot retarget an engine.

Use binary64 SI internally, including m, m/s, s, kg, N, J, W and radians. Convert at the boundary, require finite inputs and make quantities with ambiguous units impossible to load. Store gravitational parameters in m³/s². Elapsed seconds are separate from the initial date. For the archived world use geometric ICRF axes, Solar System barycenter origin and JD 2451545.0 TDB. Keep the Sun free. System 3 already includes Earth and Moon. Replace the aggregate before enabling separate Earth and Moon gravity. Never orbit an apparent Earth surface at the system barycenter.

### A location needs a frame and an instant

Keep inertial positions and velocities authoritative. To draw the world around a target subtract its simultaneous inertial state. For a rotating frame, let $R$ map local components to inertial components, $O$ be the moving origin and $\boldsymbol\omega$ the frame angular velocity expressed locally. Then

$$
\mathbf r_I=\mathbf r_O+R\mathbf r_L,\qquad
\mathbf v_I=\mathbf v_O+R(\mathbf v_L+\boldsymbol\omega\times\mathbf r_L).
$$

The second term comes from differentiating the moving axes. A vehicle parked on a rotating pad has zero local velocity and a nonzero inertial velocity. Test that case and the inverse transformation in both directions. The distinction between transforming a position and a whole state is also central to [NAIF’s frame documentation](https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/C/req/frames.html).

For a prograde command specify the reference body, take the instantaneous relative velocity and normalize it. Reject an undefined direction at zero relative speed. Distinguish a direction frozen at ignition from tracking prograde throughout a burn. A camera-relative direction has no place in the saved physics command.

## 3. What moves what?

### The universe supplies gravity

A planet has two roles. It feels acceleration and contributes to the field. A small spacecraft can initially be a **test particle**. It feels the complete field, while we neglect its tiny gravitational effect on the planets. It still has positive inertial mass, which determines its response to thrust.

For spacecraft position $\mathbf r$, let $\mathbf d_i=\mathbf r_i-\mathbf r$. The proposed first powered model is

$$
\dot{\mathbf r}=\mathbf v,\qquad
\dot{\mathbf v}=\sum_i\mu_i\frac{\mathbf d_i}{\lVert\mathbf d_i\rVert^3}
+\frac{T}{m}\hat{\mathbf u},\qquad
m=m_\mathrm{dry}+\sum_j m_j .
$$

Here $T$ is delivered thrust in N, $\hat{\mathbf u}$ its inertial unit direction, and $m_j$ the propellant still on board in kg, including inaccessible fuel. Both acceleration terms have units of m/s². The engine should display the contributions separately. A mission can disable propulsion entirely for a coasting tracer.

The current [pair loop](src/binary.cpp) requires positive $GM$ for every source. Keep that contract. Add a one-way field evaluation at a position when tracers arrive. Never give a probe a made-up planetary mass to get it past the checks. With $N$ massive sources and $K$ test particles a simultaneous evaluation needs $N(N-1)/2$ mutual pairs and $NK$ directed contributions. No probe-to-probe forces are assumed. For a body massive enough to affect the planets, add a real source and recompute that branch.

### A vehicle is assembled before it is flown

1. **Build.** Give each placed part an ID and a pose relative to the design. Check units, positive total mass, allowable fill, unique connections and compatible ports. Reject unknown required targets. Represent an unused optional port explicitly as empty.
2. **Connect.** Use a parent tree for placement. Resolve the actual mechanical graph, including later braces and docking links. Build separate directed routes for each resource. A closed valve leaves the mass and joint intact. Initially allow a single engine and an ordered list of feed tanks. Reject ambiguous priorities or unsupported competing consumers.
3. **Compile.** Start with one translating point per connected vehicle. Sum dry masses and current loads. Draw as many parts as desired. A 100-part welded rocket can translate as one object. That approximation cannot predict bending, attitude or joint failure.
4. **Evaluate.** For each force evaluation, read the same candidate state, resolve engine mode and reachable supply, and return force and consumption rates. A trial evaluation must never spend fuel in the live vehicle. Integrate and commit all accepted changes together.
5. **Separate.** At a scheduled instant remove the specified mechanical links, recompute connected components, invalidate routes crossing the split and recompute supply. Each tank and its contents have exactly one owner afterward. A brace left across the cut prevents separation. For a point model allow only an ideal release with inherited velocity and zero separation impulse. Resolve collisions and actual ejection geometry in a later model.

For an ideal vacuum rocket use a positive effective exhaust speed $c$ in m/s. Propellant consumption is $T/c$ kg/s. The vehicle loses that mass. The momentum leaving in the exhaust is already represented by thrust. An electrical store follows its own rate in J/s. Only physical propellant enters the mass sum in this model. See [NASA Glenn on thrust and specific impulse](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/specific-impulse/).

## 4. A prediction we can check by hand

[Open the interactive fuel diagram](../design/feed-study.html) and select **Valve closed** at 8 s. Predict the effect of releasing the tank before looking at the result.

This is an original synthetic design example in an inertial frame, starting from rest at elapsed time zero. Ignore gravity, drag, rotation and release impulse. Apply a constant 12,000 N along +x while fuel is available. Use $c=3{,}000$ m/s, a core of dry mass 800 kg with 12 kg propellant, and an auxiliary tank of dry mass 80 kg with 36 kg propellant. Draw from the auxiliary first if connected. These deliberately simple numbers are illustrative. No epoch, seed or measured engine data enter the calculation.

The engine consumes $12{,}000/3{,}000=4$ kg/s. With no other forces, $dv=(T/m)dt=-c\,dm/m$. Integrating gives the [ideal rocket equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/ideal-rocket-equation/).

$$
t_b=\min(t,\ m_\mathrm{reachable}/4),\qquad
m_f=m_0-4t_b,\qquad
\Delta v=c\ln(m_0/m_f).
$$

Here the 4 in both expressions has units of kg/s. $m_0$ is the mass just after the chosen setup and before ignition.

| Setup at ignition | Mass at ignition | Burn by 8 s | Vehicle mass at 8 s | Ideal speed gain |
| --- | ---: | ---: | ---: | ---: |
| Valve open | 928 kg | 8 s | 896 kg | 105.274 m/s |
| Valve closed | 928 kg | 3 s | 916 kg | 39.046 m/s |
| Tank released | 812 kg | 3 s | 800 kg | 44.666 m/s |

**Why the last two differ.** Both expel 12 kg and receive 36,000 N·s of thrust impulse. The closed tank still rides along, so every newton produces less acceleration. The released tank carries away its own 116 kg. In every case the flying mass plus the detached mass plus the exhaust adds up to 928 kg.

These are analytical targets, independent of any integration step. The diagram evaluates them directly. A future numerical flight model must reproduce them with decreasing error as its step shrinks. For a gravitational flight, report integrated thrust per unit mass separately from the total change in velocity.

**Reproduce on macOS.** From Dorian Dynamics run `open Perihelion/design/feed-study.html`. At 8 s compare all three settings with the table. With the valve open, move from 8.75 to 9.00 to 9.25 s. The auxiliary supply falls from 1 to 0 kg, then the core drops from 12 to 11 kg. Thrust remains 12 kN. At 12.00 s the engine cuts off. Moving to 15.00 s should add three seconds of coasting with the same 159.329 m/s speed.

In the browser check I sampled each setup from 0 to 15 s every 0.25 s, including the endpoints. All 183 displayed states passed the mass, timing, supply and thrust checks. Reconstructing the final mass from the displayed tank contents and computing $c\ln(1+m_\mathrm{expelled}/m_f)$ gave a maximum difference of 0.00049834 m/s against the three-decimal display. This measures rounding in the teaching example. It says nothing about future numerical integration error.

## 5. Advance, predict and rewind

### One owner of time

An initial interface can be this small. These are design sketches, with no new C++ API in 0.6.

```cpp
Session start(const WorldDefinition& world);
Receipt enqueue(Session& run, Command request);
AdvanceResult advanceTo(Session& run, Instant target);
Checkpoint saveState(const Session& run);
Session branchFrom(const Checkpoint& saved);
Observation observe(const Session& run, Frame frame);
```

An instant is on the physical timeline. Identify scheduled instants by integer ticks at a declared resolution and give equal-time commands a stable sequence. For fixed-step worlds derive time from the integer step count and the configured step. Preserve the existing synthetic clock for legacy files. Store an event between ticks as a resolved substep offset with its time tolerance. A display fraction never schedules a burn implicitly. Show the effective command time if the UI rounds it.

**First implementation.** A solar-only session advances whole, fixed Verlet steps. Return the last completed time, requested time, stop reason and any display fraction. A forecast advances a copy with the same step. If the machine falls behind, slow the playhead or skip frames. Never stretch a step to catch up.

**When vehicles arrive.** Keep a fixed planetary grid. Compute the next planetary endpoint privately and expose a time-tagged interval to the one-way vehicle model. First verify coasts against a synchronized calculation with a common fine step. For smaller flight steps, evaluate the sources at each required time using a tested interpolation such as cubic Hermite from endpoint positions and velocities. Require agreement with directly refined source states at interior times and with a refined integrated trajectory. Include interpolation in the error budget. If it fails, refine the grid. A vehicle event cannot shorten or restart the underlying planet grid. Save the bracketing states and phase if a flight stops inside an interval. This shortcut depends on negligible back-reaction.

Use velocity Verlet for resolved position-only gravity. For smooth powered intervals first test classical RK4 on position, velocity and fuel together. Evaluate the mass and force at each trial stage. The thrust and resource equations can depend on time and state, so the existing cached gravity kick alone is insufficient. Report the method and step for each system. Require numerical comparisons before enabling faster approximations. The [integrator review](../DESIGN.md#which-integrator) describes the trade-offs.

### Never advance across a discontinuity blindly

For the proposed powered session, repeat the following until the target is reached.

1. Find the next scheduled command and the next planetary boundary. Limit the trial interval accordingly. Compute any known depletion time from reachable amount and consumption rate.
2. Advance only the smooth part of the interval. Use the pre-event force through its left limit. If a state-dependent event is possible, bound the interval and localize the earliest crossing to a recorded tolerance. Refine or stop when unresolved. Checking both endpoints alone can miss a fast flyby.
3. At the boundary, settle physical limits first, including exhaustion. Apply same-time commands in logged order. After each topology change, rebuild ownership and routes before evaluating the next command. A new valid source may allow immediate continuation. Reject commands to stale IDs. Record all decisions.
4. Check finite values, mass balance, nonnegative stores and unique ownership. Commit the candidate, ordered events and command cursor atomically. On numerical failure retain the last complete state and report the time, involved IDs and cause. Publish the observation only after the commit.

For the closed valve, a request to advance from 0 to 8 s must produce 3 s of thrust and 5 s of coast. With the valve open the first supply switch occurs at 9 s. Thrust can continue on core propellant until 12 s. Test boundaries a tick before, exactly at and a tick after each transition. A depleted resource must not repeatedly trigger a zero-duration event.

### What changes when you change the past?

| Player action | Session behavior |
| --- | --- |
| Drag a proposed maneuver | Branch from the current state and run the proposed commands there. Mark the guide with its starting revision and assumptions. Discard stale predictions. |
| Commit a burn | Add the accepted command to the live log. Compare actual ignition, cutoff, fuel and position to the plan at matched instants. |
| Rewind without editing | Restore the closest earlier checkpoint and replay forward, including resource events. Never refill a tank by integrating a burn backward. |
| Edit after rewind | Preserve the parent. Fork at the chosen event boundary, inherit the accepted past, invalidate future checkpoints in the child and require explicit retention of any later commands. |
| Save during a burn | Store the active mode, remaining fuel, command cursor, future commands, event phase and numerical state. A restored burn cannot ignite twice. |

Version the snapshot. Include the exact initial definition or its verified local reference, model and solver revisions, frame, epoch, grid, branch lineage, ID allocator, all active state, log, checkpoints and any random generator state. Recompute only caches determined uniquely by these data. Keep view preferences separate. Load into a temporary session, validate IDs, units, references, bounds and replay consistency, then replace the live run. Keep [formats 1–3](../app/TIMELINE.md) readable through the existing sandbox path. Unknown physics versions require an explicit migration or a clear rejection.

## 6. What we defer and why

**Rotation.** Give a rigid assembly a center of mass, body-to-inertial unit quaternion, body angular velocity and inertia tensor about the center. A force applied away from that center produces a torque. With fixed mass distribution and all quantities in body axes,

$$
\boldsymbol\tau=\sum_k(\mathbf p_k-\mathbf r_\mathrm{cm})\times\mathbf F_k,\qquad
I\dot{\boldsymbol\omega}=\boldsymbol\tau-\boldsymbol\omega\times(I\boldsymbol\omega).
$$

Test a torque-free principal-axis spin and an off-center force first. Fuel redistribution and exhaust angular momentum require a separate balance before generalizing the fixed-inertia equation. On a spinning separation, each new center inherits $\mathbf v_\mathrm{cm}+\boldsymbol\omega\times\Delta\mathbf r$ in common axes. Check total linear and angular momentum including spin and orbital terms. Internal separation impulses must sum to zero. See [MIT’s rigid-body dynamics notes](https://ocw.mit.edu/courses/16-07-dynamics-fall-2009/5e1d8699338146e5127080b880b906d6_MIT16_07F09_Lec28.pdf).

**Atmosphere and landing.** A local flight model needs a rotating body, surface geometry, wind and an atmospheric profile. Compute air-relative velocity in common axes. For simple drag use $\mathbf F_D=-\tfrac12\rho C_D A\lVert\mathbf v_\mathrm{air}\rVert\mathbf v_\mathrm{air}$, where $\mathbf v_\mathrm{air}$ is vehicle velocity minus air velocity. Pair each coefficient with its reference area and range of validity, as explained by [NASA Glenn](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/). Check zero relative wind and nonpositive drag power in the air frame. Thermal state, terrain contact and deformable joints each need separate validation. For the booster study [Vector](../../Vector/README.md) owns the local model. Hand over the time-tagged state once and verify the inverse conversion. Avoid applying gravity in both solvers.

**Scale.** Start with one reproducible CPU run. Then parallelize independent attempts, sharing immutable inputs. Reuse a planet trajectory only after interpolation checks. For 10,000 attempts retain summary metrics and selected replays. A camera approaching a vehicle may load more geometry. It must never silently change the force law. Keep numerical error, differences from astronomical reference data and differences from the player's plan as three separate measurements.

## Implementation order

The existing [world roadmap](../DESIGN.md#roadmap) stays in force. This review adds no flight features to the app.

| Order | Smallest useful result | Evidence required before relying on it |
| --- | --- | --- |
| Complete in 0.7 | A dated, mission-free Sun and eight-system session, shared by map and runner | Keep the 0.6 tests. Repeat the existing six-date study with refined steps, DOP853 and all 54 reference residuals. Changing camera or warp must leave states at matched steps unchanged. |
| Resolve the local world | Replace system 3 with Earth and Moon, then explore, save and replay | Verify the barycenter and the separate trajectories. Reject overlapping mass. Restore a dated run and compare with uninterrupted playback. |
| First passive vehicle | A one-way tracer in the same world, then the Roadster study | Check a circular single-source case and refinement. Require identical massive-body states on the same build and grid with and without the tracer. |
| First controllable flight | One craft, one engine, one timed burn, preview and retry | Check the three analytical cases above at 0.8, 0.4 and 0.2 s, splitting at events. Compare time, mass and speed under refinement. Include a save mid-burn, a command at depletion and a replay at different display rates. |
| Construction and staging | Assemble a core and a detachable tank | Test closed feed, broken references, extra braces, separation across multiple routes and mass and momentum budgets. |
| Later flight models | Attitude control, atmospheric flight and contact | Validate one effect at a time against independent references before combining them. |

The most important question after each addition is whether a player can explain a different outcome by pointing to a changed input, a physical law and a measurement.
