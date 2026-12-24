# Perihelion · Engineering design

**Version 0.45 · [Earlier measured results](experiments/01-solar-system/README.md#measured-results)**

[First orbit and derivation](experiments/01-solar-system/BENCHMARK.md) · [Roadmap](#roadmap) · [First film](#first-film) · [Project status](../PROGRESS.md)

**Product direction.** Perihelion is being built as a scientific spaceflight game set in our Solar System. The player should be able to explore with no mission loaded, design a spacecraft, fly it, see where the plan went wrong and try again. A lightweight 3D map should make the next decision easy to see. Put the measurements and equations one level deeper so players can investigate a surprising result. [How missions should play](#how-missions-should-play)

**Implemented in 0.1.** A headless C++20 binary integrator with independent clocks, fixed steps, CSV recording and six CTest checks. Python evaluates the closed-form solution, conservation and order, then produces two plots. All three resolutions passed the original numerical thresholds.

**Implemented in 0.2.** The [Mac application](app/README.md) runs the same binary in a perspective view. It adds orbital camera controls, panning, zoom, focus, orbit forecasts, pause, single stepping and adjustable time compression. It uses 4,000 velocity Verlet steps per orbit and interpolates for display only. Visual radii are enlarged. The engine still treats both bodies as point masses. The map contains a synthetic binary. Real ephemerides and missions are future work.

**Implemented in 0.3.** The [timeline](app/TIMELINE.md) supports 0.25× to 128× playback, backward playback, single steps in either direction and scrubbing. A checkpoint at each nominal orbit boundary allows forward replay to any earlier time. Snapshot format 1 includes the history up to the saved instant, the current whole-step state, the display fraction, camera, solver settings and speed. Loading starts paused. This format is specific to the circular binary.

**Implemented in 0.4.** [Edit orbit](experiments/01-solar-system/ELLIPSE.md) creates a separate preview with eccentricity from 0 to 0.80 and inclination from 0° to 180°. Hold the relative semimajor axis at 100,000 km. Set the position at periapsis on +x and tilt the velocity around that axis. A fixed step per run resolves the faster motion near periapsis. Saving now includes the settings in format 2. Format 1 remains readable.

**Implemented in 0.5.** [Mutual gravity](experiments/01-solar-system/MUTUAL-GRAVITY.md) advances an ordered list of massive bodies. The editor appends bodies up to a total of nine, moves to the new barycentric frame and starts a fresh timeline. It shows a forecast, elapsed paths, gravity directions and a breakdown of the acceleration of a selected body. Three or more bodies use snapshot format 3. Close approaches that violate the step guard pause playback.

**Implemented in 0.6.** [The fixed Solar System reference](experiments/01-solar-system/EPOCH.md) shows nine archived geometric ICRF states at JD 2451545.0 TDB. The importer validates the returned DE441 metadata and joins the corresponding DE440 gravitational parameters by system ID. The Mac map and `epoch01` share a compiled SI catalogue. The optional Sun-relative display subtracts the solar state without changing the model. The interactive sandbox continues to use synthetic initial conditions.

**Design review before 0.7.** [The stock file study](design/KSP-STUDY.md) informed our [engine architecture proposal](engine/ARCHITECTURE.md). Try the [interactive tank example](design/feed-study.html) at 8 s to see how connections change a burn. The example evaluates an analytical model independently of the app.

**Implemented in 0.7.** The [moving Solar System](experiments/01-solar-system/SOLAR.md) advances the Sun and eight planetary systems from the validated epoch. A dated session shared with the headless runner provides daily checkpoints. The 28.125 s grid passed the stage 6 criteria. The other six dates are inputs to the analysis alone.

**Implemented in 0.8.** [Earth and the Moon](experiments/01-solar-system/LUNAR.md) are separate gravitating bodies with one timeline. The close-up tracks their shared center of mass. A synchronized overview shows that center orbiting the moving Sun. The first 365 days passed the stage 7 numerical checks. The day 365 barycenter discrepancy increased from 56.23 km to 60.77 km. The Moon relative to Earth differed from Horizons by 19.45 km.

**Implemented in 0.9.** [Solar snapshots](app/TIMELINE.md#solar-system-snapshots-in-09) preserve the entire visited interval, including the part after a rewound playhead. The restored run starts paused and verifies the current state by replay. A separate process matched uninterrupted integration after extending the reopened run. File versions 1 to 3 retain the sandbox's original branching behavior.

**Implemented in 0.10.** [The first probe](experiments/01-solar-system/SPACECRAFT.md) is a test particle moving relative to Earth along nonrotating ICRF axes. It experiences Earth's central field and each external body's differential acceleration. The world still uses 28.125 s velocity Verlet steps. Four local RK4 steps per world step resolved a 400 km, 51.6° orbit with a maximum sampled one-day position difference of 0.10408 m against DOP853. Flight checkpoints and the insertion event travel with the solar clock in [format 5](app/TIMELINE.md#spacecraft-snapshots-in-010).

**Implemented in 0.11 through 0.15.** [The connected exercise](experiments/01-solar-system/FLIGHT.md) joins a two-stage launch, orbital transfer and capsule return. The small landing-range vehicle has separate manual and automatic controls. The orbital planner predicts one ideal impulse at a time, records executed Cartesian changes and can locate the next apsis to plan circularization. Launch and descent use separate nonrotating Earth models with illustrative atmosphere and drag. Local scenes hold the world clock until the user accepts the result. The launch handoff transfers full position and velocity at a whole solar step. The orbital probe still uses gravity alone between ideal impulses.

**Implemented in 0.16 through 0.25.** [Continuous flight](experiments/01-solar-system/CONTINUOUS-FLIGHT.md) adds configurable rockets, an adaptive globe, native Metal rendering, shared atmospheric equations, torque-controlled 3D ascent, automatic orbital handoff and terrain-aware return. The solar timeline used in the chase view is provisional. Opening the map or planner accepts the result. Format 7 stores the achieved state and impulses.

**Implemented in 0.26.** [Restartable flights](app/TIMELINE.md#saving-rockets-and-resuming-flights-in-026) separate portable rocket designs from mission checkpoints. Format 8 preserves both the staged vehicle and the state required to continue its current flight. A private recovery slot is available after normal exit from an active flight.

**Implemented in 0.45.** [Runway 36](experiments/01-solar-system/RUNWAY45.md) shares its graded ground, markings and coordinates with the launch campus. Aircraft integrate in local north, up and east coordinates at 120 Hz. Map positions and velocities come from the same ground projection and its time derivative. Aircraft can start between planetary integration steps. During flight the solar epoch is the launch anchor plus elapsed aircraft time. Recovery commits this epoch once. A straight-in assist commands flaps, attitude and thrust while the ordinary gear model decides touchdown. The hangar can separately initialize a 3° final approach.

[Flight controls](experiments/01-solar-system/KEYS45.md) route Esc before the current view handles input. The pause menu suspends wall time at the application boundary and keeps the selected camera, replay direction and solver state in place. Flying or landing commands enter history. Mouse look, gauges and action-group bindings are presentation or user preferences. The [structural study](experiments/01-solar-system/STRUCTURE45.md) documents separate force and torque limits, transient response and interstage compliance. The numerical settings are provisional.

**Implemented in 0.44.1.** The [surface approach](experiments/01-solar-system/MAPS44.md) tracks a point in the spinning Earth frame. The landscape and orbital globe share a projection and a 40–100 km altitude transition. The campus center is 460 m west of the launch pad. Its graded footprint is part of the shared terrain. Planet disks follow the tangent cone. Labels add a minimum one-point locator radius for tiny bodies. Selection keeps a separate hit area.

**Implemented in 0.44.** [Station operations](experiments/01-solar-system/OUTPOST44.md) track one coasting center of mass per assembly. Each of four arms accepts three fittings, with a visiting spacecraft at most once at the outer tip. Version 21 reconstructs the occupied tips from the fleet. Each ship owns its hardware and fuel once. The active pilot and the remaining rigid body form the live docking pair. [Resource transfers](experiments/01-solar-system/ARMS44.md) conserve mass and stored energy during the exchange and preserve the common orbit. Removing a module preserves the hub position, retires the module and rebases the orbit on the remaining mass. These operations start a fresh history. The [orbital maps](experiments/01-solar-system/MAPS44.md) share camera framing, meshes and world time. The space center uses an independent display clock for camera motion and scenery.

**Implemented in 0.43.** [Station construction](experiments/01-solar-system/ASSEMBLY43.md) uses four fixed ports on one core. The orbit follows the current center of mass while the ports remain fixed in core coordinates. A visitor locks one port for its transfer. Docking temporarily combines the full tensors of both bodies. Installation retires the carrier, returns the payload's available RCS fuel to the core up to capacity and retains the remaining payload mass at the selected port. Each committed installation starts a new flight history. Mission format 20 stores one assembly and each encounter's port, including the port used during rewind. Legacy missions open with an empty core layout. [Rigid-body checks](experiments/01-solar-system/INERTIA43.md) cover the shifted centroid, off-axis moments, conservation and order of convergence.

**Implemented in 0.42.** [Mission Control](experiments/01-solar-system/FLEET42.md) stores each parked vehicle with an identity, coast and hardware record. Independent test particles sample the same absolute world tick. Switching commits the previous flight and opens a new rewind interval. One docked assembly can coast in the fleet. Mission version 19 also reads 0.41 files. [Display samples](experiments/01-solar-system/MOTION42.md) continue rocket motion through the fractional remainder between committed solver steps. Only the renderer and instruments consume those values. [Measurements](experiments/01-solar-system/PERFORMANCE42.md) distinguish physical steps, pose updates, offscreen render time and live window drawing.

**Implemented in 0.41.** [Station campaign](experiments/01-solar-system/STATION41.md). One free station and one visiting vehicle follow the same solar epoch and force model. Their massless trajectories can be integrated separately because neither changes the massive bodies. A station stores a deployment state. Sampling, forecasting and rewind use a derived trajectory at the active world tick. The second vehicle’s flight record carries its matching impulse and any subsequent release states. [Numerical targeting](experiments/01-solar-system/TARGET41.md) produces a stand-off. The chaser’s thrusters close it while the station rotates its port. The capture solver takes over at contact. Deployment commits the first launch, retires the carrier and starts a fresh vehicle history at Sage Flats. Mission format 18 preserves the station and supports reading older frame layouts.

**Implemented in 0.40.** [Integrated vehicle systems](experiments/01-solar-system/FLIGHT40.md) combine the four proposed 0.37–0.40 studies in one release. Finite suspension loads continue through first contact. Electrical and fuel limits constrain actuation. Reduced thermal states cross staging and entry. One independently controlled service module uses local relative dynamics. Capture shifts the tracked reference from the rocket to the joined center of mass, and release reverses that convention. Both changes are events on the existing timeline. Numerical tests remain independent of the renderer. The original launch module and the exercise module each have one nose port.

**Implemented in 0.36.** [The flight physics study](experiments/01-solar-system/PHYSICS36.md) defines the launch, Earth-fixed and inertial transforms. The spacecraft propagator accepts an optional second zonal harmonic. Orbital forecasts use the timeline’s exact step anchor and resolve executed impulses before advancing the same trajectory as flight. A rotating rigid first stage, attached-part heat and load states and a glide-calibrated wing model join the simulation. See [the original vehicle study proposals](design/KSP-STUDY.md#after-036).

**Implemented in 0.35.1.** Each opaque part selects its own finish. Only the vegetation pass can discard leaf pixels. The atmospheric pass integrates extinction between two spherical boundaries. These calculations are for display. See the [model comparison](design/KSP-STUDY.md#comparing-the-flight-models-in-0351) for the separate physics limits.

**Implemented in 0.35.** [The flight renderer](experiments/01-solar-system/GRAPHICS.md) separates the geometry budget from the display resolution. A terrain cache reprojects vertices into the live tangent frame. The Metal path computes weather, renders a local light-space depth map and resolves to leased display buffers. The orbital chart uses a separate filtered surface atlas. The changes preserve physics and save formats.

**Implemented in 0.34.** [The stock recovery flight](experiments/01-solar-system/RECOVERY.md) shares one clock between the upper stage and an independently powered booster. The first stage reserves 5% of its tank capacity. Separation transfers the mass and velocity to the booster once. The controlled descent uses a point mass and finite attitude rates. The app samples solar bodies from the same world behind vehicles and orbit previews.

**Implemented in 0.33.** [The flight recorder](experiments/01-solar-system/REWIND.md) restores the earlier rigid body, liquid modes, actuators, wheel contacts and solver clocks. It runs the equations forward to a selected time. The map retains its own gravitational trajectory and timed impulses. Each aircraft tire can spin, slip and transmit a load at its contact patch.

**Implemented in 0.32.** [Six degrees of freedom](experiments/01-solar-system/PILOT.md) ties the camera, vehicle and navball to the same body frame. Tank loading moves the center of mass. Three flexible interfaces can respond together. Finite wheel momentum and propellant limit control. An upper stage takes its attitude, angular rate and hardware into the orbital timeline, which can record timed RCS pulses.

**Implemented in 0.31.** [The dynamic experiment](experiments/01-solar-system/DYNAMICS.md) compares fixed and stabilized pitch response over eight seconds. Aircraft and rockets have selectable assistance. The atmosphere supplies temperature, pressure, density and sound speed. Rocket thrust varies with ambient pressure. A damped joint couples the upper stack to the active stage. Separated rocket bodies follow individual trajectories through terrain contact while the mission is local. The aircraft retains its first-failure stopping rule.

**Implemented in 0.30.** [The Flight lab](experiments/01-solar-system/CONTROLS.md) measures fixed-control pitch response with the flight force model. Finite-rate aircraft surfaces and core engine gimbals provide control moments. At the first overload, the vehicle stops with the failed member identified. The model uses illustrative capacities and static load estimates. Flexible structures, fragment trajectories and dynamic stability analysis remain open.

**Implemented in 0.29.** [The force comparison](experiments/01-solar-system/FORCES.md) links the mass, thrust and lift markers to the geometry used in flight. Mounted rockets use a fuel-dependent inertia tensor. Aircraft integrate body rates and can slip sideways. The editor checks convex part envelopes and the aircraft solver checks ground strikes. A successful clearance check permits rollout without predicting stability.

**Implemented in 0.28.** [The two hangars](experiments/01-solar-system/WORKSHOP.md) share a group representation for movable attachments. Symmetry is expanded consistently in the mesh, mass and propulsion budgets. The tracking station follows any of the ten bodies through a continuous change of scale. Body selection and animated camera travel leave simulation time under the control of the same solar timeline.

**Implemented in 0.27.** [Sage Flats](experiments/01-solar-system/SPACE-CENTER.md) separates rocket and aircraft assembly. A vehicle design describes the parts. A local flight owns its own clock and state. A read-only trajectory view can follow a vehicle through launch, insertion and return. The user explicitly keeps an orbit before it replaces the previous solar flight. The original gravity exercises remain outside the game.

**0.26 graphics pass.** [The chase view](experiments/01-solar-system/CONTINUOUS-FLIGHT.md#026-graphics-pass) computes the atmospheric limb and cloud layer in C++ from the camera and planet. Terrain, cloud shadows, surface material and emissive exhaust are generated locally. Metal handles multisampling, lighting and texture filtering. The software renderer keeps a simpler material model. Flight dynamics and checkpoint formats are unchanged by this pass.

**Camera geometry.** [The Moon view](app/lunar.mm) projects the Sun from the same ten-body state using the [IAU nominal solar radius](https://www.iau.org/common/Uploaded%20files/IAUGA2015-Resolution-B3-recommended-nominal-conversion.pdf#page=2) of $6.957\times10^8$ m with a minimum marker size. **L** follows the Sun with an angular offset so the disk clears Earth. **K** places the camera along the current Earth-to-Moon vector and rolls it to make relative motion horizontal. It then holds that orientation. The Moon label uses its own projected center as anchor. If the Moon is farther away and the projected marker disks overlap, Earth smoothly fades to 45% opacity at full overlap. This makes the Moon visible through the enlarged Earth marker. It is a display aid, with no eclipse or shadow model.

**Next study.** Verify snapshot compatibility and replay for multiple impulses, the launch checkpoint, a new branch at a past date and a day boundary. Measure numerical convergence and sustained live camera performance separately. Keep the C++20 engine, native Mac viewer and independent Python validation for this stage. Revisit graphics and CPU libraries with a measured workload.

## The machine and the tools

Local inspection found an arm64 MacBook Pro with an M1 Pro, six performance and two efficiency CPU cores, 14 GPU cores, 16 GB unified memory on the test machine. macOS reported 27.2.1. These are inventory observations. Throughput, runtime and memory use have yet to be benchmarked.

| Choice | Observed locally | Use and trade-off |
| --- | --- | --- |
| C++20 | Apple Clang 21.0.0, Command Line Tools selected, SDK 26.5, LLDB, Xcode 27.3 installed | Use portable value types, explicit memory ownership and plain loops. The Release build and tests ran with binary64 checks and contraction disabled in the gravity library. Python alone would shorten initial prototyping. C++ makes layout, arithmetic order and later CPU parallelism inspectable in the core. |
| CMake and CTest | 4.5.1 installed in `Perihelion/.venv`. GNU Make 3.81 available. | The [CMake project](CMakeLists.txt) builds the library, Mac application, experiment and tests with the existing Make backend. The `demo01` target runs simulation, evaluation and plotting. |
| Python | Homebrew 3.11.18 in the local environment, `uv` 0.13.5, Matplotlib 3.11.2. | Python's standard library suffices for measurement. Matplotlib generates figures. [Pinned dependencies](requirements.txt) include the local CMake tools. |
| Graphics and compute | AppKit and Core Graphics ship with macOS. The camera, playback clock and sphere shading use C++20. | The Mac-specific code in `app/*.mm` handles windows, events and drawing. This keeps the app self-contained on the target Mac. A port would require a new platform layer. Keep double-precision dynamics on the CPU and profile the app before considering Metal. |
| Versioning | Git 2.50.1 available. Project sources are tracked in Git. | Track small inputs, reference fixtures, tests and selected reports. Keep private notes, builds, environments and bulk outputs out of releases. |

## Architecture

The [solar session](simulation/solar.hpp) gives the mission-free world its own dated clock and explicit frame. The sandbox retains its original clock. The first probe has its own state alongside the massive sources. Future flight planning can use a copy and send timed commands to the live session. The [detailed design](engine/ARCHITECTURE.md) covers future resource routing, event ordering and replay.

This diagram shows the target application. Version 0.32 uses the same engine for the interactive map and the command-line binary benchmark, with independent analysis of recorded states. No graphics library enters the solver.

```text
      Interactive map                  Batch runner
      Controls and snapshots           Tests and searches
              ↕                              ↕
    ┌────────────── Simulation session ─────────────┐
    │ Solar System, epoch, clock, checkpoints       │
    │ Optional mission, events and measurements     │
    └──────────────────────┬────────────────────────┘
                           ↕
               C++ gravitational dynamics

    Recorded run → Python checks, replay and film
    Held-out reference data → Python checks only
```

### One Solar System, independent missions

- **World.** The shared Solar System definition names the bodies, their gravitational parameters, the coordinate conventions and a versioned starting snapshot. The engine advances them even with no mission. A synthetic binary or three-body case can use the same clock and camera with a different set of bodies.
- **Session.** Each run owns a copy of the changing state. Pause, single-step and time acceleration control how many physics steps to request. Seeking backward restores a saved state and replays forward. Save enough to resume the same step, including the solver state, pending events and random generator state when applicable. Distinguish the requested date from the simulated date if computation falls behind.
- **Mission.** Specify the starting epoch, additional objects, events, stop condition and measurements. Start each trial from the same immutable snapshot for that epoch. Changing a Mars departure must leave the baseline and the other trials untouched. A Roadster run can start from a fresh 2018 snapshot of all bodies even if the validation case began in 2000.
- **Scale.** For a batch of massless spacecraft, the planets follow the same path in every trial. First verify a combined run. Later reuse a sampled planetary trajectory if interpolation tests meet the mission's error budget. If an added object affects the planets, evolve that branch as a coupled system.
- **Map.** Start with simple spheres, readable labels, sparse trails, selection, zoom and a clock. Distinguish past motion from a forecast. A change of focus subtracts the selected body's position for drawing, leaving the underlying inertial states alone. Display enlarged markers at interplanetary distances with an explicit scale indicator. Defer terrain, detailed surface materials and cinematic lighting.

### Numerical responsibilities

1. **Input boundary.** Validate finite values, unique IDs, gravitational parameters, compatible units, epoch and coordinate frame. Reject a duplicated source of mass. Convert to SI here. A synthetic case can be specified by one small fixture. Fetching real data later is a separate, explicit operation.
2. **State.** Store an ordered array of bodies with stable IDs, $\mu_i=Gm_i$, three Cartesian position components in meters and three velocity components in m/s. All dynamics use binary64. Keep names, colors, radii for display and textures outside the state. Store elapsed seconds separately from the epoch to avoid repeatedly adding tiny steps to a large date.
3. **Force evaluation.** Read one consistent set of positions, clear the acceleration array and sum unordered pairs in a fixed order. Allocate scratch space once. Keep the function independent of time stepping. The optional test particle feels gravity and contributes zero acceleration to massive bodies.
4. **Integration.** The stepper updates all bodies as a group. It owns the cached accelerations. Recompute them after resets or state changes. Start with one ordinary function per method, without a plugin framework. Keep future impulses, event finding and transfer searches outside the gravity law.
5. **Driver and diagnostics.** The driver owns the step count, output schedule and stopping criteria. Diagnostics read synchronized states every step, even if a large run saves fewer snapshots. Invalid input, singular separations and nonfinite states fail visibly with IDs, time and a reason. No hidden softening, recentering or energy correction.
6. **Results.** Start with a human-readable manifest and CSV rows containing step, elapsed seconds, body ID, position and velocity in SI. Preserve round-trip precision, up to 17 significant decimal digits for binary64. Include a schema version, exact starting state, frame, epoch and scale, constants, data provenance, forces and omissions, solver, step or tolerances, duration, output cadence, optional seed, source revision, compiler flags and dependency versions. Record failures. Move to chunked binary data only after measuring I/O or storage cost.
7. **Independent checks and rendering.** A separate evaluator reads the results and the reference. Only one starting epoch reaches the runner. A renderer samples stored states by physical time. Interpolate positions using stored velocities for display if needed, and check interpolation against withheld samples. Keep raw steps for numerical tests. Subtract the camera origin in double precision before converting coordinates to graphics floats. Label every magnified distance, body radius and time compression.

A 24 fps and a 60 fps replay should use the same trajectory file. Changing the camera, frame rate or export resolution must leave every physics sample unchanged. For interactive playback, skip frames or slow the playback clock if the display falls behind. Never enlarge the physics step to catch up.

### Folder map

The [current folder tour](../STRUCTURE.md) describes the source and build products in 0.32. The map below also includes future directories. The solar session handles time and checkpoints independently of the sandbox. A general mission layer is future work.

```text
Perihelion/
  README.md                    entry point and study index
  DESIGN.md                    decisions, current scope and acceptance tests
  design/                      stock file study and standalone fuel example
  CMakeLists.txt               build the engine, optional app, experiments and tests
  app/                         orbital map, camera, selection and time controls
  simulation/                  session clock, snapshots and later mission events
  worlds/solar-system/         shared body catalogue and versioned starting epochs
  engine/
    ARCHITECTURE.md            proposed interface, physics models and tests
    include/perihelion/        public state, gravity, stepping and diagnostic interfaces
    src/                       algorithms and internal scratch buffers
    tests/                     force, symmetry, integrator and invariant checks
  experiments/
    01-solar-system/
      README.md                question, run instructions and measured findings
      BENCHMARK.md             analytic solution and predictions for the first test
      inputs/                  test fixtures and references to shared starting epochs
      reference/               withheld comparison data and provenance
      main.cpp                 assemble and run this specific experiment
      tests/                   convergence and end-to-end acceptance checks
      analysis/                independent reference, error tables and plots
      visuals/                 camera, typography, annotations and film recipe
      outputs/                 generated runs, plots and videos, ignored by Git
    02-roadster/               future tracer study
    03-mars-transfers/         future search and reintegration study
    05-three-body/             future perturbation study
  build/                       local generated build files, ignored by Git
```

Create each directory when needed. The app and benchmark share the initial conditions in `circle.hpp`. The Solar System starts from `worlds/solar-system/`. Keep comparison data in each experiment and never expose it to the live integrator. Each experiment folder can supply a mission to the app and a batch run for its tests. The engine library has no Python dependency. The full project configuration locates Python for offline source validation, acceptance tests and demo analysis. The circular binary demo alone needs no JPL data.

## Mathematical model

Assume constant point masses, Newtonian gravity, an inertial Cartesian frame and no external forces. Write $\mathbf d_{ij}=\mathbf r_j-\mathbf r_i$ and $r_{ij}=\lVert\mathbf d_{ij}\rVert$. Multiplying the inverse-square force magnitude by a unit vector toward body $j$ and dividing by $m_i$ yields

$$
\dot{\mathbf r}_i=\mathbf v_i,\qquad
\dot{\mathbf v}_i=\mathbf a_i=\sum_{j\ne i}\mu_j\frac{\mathbf d_{ij}}{r_{ij}^3}.
$$

The cube in the denominator includes one power for direction. The result has units of $\mathrm{m/s^2}$. For each pair compute $\mathbf s=\mathbf d_{ij}/r_{ij}^3$ once. Add $\mu_j\mathbf s$ to $\mathbf a_i$ and subtract $\mu_i\mathbf s$ from $\mathbf a_j$. The forces are equal and opposite in exact arithmetic. The accelerations generally differ. Computing all accelerations before moving any body prevents a mixture of old and new positions.

A direct evaluation uses $N(N-1)/2$ pairs, $O(N^2)$ work and $O(N)$ storage. The 0.7 baseline requires **36 pairs** per evaluation. Splitting Earth and the Moon gives ten bodies and **45 pairs**. Approximate tree methods would introduce another error source with little motivation here. A million independent transfers would be a different workload from a million mutually gravitating bodies.

### Conservation checks

For massive bodies, define $M=\sum_i m_i$ and use a single inertial origin throughout.

$$
E=\frac12\sum_i m_i|\mathbf v_i|^2-\sum_{i<j}\frac{Gm_im_j}{r_{ij}},\qquad
\mathbf P=\sum_i m_i\mathbf v_i,\qquad
\mathbf L=\sum_i m_i\mathbf r_i\times\mathbf v_i .
$$

$$
\mathbf R_{\rm cm}=\frac1M\sum_i m_i\mathbf r_i,\qquad
\Delta\mathbf R(t)=\mathbf R_{\rm cm}(t)-\mathbf R_{\rm cm}(0)-\frac{\mathbf P(0)}{M}t .
$$

Pair forces cancel in the total linear momentum balance. Their torques cancel because each force lies along the separation. The time-independent potential gives constant total energy. Report maximum and final departures from these predictions. Subtracting the expected uniform drift matters when the selected bodies omit part of the solar system. A freely moving center of mass is physically allowed.

Use absolute or explicitly scaled errors for near-zero conserved quantities. Exclude massless tracers from system balances and test their positions directly. For external forces or impulses, account for the supplied work and momentum before interpreting changes.

## Which integrator?

Global order describes error at a **fixed physical time** as step $h$ decreases for smooth, resolved motion. Cost below counts new force evaluations per full step after startup, with acceleration reuse where applicable.

| Method | Global order | Cost | Scientific role |
| --- | ---: | ---: | --- |
| Forward Euler | 1 | 1 | Useful failure example. It moves along the tangent before gravity can bend the path. On a circular start both radius and speed increase in the first step. |
| Classical RK4 | 4 | 4 | Accurate over many short, smooth problems. Non-symplectic, so long-run energy behavior must be checked. Useful comparison at equal cost. |
| Staggered leapfrog | 2 | 1 | Fixed-step, reversible and symplectic for this model. Positions and velocities live half a step apart. Align them before evaluating energy. |
| **Velocity Verlet** | **2** | **1** | Kick–drift–kick leapfrog with positions and velocities available together at full steps. Same position sequence with matched initialization. Best first fit for diagnostics and replay. |
| Adaptive DOP853 | 8 | Variable | Independent high-accuracy check through SciPy. Controls an estimate of local error, with possible rejected steps. Verify by tightening tolerances. |
| Adaptive IAS15 | 15 | Variable | Later independent comparison for high eccentricity or close approaches. Greater complexity than needed for a circle. |

For background see [Hairer, Lubich and Wanner on Störmer–Verlet](https://www.math.mcgill.ca/gantumur/docs/down/gniverlet.pdf), [UBC notes on Runge–Kutta methods](https://www.cs.ubc.ca/~ascher/520/chap16.pdf#page=15), [SciPy's DOP853 documentation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html) and [Rein and Spiegel on IAS15](https://arxiv.org/abs/1409.4779).

### Why start with velocity Verlet?

With gravity depending only on position, decompose motion into a kick at fixed position and a drift at fixed velocity. Bracket a full drift with two half kicks. All symbols below denote arrays for the whole system.

$$
\begin{aligned}
\mathbf v_{n+1/2}&=\mathbf v_n+\tfrac h2\mathbf a(\mathbf r_n),\\
\mathbf r_{n+1}&=\mathbf r_n+h\mathbf v_{n+1/2},\\
\mathbf v_{n+1}&=\mathbf v_{n+1/2}+\tfrac h2\mathbf a(\mathbf r_{n+1}).
\end{aligned}
$$

The middle line expands to $\mathbf r_n+h\mathbf v_n+h^2\mathbf a_n/2$, matching the position Taylor series through second order. The velocity change averages the endpoint accelerations. Both local errors are $O(h^3)$, giving $O(h^2)$ accumulated error on a fixed smooth interval. Cache the last acceleration for the next step.

Each kick or drift is an exact Hamiltonian subflow for the potential or kinetic energy. Their composition preserves the canonical geometry of position and momentum, called **symplecticity**. The symmetric sequence also undoes itself under $h\to-h$ in exact arithmetic. For well-resolved regular motion the energy error can oscillate within a small envelope even as orbital phase drifts. Exact energy conservation and a correct arrival time require separate checks.

A close encounter can become much faster than the original orbital period. Monitor pair distances and compare $h$ with $\sqrt{r_{ij}^3/(\mu_i+\mu_j)}$ and the crossing time $r_{ij}/|\mathbf v_j-\mathbf v_i|$ where defined. Flag unresolved runs and repeat with finer steps or an independently checked adaptive solver. Naively making $h$ depend on the current state generally loses the standard symplectic guarantee. A true point collision lies outside this model.

Compare methods by error against wall time and force evaluations at a common endpoint. For instance, 1,000 Verlet steps after initialization and 250 RK4 steps use about the same number of force evaluations. Which wins on phase error is a measurement to make.

## Roadmap

The stage 1 and 2 binary checks passed in 0.1. The stage 3 [Kepler and energy checks](experiments/01-solar-system/ELLIPSE.md) passed in 0.4. A lone-body test and the stage 4 [rotating triangle and four-body checks](experiments/01-solar-system/MUTUAL-GRAVITY.md) passed in 0.5. The stage 5 [input checks](experiments/01-solar-system/EPOCH.md) passed for all nine bodies in 0.6. The [stage 6 refinement, DOP853 check and six-date comparison](experiments/01-solar-system/SOLAR.md) passed in 0.7. Output sampling independence passed. In 0.2, three synthetic display schedules also passed. The [0.8 study](experiments/01-solar-system/LUNAR.md) measures sustained offscreen rendering. Live window timing remains open. Remaining thresholds are proposed engineering targets.

**Interactive milestones alongside the physics tests**

1. **Explore the binary · completed in 0.2.** The camera can orbit, pan, zoom and follow a selected body while playback runs or pauses. With 24, 60 and 120 Hz simulated callbacks the [playback test](app/tests/scene_tests.cpp) reached step 4,000 with both bodies' positions and velocities exactly equal to those of a headless run on this build.
2. **Rewind and restore · completed for the binary in 0.3.** Loading, rewinding and resuming reproduced the uninterrupted state at step 400,000 on this Mac. The 100-period position error relative to the analytical solution decreased from 51,677.076 m to 12,919.303 m when the step was halved.
3. **Change eccentricity and inclination · completed in 0.4.** In the 0.50 / 30° case, the largest sampled one-period error fell to 659.031 m at 16,384 steps. Over 100 periods the peak relative energy error was 3.997 × 10⁻⁷ and the angular error at return was −0.001318 rad.
4. **Expand the map · synthetic systems completed in 0.5.** Selection, forecasts, elapsed paths, snapshots and replay work for up to nine bodies. Restoring a three-body run matched uninterrupted integration at step 54,665. The 0.6 reference adds a fixed epoch and distinguishes the Earth–Moon barycenter from Earth. The 0.7 solar clock supports variable playback speed, rewind, seeking and step controls.
5. **After stage 7, open the Solar System with no mission.** Follow Earth and the Moon, switch to Mars, accelerate time, rewind and resume. Measure frame times and memory on the M1 Pro. A proposed target is a 95th-percentile frame time below 16.7 ms at 1920 × 1080 during a 60-second recorded camera path at normal playback. Record achieved simulation speed separately. Only then add the Roadster as the first mission.
6. **Place one unpowered spacecraft · completed in 0.10.** Choose an altitude and inclination, compare the starting speed and period, switch map scales and replay through insertion. The isolated 400 km orbit closed within 3.9 mm at 800 equal steps per period. The current model omits spin, oblateness, thrust and drag.

7. **Fly and maneuver · milestones 0.11–0.15.** The focused exercise covered launch, a delayed burn, rewind across ignition, a second burn at apogee, entry and parachute landing. The reported values are observations for synthetic vehicles. Independent physical validation remains open.

8. **Build and fly continuously · 0.16–0.25.** A reference vehicle goes from its pad into orbit, coasts using all ten bodies and returns without opening the map. Independent trajectory validation remains open.

9. **Resume a mission · 0.26.** Reopen a named checkpoint or a quit recovery copy, resume from the same physics step and compare the result with an uninterrupted flight.

10. **Design and track vehicles · 0.27.** Compare aircraft wings, save the design, fly a guided takeoff and reopen it. Track a rocket through insertion with the map open. [Measured results](experiments/01-solar-system/SPACE-CENTER.md#reproduce-the-checks)

11. **Place parts and follow planets · 0.28.** [Exercise radial and mirror symmetry](experiments/01-solar-system/WORKSHOP.md#repeat-the-checks), check the propellant budget after staging and track Earth and the Moon with one moving camera.
12. **Load individual parts · 0.29.** [Compare signed moments and trajectories](experiments/01-solar-system/FORCES.md#repeat-the-measurements), check hangar clearance and identify a tail strike.
13. **Test flight controls · 0.30.** [Move the wing, lock the gimbal and replay a fin failure](experiments/01-solar-system/CONTROLS.md). Check the effect of the solver step on the same asymmetric vehicle with and without active steering.
14. **Measure dynamic response · 0.31.** [Check oscillation, damping, pressure, recoil and impact](experiments/01-solar-system/DYNAMICS.md#reproduce-the-checks). Compare the same disturbance with fixed controls and SAS.
15. **Pilot a rigid body · 0.32.** [Verify an inverted loop, a banked reversal and propellant use](experiments/01-solar-system/PILOT.md). Check the saved trajectory after a series of small orbital impulses.

| Stage | What we learn | Proposed evidence for advancing |
| --- | --- | --- |
| 1 · Forces and units | Verify the sign, magnitude, direction and symmetry before integrating. | Meet the [two known accelerations](experiments/01-solar-system/BENCHMARK.md). Double separation and recover one quarter the magnitude within $10^{-12}$ relative. Swapping the pair or rotating the axes transforms the result accordingly. Coincident positions fail explicitly. |
| 2 · Circular binary | Do both bodies arrive on time? | Run 1,000, 2,000 and 4,000 steps to the same $T$. Pass every [benchmark criterion](experiments/01-solar-system/BENCHMARK.md), including $1.9\le p\le2.1$, maximum relative energy error below $10^{-8}$ and center drift below 1 mm. Produce an overlay, magnified residuals and a machine-readable table. The stride test compares every shared sample. The 0.2 playback tests compare the final state across three display schedules. |
| 3 · Eccentric binary | Changing speed exposes mistakes a circle can hide. | Keep the same total $\mu$ and semimajor axis $a=R$, set eccentricity $e=0.5$, start at periapsis and incline the plane by 30°. Compare all 128 equally spaced phases with an independent Kepler solution. Start at 4,096 steps/period and double twice. Require maximum position error below $10^{-4}a$ at the finest step and order 1.8–2.2. Over 100 periods require peak relative energy error below $10^{-5}$ at the finest step and report accumulated phase error. |
| 4 · Three and more bodies | Check genuine superposition, indexing and motion in 3D. | Put three equal masses at the corners of a tilted equilateral triangle of side $R$. Compare with rigid rotation for one period. Require maximum vertex error below $10^{-4}R$ at 2,000 steps and order 1.8–2.2 across 1,000, 2,000 and 4,000. For a separate asymmetric four-body state, compare initial accelerations to an independent ordered sum within $10^{-12}$ of the largest acceleration, including after reordering IDs. |
| 5 · Real data boundary | Prove we know what each vector means. | Round-trip every initial vector through SI conversion to within $10^{-14}$ of its input vector norm. Confirm every ID, origin, plane, time scale, epoch and mass source. Reject fixtures with mismatched units, epoch, frame or overlapping mass. Re-run offline from frozen inputs. |
| 6 · Nine-body solar system | Compare the Sun plus eight planetary systems to withheld Horizons vectors. | At all six dated checkpoints below, require successive step refinements to change each position by less than 1 km on the finest pair, with a second-order trend on resolved errors. Cross-check the same equations with DOP853. Report all 54 position and velocity residuals, including the worst body and date. |
| 7 · Resolve Earth and Moon | Check whether a more detailed model improves a specific observable. | Replace system 3 with 399 and 301. Recover their starting barycenter within 1 km of system 3. Check both bodies against their own held-out vectors and the reconstructed barycenter against 3. Repeat the numerical budget of stage 6. Only claim improvement for an observable if it exceeds the combined numerical uncertainty. |

**Two independent solutions for stages 3 and 4.** For the ellipse, start at $r_p=a(1-e)$ with $v_p=\sqrt{\mu(1+e)/(a(1-e))}$. Solve [Kepler's equation](https://orbital-mechanics.space/time-since-periapsis-and-keplers-equation/elliptical-orbits.html) $u-e\sin u=\sqrt{\mu/a^3}\,t$ by bisection to a residual below $10^{-13}$ radians for one period. Form $a(\cos u-e,\sqrt{1-e^2}\sin u,0)$ and rotate it to the test plane. This reference uses no force stepping. For the triangle, all pair denominators equal $R^3$ and $\sum_j\mu_j\mathbf r_j=0$ at the barycenter. Thus $\mathbf a_i=-(\sum_j\mu_j)\mathbf r_i/R^3$ and the exact rotation rate is $\sqrt{\sum_j\mu_j/R^3}$. Use a short window because perturbations can grow in that configuration.

### A reproducible solar-system comparison

- **Define the model before collecting results.** The archived epoch is JD 2451545.0 TDB. Use geometric state vectors at the solar system barycenter (SSB, ID 0), ICRF frame axes, seconds of barycentric dynamical time (TDB) from the starting epoch. Keep the Sun free to move. Preserve this origin even if the subset's center of mass moves. Use common offsets of 1, 7, 30, 90, 180 and 365 days of 86,400 s. Save only the starting states in the runner's input.
- **Request the coordinates explicitly.** Select `EPHEM_TYPE=VECTORS`, `CENTER=500@0`, `VEC_TABLE=2`, `VEC_CORR=NONE`, `REF_SYSTEM=ICRF`, `REF_PLANE=FRAME`, `TIME_TYPE=TDB` and `OUT_UNITS=KM-S`. Verify the returned header and center for every object. The [Horizons API](https://ssd-api.jpl.nasa.gov/doc/horizons.html) otherwise defaults to an ecliptic reference plane and geocentric origin. Multiply km and km/s by $10^3$ and km³/s² by $10^9$. Archive requests, raw responses, retrieval date, ephemeris identifiers and checksums.
- **Match positions to masses.** Use the Sun (10) and [planetary system barycenters 1 through 8](https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/FORTRAN/req/naif_ids.html) with the corresponding [JPL gravitational parameters](https://ssd.jpl.nasa.gov/astro_par.html). Use Earth plus Moon GM for 3. System 3 and Earth center 399 describe different trajectories, as the [Horizons manual](https://ssd.jpl.nasa.gov/horizons/manual.html) explains. Splitting a system requires replacing its aggregate mass. Confirm data versions and document any mismatch.
- **Measure numerical uncertainty first.** Begin with steps of 3,600, 1,800 and 900 s, then keep halving as needed. At identical epochs compare $D_h=\lVert\mathbf r_h-\mathbf r_{h/2}\rVert$ and $D_{h/2}$. Where resolved, target $1.8\le\log_2(D_h/D_{h/2})\le2.2$. When that trend holds, the estimated error of the finest solution is $D_{h/2}/3$ because its leading term is one quarter of the preceding error. This is an estimate, with no rigorous upper bound. Flag cancellations and roundoff. Check against a separately implemented DOP853 solution, scaling position and velocity tolerances by units. Require its positions to change by less than 0.1 km on tightening and to agree with the finest Verlet positions within 1 km. Record invariant histories and force costs too.
- **Then open the comparison data.** Report the norms of the position and velocity differences in km and m/s at each date. Mark differences as unresolved if the numerical uncertainty is comparable. A proposed question for the film is whether the Earth–Moon barycenter comes within 1,000 km of Horizons after 365 days. That round target is independent of the 1 km numerical budget. A well-explained miss is informative. Do not tune the starting state on the withheld dates.

The nine-body catalogue is complete for the declared Sun-plus-eight-system model. Its [one-year comparison](experiments/01-solar-system/SOLAR.md) passed the numerical targets in 0.7. Separate moons, Pluto, asteroids, oblateness and relativistic effects are omitted in this baseline. [JPL's ephemeris model](https://ssd.jpl.nasa.gov/doc/Park.2021.AJ.DE440.pdf) includes additional physics and bodies. Step refinement tests the numerical solution of our equations. A difference from Horizons can also reflect force assumptions, parameters, coordinate conversion or starting data. Change one assumption at a time and reserve fresh dates when testing a revised model.

### How missions should play

These are design goals for future missions. Synthetic studies have their own tests. The app opens at the space center.

Consider a player trying to reach Mars. They choose a vehicle and departure date, then drag a planned burn along the orbit. As they adjust its direction and duration, the map updates the predicted closest approach, arrival speed and propellant remaining. A flyby and an arrival with enough fuel to enter orbit are different achievements.

The player can fly the maneuver, coast under time acceleration and see the actual path beside the plan. On a miss, rewind to the burn, change just the ignition time and compare both attempts. A useful debrief answers *what changed and why* with numbers such as the timing error, the velocity change delivered and the miss distance. Automation can fly the same plan under the same physical constraints.

The flight view and analysis should use the same physical model. Keep the assumed forces, units, reference frame, numerical error and source data inspectable. A saved attempt should contain enough information to reproduce it. A useful check for each future feature is whether it gives the player a meaningful choice and a way to test the consequences.

### Missions after the Solar System

The map, timeline, scenario selection and replay can be shared across studies. Each project retains its own physical model.

- **02 · Roadster.** A massless tracer from one post-burn 2018 state. Compare solar-only and multi-body results at identical epochs including eight years. Require adding the tracer to leave massive trajectories unchanged within roundoff. Resolve the difference between models with finer steps before claiming a benefit. The later JPL path is a reference prediction.
- **03 · Mars.** Define the arrival condition, then use a two-body Lambert solver to connect departure and arrival positions for specified flight times. Reintegrate finalists, report miss distance, departure and arrival excess speeds and maneuver assumptions. Increase grid density only if it changes the trade-off curve. Evaluate gravity assists later with explicit flyby constraints.
- **04 · Booster catches.** Select an Earth site and launch Vector's local flight model from the same app. The mission supplies the site frame, time and initial conditions. Vector owns the atmosphere, vehicle, controls and much shorter integration step. Test the conversion between Earth-centered and site coordinates before comparing 10,000 independent trials. Show a distribution and replay selected approaches without drawing every vehicle live.
- **05 · Chaos.** Verify that the initial perturbation survives binary64 rounding. Compare nearby solutions, a refined time step and an independent solver. Show where numerical disagreement becomes comparable with the initial-condition signal. Give sampling uncertainty for any outcome fractions.
- **06 · Wind tunnel.** Aether can supply a separate laboratory view with shared replay and export controls. Its flow calculations can run independently of planetary motion.

For performance, time a release build without rendering, record force calls, wall time and peak memory, and repeat identical workloads. Compare the median of at least five timed runs after warm-up. Keep serial binary64 as the reference. Parallelize independent trials across CPU cores before changing force arithmetic. On a 16 GB machine, stream batch summaries and retain full paths only for selected cases. A different backend must pass the same accuracy tests and demonstrate a measured end-to-end benefit.

## First film

**“The orbit looks perfect. Did it arrive on time?”** A proposed 35-second film from stage 2.

| Time | Picture | What the viewer learns |
| --- | --- | --- |
| 0–5 s | Two lights trace their unequal circles around a quiet crosshair on black. Freeze one period later. | Both bodies move. At ordinary scale the paths overlap. |
| 5–13 s | Switch to a labeled relative view. A thin white analytic circle meets a cyan computed trace. Zoom continuously into the endpoint and keep a scale bar visible. | A timing error is hiding along the tangent. |
| 13–23 s | Hold the same zoom. Play 1,000 and 2,000 steps side by side, both ending at exactly $T$. | Changing one numerical choice changes the gap. |
| 23–35 s | Show the measured distances, reduction factor and observed order. Add a small separate plot of energy error through the revolution. | Position accuracy and energy conservation answer different questions. |

Use the same physical time map in both panels. Distinguish reference and calculation by line style as well as color. Mark enlarged body symbols and any residual magnification. Use the measured values from the exact recording being shown. If the measured order disagrees with the prediction, explain the discrepancy before making a claim.

## Verified macOS workflow

From the Dorian Dynamics root, [build, test and open the Mac application](README.md#build-and-test-on-this-mac). To regenerate the numerical evidence, use the [experiment commands](experiments/01-solar-system/README.md#run-on-this-mac). The `solar_report` target regenerates the one-year comparison. The `demo01` target writes all three recordings, a manifest, diagnostics, a summary and two figures. The [walkthrough](experiments/01-solar-system/WALKTHROUGH.md) connects the measurements to the implementation.

The current manifest stores run inputs, compiler identity and step schedules. The initial measurements predate version control. The local setup and build options are documented separately. A full automatic provenance record remains a future improvement.
