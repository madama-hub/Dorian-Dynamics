# Rewinding a simulation · Perihelion 0.3 through 0.34

[Controls](README.md) · [Project structure](../../STRUCTURE.md) · [Original benchmark](../experiments/01-solar-system/BENCHMARK.md)

## Joined flight records in 0.34

Mission 15 stores the reserve setting, active booster state and which stage the pilot is following. Pre-insertion records carry the booster with the ascent. After insertion the orbital pilot carries it. Each replay frame identifies its schema so a loaded version 14 recording can be extended and saved in version 15. Switching focus keeps the recorded future intact. A new steering, throttle or guidance command from the past starts a branch.

## Flight history in 0.33

Mission 14 adds a local flight recording and the last accepted orbital recording. Aircraft record 6 adds gear, strut, tire and liquid state. The earlier readers initialize missing liquid modes at rest. Older missions can start recording when play resumes. No pre-save flight controls can be inferred from those files.

The [recorder](history.mm) indexes immutable vehicle records by physical time. A live copy detaches when edited. Each recording shares an orbital trajectory across its hardware records. A separate trajectory is saved only when scrubbing into an earlier phase would otherwise leave the future orbit out of the file. A mission can occupy up to 320 MiB, with up to 250,000 records per recording and a 1 MiB maximum per vehicle record. Each embedded solar history retains its 64 MiB limit. A saved review reopens paused with later frames available. The [flight guide](../experiments/01-solar-system/REWIND.md) covers branching, the map and limits.

## Piloted flight in 0.32

Mission 13 stores all live joints, rocket wheel momentum, RCS fuel and the orbital pilot on both sides of the Keep orbit action. Aircraft record 5 stores current and target quaternions, wing and pod fuel masses and wheel state. Keyboard holds and camera smoothing are transient. Earlier missions 8–12 and aircraft records 1–4 remain readable. An old orbital assembly with no fuel or attitude record starts with full remaining tanks and a local prograde reference.

Solar format 8 stores fractional impulse times whenever the flight includes a substep burn. The header includes the word solar to distinguish it from mission 8. The orbital timeline integrates gravity up to each impulse, applies the velocity increment and finishes the interval. Rewinding replays the trajectory. The mass, wheels and attitude resume from the last accepted pilot checkpoint. Use a named save to restore the complete hardware state at a particular instant. [Timing checks and controls](../experiments/01-solar-system/PILOT.md).

## Stability and fragments in 0.31

Mission version 12 stores rocket control mode, rate targets, direct stick input when applicable, flexible joint angles, rates and load, plus the debris field and camera selection. The field stores spin, orientation, mass, geometry, position, velocity, age and contact status. A fragment continues moving after structural failure while the failed vehicle's clock preserves the breakup instant. Aircraft flight record 4 distinguishes guidance, SAS hold and direct inputs. Active saves reopen paused.

Versions 8 through 11 remain readable. For active older ascents and capsule returns, the reader checks the saved air data against the old exponential atmosphere before evaluating the new atmosphere. Older flights start with aligned joints and no retroactively generated fragments. Integrated heat and historical maxima carry forward. [Try the checkpoint comparisons](../experiments/01-solar-system/DYNAMICS.md#replays-on-this-mac).

## Actuators in 0.30

Mission version 11 saves the gimbal lock, both nozzle steering angles and the critical load, member, group and copy. Aircraft flight record 3 stores the four actual surface angles, rudder and flap targets and the critical load record. Mid-travel checkpoints reopen paused. Saving an editor draft leaves out temporary Flight lab conditions.

Mission versions 8 through 10 and earlier aircraft records remain readable. Missing actuators start centered, with gimbaling enabled. Old flights continue under the new force model, so retain a copy to compare older trajectories. [Reproduce a mid-turn restart](../experiments/01-solar-system/CONTROLS.md#replay-a-failure).

## Asymmetric flight in 0.29

The [aircraft flight record](../simulation/aircraft.cpp) inside mission version 10 now uses subformat 2. It includes the three angular rates in rad/s, the applied moment in N·m and the ground strike type. Older aircraft records start with zero rates and zero recorded moment. Existing rockets store angular velocity and orientation. The [rocket solver](../simulation/ascent.cpp) reconstructs inertia and external loads from the design and remaining fuel. A new terminal reason records the rotation limit.

Old airborne checkpoints reopen paused and continue under the new forces. Their future trajectories can change. Overlapping parts can still be saved, reopened and edited. New launches require clearance. Stage and fuel previews, center visibility and transient contacts in the hangar are local editor state. Keep older copies if you need to open a flight with the previous app.

## Mounted parts and tracking in 0.28

Rocket design version 3 and aircraft design payload version 2 store the geometry of each group once, including its number of copies. Mission version 10 carries the layout through staging and recovery. Readers support the previous rocket and aircraft formats and mission versions 8 and 9. A preview follows the cursor until you place it. Only placed parts are saved. Placement undo history stays local to the edit session.

The existing solar record stores the camera offset. A centered body can be followed again on load from this offset. The short camera animation itself is transient.

## Aircraft and map state in 0.27

**⌘S** in the aircraft hangar saves the six chosen components as a `.periplane` design. Rocket design version 2 includes the module. Version 1 defaults to Crew. Mission version 9 adds the aircraft design, local flight state and a flag for the live map. It still reads version 8. Flight files reopen paused. Map camera orientation resets on load. The [live map](flight_map.mm) reads the running solver. **M** toggles the view and **K** accepts an orbital coast onto the rewindable timeline. The old synthetic study loader is enabled only in the study fixtures.

## Saving rockets and resuming flights in 0.26

**A design answers what you built.** In assembly, **⌘S** writes a `.perirocket` file. The parts list is ordered from the first stage to fire upwards. It records counts, payload mass in kg, staging mode, part names and their physical properties. A catalogue change that would alter the vehicle causes an error on load. Opening a design with **⌘O** returns to the builder with full tanks. **Esc** restores the previous mission and camera.

**A checkpoint answers what happens next.** During ascent the next acceleration depends on the thrust direction and remaining mass. Two vehicles at the same position and velocity can follow different paths. The [simulation records](../simulation/flight_state.cpp) include fuel, active stage, attitude quaternion, angular velocity, guidance commands, time and the unfinished fraction of a step. Reentry also needs the accumulated heat and parachute deployment time. The app binds terrain queries back to the world when loading.

For example, ascent uses one 0.125 s step at a time. At 8×, 12 ms of wall time contributes 96 ms of simulated time. Another 4 ms contributes 32 ms. Starting on a step boundary, that gives one complete step and 3 ms to carry forward. Losing the first 96 ms when saving would skip the step that should follow manual separation. File dialogs suspend the clock. Active flights reopen paused, so your time away contributes zero to the simulation.

[Format 8](checkpoint.mm) nests the existing map record and, during 3D orbital flight, a second solar timeline. This preserves the choice between accepting a provisional launch with **K** in the current app and returning to the earlier world with **Esc**. Orbital flight still uses the ten-body model with idealized impulses. The assembly and active stage identify the visible vehicle. They do not add a propellant budget for those impulses. The solar map supports rewind and branching. Local hop, ascent and entry records are checkpoints at a single instant.

The [file layer](snapshot_file.mm) uses atomic writes. Reads check the version, size, checksum and state constraints before replacing the current session. A rocket is limited to 4 KiB, a solar history to 64 MiB and a combined mission to 129 MiB. The checksum detects accidental damage. Earlier sandbox and solar formats are still readable. Old saves lacking a vehicle use the generic spacecraft.

**File → Resume Last Flight** follows the latest successful flight save or open. On a normal quit or window close in active flight, Perihelion writes one separate recovery file under `~/Library/Application Support/com.doriandynamics.perihelion/`. A later flight can replace that copy. Keep named files for permanent saves. If you move a named file, locate it with **⌘O**. Save designs, ready pads and results explicitly. A forced exit can lose changes since the last save.

### Reproduce the restart check

Run from the root of Dorian Dynamics after configuring the Mac build.

```sh
source Perihelion/.venv/bin/activate
cmake --build Perihelion/build --parallel --target resume_tests
ctest --test-dir Perihelion/build -R '^resume_' --output-on-failure
```

[The writer and reader](tests/resume.mm) are separate processes. The reader opens the files under `Perihelion/build/ResumeChecks/` and runs a fresh reference with the same commands and elapsed times. The checks use exact comparisons for stored position and velocity, timing, stage and other selected values. The test pauses first, then applies identical controls and compares again. It covers a low-thrust draft, a custom launch, hop, manual staging, orbital coast, the map and its vehicle, reentry and a partially open canopy through landing. Two impulses share a day boundary. A save taken one step earlier retains both future impulses and accepts a new branch. An isolated recovery slot preserves the earlier named save. Three damaged or incomplete files must leave the current run intact.

These checks passed on the local Mac. They test continuity of the same solver on this build. Independent trajectory accuracy and portability across processor families need separate evidence.

## Maneuver and launch records in 0.11 through 0.15

[The solar codec](solar_snapshot.cpp) retains formats 4 and 5 for unchanged runs. Format 6 appends ordered impulses. Each record contains the absolute world step and the resolved velocity change in the ICRF axes. Format 7 starts from the actual ascent checkpoint and can also contain impulses. A checkpoint records the state before any burn at its step. The current state includes all impulses at that step, in execution order. The 0.26 tests reopen and replay these records.

The [planner](maneuver.mm) operates on temporary states. Execute advances to the chosen whole step, applies the change, discards later history from the planning point and pauses. The range, launch and capsule descent are provisional local simulations. There is no save or seek inside them. Accepting ascent transfers the achieved state onto the orbital clock. Finishing return clears the current flight. Use Escape to leave the underlying solar run unchanged.

## Spacecraft snapshots in 0.10

Press **C**, then **Return**. Follow the spacecraft for a few seconds. Save with **⌘S**, reopen with **⌘O** and press **Return** in flight view to pause at insertion. A step backward with comma now shows Pending if you placed it after the epoch. A step forward with period makes it reappear. **Latest** restores the endpoint.

[Format 5](solar_snapshot.cpp) extends the solar records with the flight view flag, spherical Earth radius, RK4 subdivision count, insertion step, altitude, inclination in tenths of a degree and current Earth-relative position and velocity. The first flight checkpoint is the initial state. Later records hold six binary64 values each at whole-day boundaries after insertion. A save before insertion retains the future start and all its recorded history. Files without a flight still use format 4. The sandbox uses formats 1–3. Earlier app versions cannot read format 5.

[The timeline](../simulation/solar.cpp) verifies the checkpoint count and initial state, reconstructs the current complete step, and checks both the ten massive bodies and the spacecraft against the file. The renderer recomputes any fractional flight sample from the saved clock. The replay test recovered the same state through step 93,261. Checkpoint replay verifies consistency around the current time. It does not recompute the entire history.

**N** opens a preview. Escape keeps the existing timeline. Confirming with Return snaps to the displayed whole solar step and replaces the probe and its flight records. It preserves the planetary past and truncates the timeline there. Removing the probe keeps the visited solar interval. **Return in a planetary view** restarts the solar world and removes the flight. Save before changing it.

## Solar System snapshots in 0.9

**Try a save while rewinding.** Let the Solar System run for a few days. Press **J**, then **J** again to stop before the latest date. Press **⌘S** and save outside the build folder. Quit, relaunch and press **⌘O**, or open the file in Finder. The snapshot opens paused at the earlier date. Press **J** to travel further back. Click **Latest** to reach the original endpoint. Press **Space** to continue beyond it. Use a named save for a solar map with no spacecraft.

### What survives a restart

The current playhead and the furthest recorded time are independent integers. At a playback rate of 2 days/s the solver advances 6,144 steps per wall second. A step is always 28.125 simulated seconds. Fractions use $10^9$ ticks per step, so an input event between two steps keeps its timing even though the app draws the last completed state.

For playhead $t$ in ticks, the current step is $s=\lfloor t/10^9\rfloor$. The latest daily checkpoint at or before it is day $d=\lfloor s/3072\rfloor$. [The clock](../simulation/solar.cpp) restores the positions and velocities for that day, recomputes gravity and advances $s-3072d$ steps. The most it ever needs is 3,071 steps. This avoids integrating backward or starting at the year 2000 every time you scrub.

[Format 4](solar_snapshot.cpp) starts with a text header for the Solar System, SSB origin, ICRF axes, SI units, TDB and velocity Verlet. Fields after the header are little-endian 64-bit integers or binary64 values. The file records the epoch, time step, tick scale, ordered IDs and GM values, both clock positions, requested rate, camera pose, selected ID, view mode, tracking, vector origin and guides. It stores a separate copy of the current whole-step state and one checkpoint per day through the latest date, including day zero. Each checkpoint costs $10\times6\times8=480$ bytes.

[The Mac file layer](snapshot_file.mm) uses an atomic write and a 64 MiB cap per solar history. It dispatches by the header, so a sandbox file can open in the Solar System and vice versa. A new session replaces the old one only after successful decoding. The loader checks a corruption checksum, dimensions, clock bounds, model identifiers, camera, finite values, initial state and checkpoint plausibility. It replays the saved partial day and requires every final position and velocity to match. It does not integrate every day to audit the entire trajectory. Changing numerical conventions or using a different build may prevent exact replay.

### Evidence

The [portable tests](tests/solar_snapshot.cpp) wrote a 180,413-byte file while rewinding at step 870,475 with a nonzero fractional step and a later endpoint at 1,146,576. A second process reopened the file, rewound another 120 simulated days, sought the epoch and the endpoint, then extended the run. The clock, positions, velocities and cached accelerations matched uninterrupted integration through step 1,160,228. A separate 73,050-day run produced a 35,065,373-byte snapshot. Decoding the in-memory file took 71 ms on this Mac in one run, excluding disk I/O. It replayed to the same final state. These are replay checks. [Physical accuracy](../experiments/01-solar-system/LUNAR.md) has been checked at six dates within the first year.

After a [Release build](../README.md#build-and-test-on-this-mac), run from the project root.

```sh
source Perihelion/.venv/bin/activate
ctest --test-dir Perihelion/build -R 'solar_snapshot|solar_files|lunar_geometry|snapshot_file' -V
Perihelion/build/solar_snapshot_tests limit
```

The optional limit run simulates 224,409,600 steps. CTest also writes a replay fixture in `Perihelion/build/solar-replay.perihelion`. Keep personal files elsewhere because the tests regenerate this file.

## Sandbox snapshots in 0.3 through 0.5

**For 0.5** each insertion starts a new timeline at the previous run's last complete step, with the old relative states preserved. Save first to keep the parent run. The initial state and its new center-of-mass frame define time zero. Return restarts that configuration. For three to nine bodies each checkpoint window spans the reference binary period, even when the trajectory never repeats. Each window contains 16,000 fixed steps of about 39.27 s, or 500 steps per wall second at 1×. Rewind covers up to 4,000 windows of history. An unresolved close approach ends the forecast and pauses the simulation on arrival.

**Format 3** stores the ordered list of gravitational parameters, initial positions and velocities, current state, step length, clock, rate, camera and complete intervening window checkpoints. The loader reconstructs the acceleration cache and replays the final partial window to check the stored state. The original binary still writes format 2 and can load format 1. In the [three-body test](tests/scene_tests.cpp), the file was saved at 39,665.5 steps. After restoring, rewinding and changing playback speed, the state matched uninterrupted integration exactly at step 54,665 on this build. This measures replay consistency. The [accuracy study](../experiments/01-solar-system/MUTUAL-GRAVITY.md) separately checks physical error.

**For 0.4** the timing examples below describe the original circle. Each nominal period takes 128 billion playhead ticks. Divide by the [steps per orbit](../experiments/01-solar-system/ELLIPSE.md) for your eccentricity to get ticks per step. Checkpoints remain one nominal period apart. Restoring from the closest earlier checkpoint requires at most one period minus one step of integration.

## 1. What changes when you press F?

Our physical orbit takes $T=200000\pi$ seconds. The solver uses $N=4000$ steps per period. At playback multiplier $s$, the app requests

$$
h=T/N\approx157.079633\ \mathrm{s},\qquad
\text{steps per wall second}=\frac{N}{32}s=125s.
$$

| Playback | Steps per wall second | Wall time per orbit |
| ---: | ---: | ---: |
| 0.25× | 31.25 | 128 s |
| 1× | 125 | 32 s |
| 4× | 500 | 8 s |
| 32× | 4,000 | 1 s |
| 128× | 16,000 | 0.25 s |

These are playback settings. The monitor can show only a subset of those steps. The simulator still computes every step into new territory. At 1× we already compress 7.27 physical days into 32 seconds. At 128×, the orbital motion can be hard to follow. Slow down before studying a close passage.

[`Playback::advance`](scene.cpp) moves an integer playhead forward or backward. A whole integration step takes 32,000,000 ticks. At 1×, each real nanosecond moves the playhead four ticks. Dividing by 32,000,000 yields the number of completed solver steps. The remainder gives the interpolation fraction on the screen. The Mac clock skips sleep gaps over two seconds, time minimized or fully hidden, and time in file dialogs.

## 2. Why restore and replay?

Velocity Verlet is time-symmetric in exact arithmetic. A floating-point addition can discard low bits, so reversing the sign of the step cannot guarantee a return to the exact earlier state. We keep **checkpoints** at step zero and every 4,000 steps. These correspond to nominal periods. We never force the bodies back to their starting positions.

Imagine dragging from step 21,157 back to 14,300.5.

1. Choose checkpoint $4000\lfloor14300/4000\rfloor=12000$.
2. Restore the two bodies, cached accelerations, step length and step count. Integrate **2,300** times using the same positive $h$.
3. The authoritative state is step 14,300. To draw the half-step, take one more step on a temporary copy and average the two positions. The saved velocities remain those of the whole step.
4. Pressing Space continues the original recurrence. Camera, display and file operations never apply a force.

At most 3,999 steps need replay from a stored checkpoint for a time already visited. [`moveTo`](scene.cpp) also refreshes orbit guides from a separate copy when the period changes. These guide calculations are extra display work.

`latest_` tracks the furthest time reached. Rewinding does not move it. **Start** and **Latest** pause at the two ends of the same history. **Return** creates a fresh session. The current implementation pauses at 100,000 nominal orbits to bound memory. This is a storage limit, with no accuracy claim at that horizon.

## 3. What is inside a snapshot?

A checkpoint helps the live program seek. A **snapshot** is a persistent, versioned text file containing the chosen instant and the checkpoints through that instant. Saving from an earlier time leaves the current session intact. After opening the file, the saved time is the new **Latest**. File opening always pauses, even if the snapshot was taken in reverse.

| Record | Meaning |
| --- | --- |
| Header and `model` | Format 2, 4:1 binary, barycentric inertial SI frame, velocity Verlet, both $GM$ values in m³/s² and step in seconds. The epoch is elapsed time zero. No random seed is needed. |
| `elements` | Format 2 adds eccentricity in hundredths and inclination in degrees. Version 1 defaults to 0 and 0°. |
| `clock` | Whole steps, remainder ticks, speed in quarter multiples. The number 16 means 4×. |
| `camera` | Focus ID, azimuth, elevation and roll in radians, distance and pan offset in meters. |
| `state` | Position in meters and velocity in m/s for each body, at the whole step. |
| `orbit` | Earlier orbit indices and the two bodies at each boundary, starting at zero. |
| `check` | Checksum to catch accidental file damage. |

[`Snapshot::encode`](snapshot.cpp) uses 17 significant decimal digits to round-trip binary64. Gravity depends only on positions and fixed gravitational parameters, so [the engine](../engine/src/binary.cpp) can reconstruct the cached acceleration. Loading checks the format, bounds and model, then replays from the last checkpoint and compares the resulting state with the saved pair. Only a successful load replaces the live simulation. The [Mac file layer](snapshot_file.mm) uses atomic writes and accepts files up to 64 MiB. Keep files you care about outside the generated `build/` and `outputs/` directories.

Perihelion 0.4 reads both formats and writes format 2. Version 0.3 reads only format 1. The loader checks specific energy and the angular momentum vector for consistency with the declared binary. Cross-platform floating-point differences could lead to a rejected file. Display toggles and window dimensions are local preferences. There are no scheduled maneuvers or stochastic forces in this world. Those would require additional saved state in future missions.

## 4. Can a perfect replay still be wrong?

Yes. Start with two questions. Does loading preserve the numerical solution? How close is that numerical solution to the exact circle?

In [the tests](tests/scene_tests.cpp), the viewer reached step 16,000 at 128× with exactly the same physical state as 1×. A snapshot saved during rewind at 14,300.5 was decoded, rewound to zero and replayed through 15,300.5. Positions, velocities, acceleration caches, display positions and orbit guides matched the independent uninterrupted run on this Mac.

The longer check saved 100 periods in 18,014 bytes, sought to 61.3 periods and continued to step 400,000. The bodies exactly matched uninterrupted integration. At this time the analytical relative position equals its initial value, so the distance to that vector measures accumulated orbital error.

| Steps per period | Error after 100 periods |
| ---: | ---: |
| 4,000 | 51,677.076 m |
| 8,000 | 12,919.303 m |

Halving $h$ reduced the error by almost four, as predicted by the second-order method. Moving the playback slider reproduces the same discretization error. Refining the physics step changes that error. The viewer uses 4,000 steps per period for circles.

After the [Release build](../README.md#build-and-test-on-this-mac), repeat the checks from Dorian Dynamics.

```sh
source Perihelion/.venv/bin/activate
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/scene_tests timeline
Perihelion/build/scene_tests snapshot
Perihelion/build/scene_tests long
```

**Try it.** Pause, save a snapshot and record the displayed time. Resume, rewind and open the snapshot again. Predict what happens to **Latest**. Which data would have to change to preserve a scheduled spacecraft burn?
