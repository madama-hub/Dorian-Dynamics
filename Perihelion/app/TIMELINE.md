# Rewinding a simulation · Perihelion 0.3 through 0.5

[Controls](README.md) · [Project structure](../../STRUCTURE.md) · [Original benchmark](../experiments/01-solar-system/BENCHMARK.md)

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
