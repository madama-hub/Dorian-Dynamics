# Dorian Dynamics

Perihelion is growing into a [scientific spaceflight game](Perihelion/DESIGN.md#how-missions-should-play) set in our Solar System. The goal is to design spacecraft, plan and fly missions, then replay a flight to understand how each decision changed the outcome.

[Perihelion 0.25](Perihelion/README.md) lets you [assemble a rocket and fly from the ground to orbit and back in 3D](Perihelion/experiments/01-solar-system/CONTINUOUS-FLIGHT.md). You can also explore the ten mutually gravitating bodies with no spacecraft present. [See how the first 365 days compare with JPL](Perihelion/experiments/01-solar-system/LUNAR.md).

## Getting started on your Mac

The repository contains source code. On a fresh checkout, follow the [environment setup](Perihelion/experiments/01-solar-system/README.md#run-on-this-mac) and [Mac build instructions](Perihelion/README.md#build-and-test-on-this-mac) to create the application.

| Project | Purpose |
| --- | --- |
| [Perihelion](Perihelion/README.md) | Interactive Solar System, orbital mechanics and missions |
| [Vector](Vector/README.md) | Booster flight and tower catches |
| [Aether](Aether/README.md) | Computational fluid dynamics and wind tunnel experiments |

### Open Perihelion 0.25

After building, open **Perihelion** and double-click **Perihelion.app**. You can also launch it from this folder in Terminal.

```sh
open Perihelion/Perihelion.app
```

The Solar System starts on 1 January 2000 at 12:00 TDB. Press `M` for the Earth–Moon view, `0` for the full system, `I` for the inner planets and `1`–`9` to select. Use `F` and `S` for speed, `J` to rewind, Space to pause or resume and `G` for position and velocity. Drag to rotate and scroll to zoom.

Press **W** to build a rocket or **O** to start with the reference vehicle. **Return** launches. The camera follows the rocket into orbit. **D**, then **Return** starts the capsule recovery. **M** in orbital flight commits the launch to the solar map. **V** opens the separate landing range. In flight, **B** opens the maneuver planner. Preview the amber path, execute with **Return**, then use **B** and **A** to prepare a second burn at apogee. **D** opens capsule return from a suitable low orbit.

Press **C** to choose an Earth orbit. Adjust altitude and inclination or pick Low, Polar or High. Press **Return** to place a coasting spacecraft. Use **M** to zoom out to Earth and the Moon, **C** to go back to your spacecraft, and **N** to replace it. Save first to keep the previous flight.

In the lunar view, press `L` to face the distant Sun or `K` to see Earth and the Moon edge-on. Save with ⌘S, then quit and reopen the saved `.perihelion` file with ⌘O. Press `J` to rewind. [How saving and replay work](Perihelion/app/TIMELINE.md#solar-system-snapshots-in-09)

Press `P` to switch to the [synthetic gravity sandbox](Perihelion/experiments/01-solar-system/MUTUAL-GRAVITY.md) and back. The two runs keep independent histories while the app stays open. The following editing controls apply to the sandbox.

Press `B` to preview a new mass, then **Add & run** to start a new timeline from the current configuration. Save with ⌘S first to keep the previous run. Press `G` and click a body to inspect the individual pulls and net acceleration.

Click **Edit orbit** or press `E`. Set eccentricity and inclination or try the **0.50 / 30°** preset. **Start orbit** replaces the timeline. Save your run first with ⌘S if you want to keep it. [Learn how the editor and Kepler check work](Perihelion/experiments/01-solar-system/ELLIPSE.md).

Drag to orbit the camera, scroll to zoom, click any body to follow it and press Space to pause. Press `F` to accelerate, `S` to slow down and `J` to rewind. Drag the timeline to inspect history. Save with ⌘S and reopen a `.perihelion` snapshot with ⌘O. Press `R` to reset the camera or `?` for all controls.

- [Learn how rewind and snapshots work](Perihelion/app/TIMELINE.md) and check the measured drift after 100 orbits.

- [Take a detailed tour of the project](STRUCTURE.md) and follow a drag or a physics step through the source.
- [Explore the camera and playback controls](Perihelion/app/README.md) and learn how projection works.
- [Build and test on this Mac](Perihelion/README.md#build-and-test-on-this-mac) or [repeat the numerical experiment](Perihelion/experiments/01-solar-system/README.md). Its plots live in `Perihelion/experiments/01-solar-system/outputs/`.
- [Study the equations](Perihelion/experiments/01-solar-system/WALKTHROUGH.md) or [read the roadmap](Perihelion/DESIGN.md#roadmap).

## Episode order

The numbers follow the film series across all three projects. A single application can host studies with different physics. Perihelion provides the Solar System, Vector models local booster flight and Aether models fluid flow.

| Episode | Project | Question | Brief |
| --- | --- | --- | --- |
| 01 | Perihelion | How accurately can I predict an orbit? | [Solar system](Perihelion/experiments/01-solar-system/README.md) |
| 02 | Perihelion | Where does my simulation put the Roadster eight years later? | [Roadster](Perihelion/experiments/02-roadster/README.md) |
| 03 | Perihelion | Which routes to Mars trade the least extra energy for a faster trip? | [Mars transfers](Perihelion/experiments/03-mars-transfers/README.md) |
| 04 | Vector | When does a simulated booster miss the catch? | [Booster catch](Vector/experiments/04-booster-catch/README.md) |
| 05 | Perihelion | How far can almost identical starting points drift apart? | [Three bodies](Perihelion/experiments/05-three-body/README.md) |
| 06 | Aether | Can I reproduce a measured flow pattern? | [Wind tunnel](Aether/experiments/06-wind-tunnel/README.md) |

Each experiment owns its inputs, tests, visualizations and film notes. Create those subfolders as work reaches them. Keep large generated video and simulation files in an `outputs/` folder inside their experiment.

## Keeping the project understandable

- [PROGRESS.md](PROGRESS.md) tracks the last working result and the next step.
- [STRUCTURE.md](STRUCTURE.md) explains the source tree, build targets and generated files.
