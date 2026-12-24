# Dorian Dynamics

Perihelion is growing into a [scientific spaceflight game](Perihelion/DESIGN.md#how-missions-should-play) set in our Solar System. The goal is to design spacecraft, plan and fly missions, then replay a flight to understand how each decision changed the outcome.

[Perihelion 0.45](Perihelion/README.md) lets you [expand a station, dock four spacecraft and share supplies](Perihelion/experiments/01-solar-system/OUTPOST44.md). You can [assemble a rocket and fly from the ground to orbit and back in 3D](Perihelion/experiments/01-solar-system/CONTINUOUS-FLIGHT.md). [Recover the booster, dock a service module and share power and propellant](Perihelion/experiments/01-solar-system/FLIGHT40.md). You can also explore the ten mutually gravitating bodies with no spacecraft present. [See how the first 365 days compare with JPL](Perihelion/experiments/01-solar-system/LUNAR.md).

[Recover the first stage](Perihelion/experiments/01-solar-system/RECOVERY.md) while the upper stage continues to orbit. Press **Tab** to change vehicles and **M** for the full-window solar map. [Rewind](Perihelion/experiments/01-solar-system/REWIND.md) to try a different approach.

[Watch a flight and reproduce the graphics benchmark](Perihelion/experiments/01-solar-system/GRAPHICS.md). The Mac app draws a sunlit landscape and cloud layer in Metal, with a CPU fallback. Press **F2** during ascent to hide the instruments.

## Getting started on your Mac

The repository contains source code. On a fresh checkout, follow the [environment setup](Perihelion/experiments/01-solar-system/README.md#run-on-this-mac) and [Mac build instructions](Perihelion/README.md#build-and-test-on-this-mac) to create the application.

| Project | Purpose |
| --- | --- |
| [Perihelion](Perihelion/README.md) | Interactive Solar System, orbital mechanics and missions |
| [Vector](Vector/README.md) | Booster flight and tower catches |
| [Aether](Aether/README.md) | Computational fluid dynamics and wind tunnel experiments |

### Open Perihelion 0.45

From Sage Flats, press **A → Return → Space** with the stock plane. Press **L** when **Land 36** appears, around 13–14 seconds into the flight. The plane takes off, flares, touches down and brakes on the same runway. For a longer inbound flight choose **Final approach** in the aircraft hangar.

**Esc** opens the pause menu over your current view. Choose **Resume**, **Controls**, **Action groups**, a file action, **Space Center** or **Quit Perihelion**. Space launches or stages a vehicle. Older flight studies describe the shortcuts of their release. Use the current bindings below.

[Runway lesson](Perihelion/experiments/01-solar-system/RUNWAY45.md) · [Vehicle controls](Perihelion/experiments/01-solar-system/KEYS45.md) · [How structures flex and fail](Perihelion/experiments/01-solar-system/STRUCTURE45.md)

[Zoom from space to Sage Flats](Perihelion/experiments/01-solar-system/MAPS44.md). Click **Sage Flats** in Tracking Station or run `open -n Perihelion/Perihelion.app --args --sage-flats` from the repository root. Scroll back out to orbit. Switch off **Labels** to remove the minimum size of distant planet markers.

From the repository root, `open -n Perihelion/Perihelion.app` opens Sage Flats. Drag to orbit, Shift-drag to pan, scroll or pinch to zoom and press **R** to reset. Click a building to enter it. [Tracking Station and the flight map](Perihelion/experiments/01-solar-system/MAPS44.md) share the same camera framing and spacecraft models.

Run `open -n Perihelion/Perihelion.app --args --outpost` for two visiting ships and four installed modules. Use **Balance supplies**, or select a docked ship and **Refuel selected**. Select **Station** and an arm to remove its outer module. [Try a third launch to the occupied station](Perihelion/experiments/01-solar-system/OUTPOST44.md).

From the repository root, `open -n Perihelion/Perihelion.app --args --assembly` starts with a lab and depot in orbit. Choose **Resume** to dock at Nadir, then **Install Habitat**. Mission Control shows the four ports, station model and [updated mass properties](Perihelion/experiments/01-solar-system/INERTIA43.md).

[Mission Control](Perihelion/experiments/01-solar-system/FLEET42.md) lets you launch several spacecraft, switch pilots and save the fleet. From the repository root try `open -n Perihelion/Perihelion.app --args --fleet`. Choose a ship and press **Return**, then **Resume**. **Shift+J** reopens the roster. [Read the 1× motion measurements](Perihelion/experiments/01-solar-system/PERFORMANCE42.md).

[Launch a station, build a second rocket and dock](Perihelion/experiments/01-solar-system/STATION41.md). From the repository root, `open -n Perihelion/Perihelion.app --args --station` opens the hangar with the first payload selected. Use `--approach` and **Resume** to fly just the last few metres.

Keyboard shortcuts at Sage Flats

| Key | Destination | First flight |
| --- | --- | --- |
| **J** | Mission Control | Select a parked ship, inspect its orbit or return to flight. |
| **W** | Rocket hangar | Configure modules, engines, fuel tanks and staging. **Return** rolls out, then **Space** launches. |
| **A** | Aircraft hangar | Choose six components. **Return** takes you to the runway, then **Space** begins a guided takeoff. |
| **M** | Tracking station | Explore the Solar System or follow your spacecraft. Double-click Earth to follow it and see the lunar orbit. **Esc → Space Center** returns home. |

[Compare a single jet with a mirrored pair](Perihelion/experiments/01-solar-system/FORCES.md). **C** toggles the mass, thrust and lift markers. Red crosses identify parts that overlap. Clear these before rollout.

[Fly a banked turn, a loop and an orbital RCS maneuver](Perihelion/experiments/01-solar-system/PILOT.md). **S / W** pitch up and down, **Q / E** roll, **A / D** yaw. **Z / X** command full power and cutoff. Click **Fuel** for tank levels. The chart and ellipsis buttons open telemetry and equipment controls.

Press **T** in either hangar for the Flight lab, then **D** to [compare pitch response with and without stabilization](Perihelion/experiments/01-solar-system/DYNAMICS.md). Start there with `open -n Perihelion/Perihelion.app --args --dynamics`. During rocket flight **F3** shows atmospheric data and **Tab** follows a separated stage or fragment.

In either hangar press **P** to [place parts with symmetry](Perihelion/experiments/01-solar-system/WORKSHOP.md). Drag from the tray, use **X** to cycle copies and press **Return** to finish. In tracking, double-click a body or its row to follow it. Scroll continuously between planetary and solar scales.

During a flight, tap **M** to see the live trajectory and tap it again to return to the vehicle. Once in orbit, **Return** keeps the new flight on the solar timeline. **Option+B** keeps it and opens the maneuver planner. **P** previews capsule return from a flown rocket.

**⌘S** saves a design in a hangar or a checkpoint in flight. **⌘O** reopens either. **File → Resume Last Flight** restores a flight saved on normal quit. Choose **Resume** to continue. [Controls](Perihelion/app/README.md) · [Experiment with the parts](Perihelion/experiments/01-solar-system/SPACE-CENTER.md)

The [binary](Perihelion/experiments/01-solar-system/BENCHMARK.md) and [mutual gravity](Perihelion/experiments/01-solar-system/MUTUAL-GRAVITY.md) studies remain separate experiments for future missions.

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
