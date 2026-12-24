# Perihelion 0.42 · Mission Control

## Try a fleet in one command

From the repository root on macOS, run

```sh
open -n Perihelion/Perihelion.app --args --fleet
```

Perihelion flies three guided launches and opens Mission Control. **Crew 01**, **Survey 02** and **Cargo 03** have different payloads, launch times, fuel reserves and orbital planes. Select a row to inspect altitude, main propellant, speed and inclination. The highlighted ring follows that vehicle. Double-click a row or choose **Fly spacecraft**. A new pilot starts paused at 1×. Press **Space** to fly.

## Build your own fleet

1. At Sage Flats, press **W** for the rocket hangar. Choose a payload and stages. Use **Return** to roll out. **Q** and **E** adjust launch plane on the pad in 5° increments. Press **Return** to launch.
2. In orbit, click **Mission Control** or press **Shift+J**. Choose **Space center**. This parks the vehicle in its actual orbit. The next hangar opens on a fresh Crew stack. A rocket design saved with **⌘S** in the hangar can be reused with **⌘O**.
3. Launch a second rocket. Press **M** during ascent to see the other vehicle moving. In orbit, reopen Mission Control. **↑/↓** selects a row and **Return** takes control. **Esc** closes the panel. **J** opens it directly at Sage Flats. In flight, unmodified **J** remains an RCS translation command.
4. Save the world with **⌘S** outside the hangar and reopen it with **⌘O**. Mission files have the `.perihelion` extension. They include all parked orbits and the active flight. Use the arrows below the list when there are more than five entries.

For the station mission, use **Deploy station** or **O** on the first station carrier. Returning home with the carrier still attached parks the whole rocket. The free station has a **Track station** action. A docked ship and station appear as one flyable assembly. The occupied port becomes available again after undocking and ending the encounter. See the [two-launch guide](STATION41.md).

## One clock and several independent orbits

The massive bodies start at JD 2451545.0 TDB. Every orbital vehicle uses Earth-relative position in metres and velocity in m/s in nonrotating ICRF axes. Earth’s spin affects insertion, so the launch plane you chose on the pad and the measured inclination can differ. The locator measures inclination from angular momentum using

$$
\mathbf h = \mathbf r \times \mathbf v, \qquad i = \arccos(h_z/\lVert\mathbf h\rVert).
$$

[Mission Control](../../app/mission_control.mm) draws the selected instantaneous two-body ellipse for orientation. The [fleet code](../../app/fleet.mm) obtains the actual vehicle position by sampling the same numerical gravity solver used for active flight. The ten massive bodies use velocity Verlet at 28.125 s per step. Spacecraft use four RK4 substeps per full world step, including Earth's J₂ and differential third-body acceleration on new flights. They exert no forces on the planets or one another. This lets a parked vehicle coast independently to the current world tick when needed. The simulation uses no random seed for orbital dynamics.

Each vehicle has a stable number independent of its slot in the list. A handoff stores its design, stage, inertial trajectory and burn record, pose, fuel, battery, hardware and any captured station. Controls are centered. A switch preserves the current world tick. A new pad launch waits for the next whole world boundary if needed, less than 28.125 s. Mission Control, the hangar and the space center pause time. Once the selected pilot resumes, all coasting ships advance with the same clock, including through time compression.

**Standby limits.** Inactive craft coast with their saved attitude and hardware state. Battery production and loads are accounted for on return. Engines, attitude servos, thermal evolution, booster control and docked resource transfer run only in active flight. Pilot switching is available in orbit. Finish or cancel an automated transfer and complete or end a close approach before leaving it. A switch or return to base starts a new pilot history, keeping earlier changes to the orbital trajectory. Rewind within a flight also moves the parked ships to the corresponding time. Return to the latest record before switching. There is still one deployable station with one docking port.

[Mission format 19](../../app/checkpoint.mm) stores the fleet and selected pilot alongside the active mission. Earlier saves load with an empty parked fleet. Each stored orbit currently includes its own solar checkpoints, so large fleets and long coasts increase file size. The existing mission file size limit applies.

## Measured result and reproduction

[The fleet test](../../app/tests/fleet.mm) starts the three flights with pad angles of 0°, 30° and 60°. Each flies for 280 wall seconds at 4× using simulated callbacks. At the end of the third flight it measured the following values.

| Vehicle | Altitude | Main propellant |
| --- | ---: | ---: |
| Crew 01 | 320.137 km | 7,555.09 kg |
| Survey 02 | 305.276 km | 6,896.86 kg |
| Cargo 03 | 253.272 km | 5,351.49 kg |

After an RCS maneuver, a switch to another ship, 73 s of flight, saving and reopening, and a switch back, the first ship differed from a continuously propagated copy by **0 m and 0 m/s**. This checks handoff consistency with the same solver. [The independent motion check](MOTION42.md) compares a circular equatorial trajectory with an analytical reference at three fractional step sizes. [The performance study](PERFORMANCE42.md) separates visible motion from the cost of drawing frames.

The regression also tests an empty world, six deployed vehicles, compact and full window controls, the previous Keep orbit workflow, rewind after a handoff, a docked assembly and releasing the station after switching back.

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 7
ctest --test-dir build -R '^(fleet|station|smooth|continuous_tracking)$' -V
cmake --install build --prefix "$PWD"
codesign --verify --strict Perihelion.app
mkdir -p build/042
(cd build/042 && ../fleet_tests pictures)
```

The last command writes the practice save and Mission Control stills to `build/042`. The app also creates the same three launches directly with `--fleet`.
