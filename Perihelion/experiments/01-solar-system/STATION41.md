# Perihelion 0.41 · Two launches to one station

You can leave a station circling Earth, return to Sage Flats, design a visiting rocket and dock. The purple marker on both maps follows the payload you launched. Its position when you arrive depends on the entire time spent in flight.

## Fly it on a Mac

From the repository root, open the first rocket in the hangar.

```sh
open -n Perihelion/Perihelion.app --args --station
```

1. **Launch the station.** From a normal start use **W**, then **S** in the rocket hangar. Check that Station is selected. Keep the stock stages and the default launch plane for a first try. Press **Return** to roll out and **Return** to launch. Leave automatic guidance on. **+** and **−** change time compression.
2. **Deploy in orbit.** Once you see the open solar arrays and **Deploy station**, click it or press **O**. This commits the first flight and returns you to Sage Flats. The small station button shows its altitude. Click it to see the orbit. From the map use **Esc** to return home. **⌘S** at the space center saves this starting point for another visit.
3. **Build the visitor.** Press **W**. The hangar starts with a fresh Crew stack. Edit it or load a saved rocket with **⌘O**. Keep the launch plane close to the station’s and leave fuel in the upper stage. Press **Return** twice. **M** shows both trajectories during ascent. Double-click the station to follow it.
4. **Rendezvous.** Once the crew rocket is in orbit, press **O** or choose **Rendezvous**. A successful solution fires the first burn immediately and selects 1,024×. Use **M** to watch the separation and countdown. **O** during transfer cancels the future burn and leaves the first burn in the flight record. If the search fails, coast to a different phase or try a lighter, more closely aligned launcher.
5. **Dock.** The velocity match pauses the simulation at 1×. Press **Space** to let the station align its port and the visiting rocket close under RCS. **O** toggles approach assistance. For manual control use **F** to switch between vehicles, **H/N** forward and back, **J/L** sideways and **I/K** down and up. Watch port distance, relative speed and angle.
6. **Separate.** Once docked, **U** opens Systems. **O** requests release on the next physics step. After separating, click **End encounter** to leave the station in the orbit that resulted from docking. Use **Keep orbit** to commit the visitor to the map. The back arrow during a provisional flight abandons that attempt.

For a faster start, these commands run the two stock launches using the normal flight code. The first stops on the transfer map after departure. The second runs through the matching burn. Press **Space** at either pause.

```sh
open -n Perihelion/Perihelion.app --args --rendezvous
open -n Perihelion/Perihelion.app --args --approach
```

**Saving and rewind.** Outside a hangar, **⌘S** saves a mission and **⌘O** opens it paused. Inside a hangar these keys operate on designs. Mission format 18 includes the station, the pending arrival burn, pilot and release state, and the active flight history. The station deployment is a commitment point. The second flight can rewind to its own pad, through both burns and across docking. Use **comma**, **Space**, **period** or the history rail. The original launcher's control history ends at deployment. The older `--docking` shortcut remains a separate nearby practice exercise.

## How the handoff works

[The payload](HABITAT41.md) consists of 4,200 kg of dry hardware and up to 120 kg of thruster propellant. [Station operations](../../app/station.mm) take the carrier's Earth-relative inertial position and velocity at deployment, along with its attitude, remaining RCS propellant and electrical state. There is no separation kick. The carrier leaves the simulation. The pad clock advances to the next grid boundary, a wait of less than 28.125 s. The space center and hangars pause simulation time.

The epoch is JD 2451545.0 TDB. The ten massive bodies use velocity Verlet. Each spacecraft is a massless tracer in Earth-relative ICRF axes. Their gravity paths can be propagated independently because neither spacecraft changes the gravitational field. Both sample the same solar clock, including while the visitor is climbing. A free station holds inertial attitude and uses a constant power model. Its trajectory cache is rebuilt from the stored state as needed. For a release between world steps, six residual corrections reconstruct a grid state that reproduces the release sample. The test checks continuity against a copy of the carrier orbit.

[The targeting solver](TARGET41.md) predicts the station’s motion, then adjusts the departure burn so the crew rocket arrives with the station ahead of its nose. The offset allows room for both vehicles and a final approach. Both burns are instantaneous. For each velocity change the visiting rocket draws main propellant from the connected tanks according to

$$
m_{\rm used} = m_{\rm before}\left(1-\exp\left[-\frac{\lVert\Delta\mathbf v\rVert}{v_e}\right]\right).
$$

Here mass is in kg, and the active stage's vacuum exhaust speed and velocity change are in m/s. The planner checks the cost of both burns before departure. The actual debit happens once per burn. The second burn matches velocity without moving the rocket. The remaining distance must be flown.

[Final approach](../../simulation/docking.hpp) advances relative motion every 0.125 s. The station turns first. Waiting for the port to settle avoids chasing a rotating target with the chaser's translation jets. Capture requires port separation below 0.19 m, relative port speed below 0.32 m/s, axis error below 0.09 rad and relative angular speed below 0.06 rad/s. These are simulator thresholds. On capture the trajectory reference moves to the combined center of mass. Release restores separate states.

## Measured stock run

[The Mac test](../../app/tests/station.mm) issues the first deployment after 240 wall seconds at 4× and requests rendezvous after another 280 wall seconds at 4×. The tests advance those clocks directly. No random seed is used.

| Observable | Measured result |
| --- | ---: |
| Separation when requesting rendezvous | 6,893.043 km |
| Coast between the two impulses | 47,025 s |
| Sum of impulse magnitudes | 571.272 m/s |
| Main propellant used | 2,854.079 kg |
| Center separation immediately after velocity match | 39.200 m |
| Time from resuming to capture | 74.125 s |
| Chaser RCS remaining at capture | 113.579 kg |
| Station RCS remaining at capture | 119.364 kg |
| Port gap on the capture step | 0.0882 m |

Three additional runs with different delays and warp changes also docked. Tests cover insufficient fuel, cancellation, station motion on ascent, save and reopen, release continuity and rewind. The separate [numerical study](TARGET41.md) requests the transfer immediately at insertion with a fixed offset. Its geometry and fuel cost differ. Increasing orbital resolution from four to sixteen RK4 substeps moved that solution by about 2.1 cm. This checks sensitivity to the step size within the model. It does not establish accuracy against real spacecraft tracking.

## Reproduce the checks

From the repository root on macOS, with the existing virtual environment, run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 7 --target all flight_film
ctest --test-dir build -R '^(station|rendezvous|docking|space_center|continuous_tracking)$' -V
cmake --install build --prefix "$PWD"
codesign --verify --strict Perihelion.app
mkdir -p build/041
cd build/041
../station_tests pictures
../flight_film station-flight.mp4 --station
```

The movie exporter requires a new output filename. The 32 s sequence cuts across long coasts and accelerates the approach. It uses both actual launches. The generated images, practice saves and films stay in the local build folder.

## Limits

One persistent station, one active visitor and one pair of nose ports are supported. Free craft use test-particle gravity. The local approach uses Earth’s differential gravity and omits third-body tides. Array deployment is visual. The solver screens the transfer for close passes, with no full hull or solar-wing collision model. The bounded search can miss feasible transfers. It has no finite-duration engine pointing or eclipse model.

## Next five proposed experiments

| Version | Goal | First result to demonstrate |
| --- | --- | --- |
| 0.42 | Persistent fleet and mission control | Switch between several named ships on one clock, save, reopen and recover their trajectories. |
| 0.43 | Modular station construction | Deliver a truss and a second habitat to separate ports. Recompute mass, inertia and structural loads. |
| 0.44 | Launch windows and finite burns | Predict a launch time, steer the engines through the burns and compare the actual intercept with the plan. |
| 0.45 | Station operations | Fly a resupply mission through eclipse while tracking battery charge, propellant and life support. |
| 0.46 | Lunar round trip | Depart the station, enter lunar orbit, land, ascend and rendezvous for the trip home. |
