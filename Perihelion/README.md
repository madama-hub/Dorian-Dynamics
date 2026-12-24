# Perihelion

**0.45 · Fly Runway 36 at Sage Flats**

From Sage Flats, press **A → Return → Space** with the stock plane. Press **L** when **Land 36** appears, around 13–14 seconds into the flight. The plane takes off, flares, touches down and brakes on the same runway. For a longer inbound flight choose **Final approach** in the aircraft hangar.

**Esc** opens the pause menu over your current view. Choose **Resume**, **Controls**, **Action groups**, a file action, **Space Center** or **Quit Perihelion**. Space launches or stages a vehicle. Older flight studies describe the shortcuts of their release. Use the current bindings below.

[Runway lesson](experiments/01-solar-system/RUNWAY45.md) · [Vehicle controls](experiments/01-solar-system/KEYS45.md) · [How structures flex and fail](experiments/01-solar-system/STRUCTURE45.md)

From the repository root, `open -n Perihelion/Perihelion.app --args --landing` starts the guided 3° approach. Press **M** to see the plane in the rotating Earth frame.

**0.44.1 · From orbit to the launch site**

[Fly the map camera down to Sage Flats](experiments/01-solar-system/MAPS44.md) with `open -n Perihelion/Perihelion.app --args --sage-flats` from the repository root. Click a hangar to build, or scroll back out to orbit. Both orbital maps also have a **Sage Flats** button. Turn off **Labels** for physical planet sizes down to a fraction of a screen point.

**0.44 · Run a station**

[Dock up to four spacecraft and share supplies](experiments/01-solar-system/OUTPOST44.md). From the repository root, run `open -n Perihelion/Perihelion.app --args --outpost`. Two ships are already docked. Choose **Station → Fore → Remove Lab** to take the outer lab off, or launch another vehicle to extend the arm. **Balance supplies** redistributes fuel and charge. **Refuel selected** gives one ship priority.

Launch without arguments to explore Sage Flats. Drag to orbit, Shift-drag to pan, scroll or pinch to zoom and press **R** to reset. Click any facility to enter. On the orbital map, double-click a target to follow it and repeat after the camera settles to inspect a spacecraft or station.

[How mass and fuel move](experiments/01-solar-system/ARMS44.md) · [Compare map views](experiments/01-solar-system/MAPS44.md) · [Find the implementation](../STRUCTURE.md#station-operations-and-cameras-in-044)

**0.43 · Modular station construction**

[Deliver a lab, depot or habitat](experiments/01-solar-system/ASSEMBLY43.md). For a quick start, run `open -n Perihelion/Perihelion.app --args --assembly` from the repository root. Click **Resume**, wait for capture, then choose **Install Habitat**. Mission Control shows how the station's balance changed. On your next launch, **Option+[** and **Option+]** cycle through open ports before **O** starts rendezvous.

[Understand the inertia tensor](experiments/01-solar-system/INERTIA43.md) · [Find the implementation](../STRUCTURE.md#modular-stations-in-043)

**0.42 · Mission Control**

[Manage a fleet in Earth orbit](experiments/01-solar-system/FLEET42.md). From the repository root use `open -n Perihelion/Perihelion.app --args --fleet` to start with three different launches. Press **J** at Sage Flats or **Shift+J** in orbit. Double-click a ship to fly it, then choose **Resume**. From orbit, choose **Mission Control → Space center** to leave that vehicle coasting and build another.

[Why launch looked slow at 1×](experiments/01-solar-system/MOTION42.md) · [Window and Metal measurements](experiments/01-solar-system/PERFORMANCE42.md)

**0.41 · Two launches, one space station**

[Fly the two-launch mission](experiments/01-solar-system/STATION41.md). From the repository root run `open -n Perihelion/Perihelion.app --args --station`. Press **Return** twice, then **O** in orbit to deploy the station and return home. Use **W** to build the crew vehicle. After its launch, **O** starts the transfer and **M** shows both orbits. At the arrival pause, choose **Resume** to approach. **⌘S** saves the world outside the hangar.

[Payload and deployment](experiments/01-solar-system/HABITAT41.md) · [Targeting and convergence](experiments/01-solar-system/TARGET41.md)

**Earlier flight exercises**

[Fly the docking exercise](experiments/01-solar-system/FLIGHT40.md) with `open -n Perihelion/Perihelion.app --args --docking` from the repository root. Choose **Resume** to approach, **Option+F** to switch vehicles before capture, **Option+U** for power and RCS transfers and **O** to undock. With no station present, **Practice dock** starts the nearby service exercise.

[Watch the landing legs settle](experiments/01-solar-system/CONTACT40.md) · [Isolate a fuel tank](experiments/01-solar-system/RESOURCES40.md) · [Compare a shielded and damaged return](experiments/01-solar-system/DAMAGE40.md)

[Follow a reference flight](experiments/01-solar-system/PHYSICS36.md) from a rotating launchpad. **F3** shows the hottest attached part and highest load fraction during ascent. The booster steers with moving grid fins, engine gimbal and propellant-limited jets. [See how the aircraft drag model compares with measured glides](experiments/01-solar-system/AERO36.md).

[Fly the stock rocket and measure frame times](experiments/01-solar-system/GRAPHICS.md). In the chase view the Earth, clouds, vehicle and plume share a camera. On a Mac with Metal, the camera can pass through volumetric clouds. Trees and rocks cast local shadows. Vehicle finishes distinguish paint, metal, glazing and rubber. The CPU path uses a simpler lighting model.

[Try a guided or manual booster landing](experiments/01-solar-system/RECOVERY.md) from the repository root with `open -n Perihelion/Perihelion.app --args --recovery`. Choose **Resume** to fly the final approach. For the entire mission use `--flight` and press **Return**. **Option+C** selects recovery on the pad and **Tab** switches vehicles after separation. **M** opens the same solar map as the tracking station. Drag, pinch or scroll anywhere over the map, then double-click a body to follow it.

[Flight history, landing gear and fuel slosh](experiments/01-solar-system/REWIND.md). Aircraft **G** toggles gear and **B** applies brakes while held. **Option+comma** rewinds, **Esc** opens the pause menu, and **Option+period** returns to the latest state. Steering from the past replaces the recorded future.

[Fly a loop, turn around and pulse the orbital thrusters](experiments/01-solar-system/PILOT.md). Use **S / W** to raise or lower the nose, **Q / E** to roll and **A / D** to yaw. Releasing a key centers that axis. Click **Fuel** for individual tanks. Open the chart for flight data or the ellipsis for systems.

Double-click **Perihelion.app** or run `open -n Perihelion/Perihelion.app` from the repository root. Perihelion runs offline. Click a building or choose a destination.

- **W** opens the rocket hangar. Pick a Crew, Survey or Cargo module and build the stages below it.
- **A** opens the aircraft hangar. Select a fuselage, wing, jet, landing gear, tank and tail. Press **Return** to roll out and **Space** to take off. Press **⌘S** inside the hangar to save a `.periplane`.
- **M** opens the tracking station. Double-click a planet to follow it. The planetary epoch is noon TDB on 1 January 2000. **Esc → Space Center** returns to the center.
- During a flight **M** switches between the 3D vehicle and its live Earth map. The mint path projects a gravity-only coast including Earth’s J₂ and the differential pull of the other bodies. Coral follows the booster. Gold records the ascent. Flight continues until you pause.

[Compare a 3° pitch disturbance with and without SAS](experiments/01-solar-system/DYNAMICS.md). From the repository root run `open -n Perihelion/Perihelion.app --args --dynamics` or press **T** then **D** in either hangar. In flight **T** changes stabilization mode. On a rocket **F3** shows local air and engine readings and **Option–Tab** follows passive debris when a recoverable stage is present.

**T** opens the [Flight lab](experiments/01-solar-system/CONTROLS.md) in both hangars. Move the surfaces or gimbal and press **V** for a close-up. The curve shows pitch moment with controls held fixed. The load gauge names the most stressed part. Start here with `open -n Perihelion/Perihelion.app --args --flight-lab`. During flight **Option+F** cycles aircraft flaps, **A/D** control the rudder. On a rocket **Option+V** locks or releases the gimbal.

**P** inside either hangar opens **Place parts**. Drag hardware into the scene, change symmetry with **X**, and press **Return** to return to the main hangar. [Build a four-booster launcher or a mirrored aircraft](experiments/01-solar-system/WORKSHOP.md).

**C** shows or hides mass, thrust and lift centers. In placement, **F** compares full and empty tanks. On a rocket, **S** cycles the firing stage. **Review** selects overlapping groups. Move them apart before rollout. [Fly the one-sided jet and read the measured results](experiments/01-solar-system/FORCES.md).

[Try a wing comparison and learn how to read an orbit](experiments/01-solar-system/SPACE-CENTER.md) · [All controls](app/README.md)

### See the updated 3D flight

Open `Perihelion.app` and press **O** for the pad, **Return** to fly, and **F2** for the unobstructed view. Drag to orbit and scroll to zoom. From the map select the Moon and press **U** to inspect the lunar surface. [Rendering notes and measurements](experiments/01-solar-system/GRAPHICS.md) explain the spherical atmosphere, cloud shadows, terrain detail and visible cost.

### Try a restart

1. Press **W**, choose a design and press **⌘S**. Name the `.perirocket` file. Open it later with **⌘O** to edit or fly it again.
2. With the default rocket, press **Return** to reach the pad and again to launch. During ascent, **⌘S** saves a named `.perihelion` flight. Let the vehicle climb further and quit with **⌘Q**.
3. Reopen the app and click **Resume** or choose **File → Resume Last Flight**. Check the stage, altitude and fuel. **Resume** continues the flight. **⌘O** can still open the earlier named save.

The automatic recovery slot is for a normal quit or window close during an active flight. Name any designs, alternate branches and flights you want to keep. [What the files contain and how to verify them](app/TIMELINE.md#saving-rockets-and-resuming-flights-in-026)

### Fly a mission

[Fly the continuous mission](experiments/01-solar-system/CONTINUOUS-FLIGHT.md). To open the pad directly from this folder, run `open -n Perihelion.app --args --flight`.

- **W** opens vehicle assembly. Choose parts, counts, payload and stages. **A** changes staging mode. **Return** takes the design to the pad.
- **O** opens the configured launch directly. **Return** ignites the engines. **Space** separates stages during ascent. **Option+G** controls guidance. **F2** hides the instruments. **U** on a planet or the Moon inspects its solid surface.
- **V** opens the landing range. Try a guided hop with **Return**. Use **Option+G** to toggle guidance, **Shift / Control** for throttle and **W / S** to tilt.
- The 3D view continues into orbital coast automatically. **P** then **Return** deorbits a launched vehicle from the current position. **Return** in orbital coast commits the launch to the solar timeline. **M** or **Z** there opens the 3D view.
- In external flight, **Option+B** previews an impulse. In the spacecraft planner use **B**. Choose a delay and velocity change. **Return** executes and pauses. Try **B**, **A** to circularize at apogee or **B**, **P** at perigee. On the spacecraft map **D** opens the capsule return exercise from a suitable low orbit.
- **Esc → Space Center** requests a confirmed return. Finishing a return removes the flight. Save before replacing a flight or changing recorded history.

[Follow the complete flight and inspect the physics](experiments/01-solar-system/FLIGHT.md). The launch, hop and atmospheric descent have separate local clocks. Each supports checkpoints. For rewind and branching, use the solar timeline.

### Put a spacecraft in orbit

1. From the tracking station press **C** or click **Spacecraft**. Time holds while you adjust altitude and inclination. Compare **1** (Low), **2** (Polar) and **3** (High). **Escape** cancels.
2. Press **Return** to start at the selected date. The default 400 km, 51.6° orbit takes about 33 seconds to watch at 168.75×. Drag to rotate and scroll to zoom. **T** hides the orbit guide.
3. Click **Earth–Moon** to see Earth and the Moon, then press **C** to return to the probe. In the spacecraft map, **Return** goes to insertion and pauses. **N** lets you replace the orbit. Save first to preserve the old flight and any later history.

One unpowered probe feels gravity from all ten sources. [Work through the initial velocity and check one day of flight](experiments/01-solar-system/SPACECRAFT.md).

### Explore the Solar System

- **⌘S** saves a `.perihelion` file. Reopen with **⌘O** or double-click the saved file. It opens paused. **J** rewinds, **Latest** goes to the furthest recorded time, and **Resume** continues the flight. [How replay works](app/TIMELINE.md#solar-system-snapshots-in-09)
- **L** turns the lunar camera toward the Sun. **K** lines up the Moon behind Earth. Earth becomes translucent during overlap, and the Moon stays labeled and selectable. Press **R** to return to the tilted view.
- Double-click Earth to follow the planet and see the lunar orbit. Double-click the Moon to follow it. Scroll through all scales. **E** shows its position and velocity relative to Earth. **G** restores the overview. **4** selects Earth.
- Press **I** to see the inner planets and **0** for the full system. **1–9** select the Sun and planets. Drag to rotate, Shift-drag to pan and scroll to zoom. **R** resets the camera and **T** toggles the guides.
- **F / S** speed up or slow down. **J** rewinds. **Esc** opens the pause menu. Drag the timeline to inspect history. In Moon, Inner and Full views, **Return** clears history, including any flight, and restarts in the current view.
- Read [the Earth–Moon walkthrough](experiments/01-solar-system/LUNAR.md) for the physics, enlarged markers and year-long measurements. The [nine-body baseline](experiments/01-solar-system/SOLAR.md) is available for comparison with `--baseline`.

## Separate studies

The [binary orbit](experiments/01-solar-system/ELLIPSE.md) and [mutual gravity](experiments/01-solar-system/MUTUAL-GRAVITY.md) exercises remain available as source, benchmarks and test fixtures. Their old editors and snapshot files are outside the spaceflight interface.

## Build and test on this Mac

The Finder copy runs without Python or Terminal. To rebuild after a source edit, quit the running copy and start in **Dorian Dynamics**, one directory above this file. The existing project environment has the required tools. For another checkout, first follow the [environment setup](experiments/01-solar-system/README.md#run-on-this-mac).

```sh
source Perihelion/.venv/bin/activate
uv pip install --no-cache --python Perihelion/.venv/bin/python -r Perihelion/requirements.txt
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open Perihelion/Perihelion.app
```

CMake builds a local app bundle and gives it an ad hoc signature. The install step copies it from `build/` to this folder. It stays local to the project. This version uses Apple's AppKit and Core Graphics for the Mac interface and C++ for the solver, camera and sphere shading.

For the hangar, aircraft and live map checks run `ctest --test-dir Perihelion/build -R "^(stability|atmosphere|debris|flex|lab|articulation|aircraft_controls|rocket_controls|aircraft_dynamics|rocket_forces|aircraft_forces|part_clearance|space_center|continuous_tracking)$" -V`. For the 0.26 restart checks run `ctest --test-dir Perihelion/build -R "^resume_" --output-on-failure`. The 0.10 build passed its 35 tests. The 0.25 pass focused on `Perihelion/build/spacecraft_tests launch` and `ctest --test-dir Perihelion/build -R '^(continuous_flight|flight_controls)$' -V`. Run `ctest --test-dir Perihelion/build -R spacecraft -V` to repeat the flight checks and create `Perihelion/build/First-orbit.perihelion`. Run `cmake --build Perihelion/build --target solar_report` for the solar comparisons. Run `Perihelion/build/epoch01` to inspect the SI catalogue and `ctest --test-dir Perihelion/build -R 'lunar_|solar_' -V` to repeat the import and map checks. Run `Perihelion/build/nbody_tests` for the triangle and four-body checks, then `Perihelion/build/scene_tests many` for the insertion and replay tests. Run `Perihelion/build/ellipse_tests` for the numerical comparisons and `Perihelion/build/scene_tests elements` for snapshot compatibility and replay. The rendering tests write sample views including `sunward.png`, `behind-earth.png`, `lunar.png`, `insertion.png` and `gravity.png` into `Perihelion/build/`. To regenerate the three reference runs, error tables and plots, run the following command after the build. It replaces the generated files in `experiments/01-solar-system/outputs/`.

```sh
cmake --build Perihelion/build --target demo01
```

## Experiments

- [01 · Solar system](experiments/01-solar-system/README.md)
- [02 · The Roadster](experiments/02-roadster/README.md)
- [03 · Routes to Mars](experiments/03-mars-transfers/README.md)
- [05 · Three-body chaos](experiments/05-three-body/README.md)

[Full series](../README.md) · [Current progress](../PROGRESS.md)
