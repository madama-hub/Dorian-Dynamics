# How Dorian Dynamics is organized

**Start here for the code.** After [building the app](Perihelion/README.md#build-and-test-on-this-mac), double-click `Perihelion/Perihelion.app` in Finder. To study the physics, read the [two-body derivation](Perihelion/experiments/01-solar-system/WALKTHROUGH.md). To follow one frame from the simulation to the screen, read the [camera and rendering walkthrough](Perihelion/app/README.md).

## Runway and flight controls in 0.45

- [Runway coordinates](Perihelion/simulation/runway.hpp) define the strip in metres from the launch pad. [Relief](Perihelion/simulation/relief.hpp) supplies terrain height. [Aircraft](Perihelion/simulation/aircraft.cpp) integrates wheel contact, forces and guidance. [Aviation](Perihelion/app/aviation.mm) handles launch, a practice approach and capture during an existing flight.
- [Atlas](Perihelion/app/atlas.mm) commits the flight epoch at recovery. [Fleet](Perihelion/app/fleet.mm) samples ships on that clock. [Runway measurements](Perihelion/experiments/01-solar-system/RUNWAY45.md) show how the coordinates and velocity transform were checked.
- [Mac input](Perihelion/app/main.mm) routes a key to the [menu](Perihelion/app/pause_menu.mm) first, then to [flight controls](Perihelion/app/flight_keys.hpp). [Cockpit](Perihelion/app/cockpit.mm) reads the live state. [Flight history](Perihelion/app/history.mm) records changes such as requesting a landing.
- [Structural study](Perihelion/experiments/01-solar-system/STRUCTURE45.md) explains how each mount responds to force and torque, how a joint bends and which loads still cause immediate failure.

## Station operations and cameras in 0.44

- In 0.44.1 [the orbital camera](Perihelion/app/tracking.mm) follows the rotating launch site. [Landscape](Perihelion/app/landscape.mm) draws the view in local metres. [World](Perihelion/app/world.cpp) and [ground contact](Perihelion/simulation/ground.cpp) share the elevation model. [Map tests](Perihelion/app/tests/tracking.mm) exercise the descent, building selection and return to orbit.
- [Assembly](Perihelion/simulation/assembly.hpp) places modules and ships on the four arms. [Manifold](Perihelion/simulation/manifold.hpp) balances connected stores. [The derivation](Perihelion/experiments/01-solar-system/ARMS44.md) explains the lever arms and mass accounting.
- [Station operations](Perihelion/app/station.mm) handle construction and changes of mass. [Fleet](Perihelion/app/fleet.mm) transfers control. [Mission Control](Perihelion/app/mission_control.mm) exposes those actions. [Checkpoint](Perihelion/app/checkpoint.mm) restores the attachments from the saved ships.
- [Spaceport](Perihelion/app/spaceport.mm) controls the Sage Flats camera and building selection. [Tracking](Perihelion/app/tracking.mm) carries the camera between orbital views. [Map models](Perihelion/app/map_models.mm) put the ships at their physical locations.
- [Try the outpost](Perihelion/experiments/01-solar-system/OUTPOST44.md) · [Flight and save checks](Perihelion/app/tests/outpost.mm) · [Resource checks](Perihelion/simulation/tests/manifold.cpp) · [Map comparison](Perihelion/experiments/01-solar-system/MAPS44.md)

## Modular stations in 0.43

- [assembly.hpp](Perihelion/simulation/assembly.hpp) places four ports in core coordinates and sums the module masses and inertia tensors. [docking.hpp](Perihelion/simulation/docking.hpp) transforms port velocities and angular momentum between the core, visiting rocket and Earth-relative frames.
- [station.mm](Perihelion/app/station.mm) plans each approach and commits a delivery. [checkpoint.mm](Perihelion/app/checkpoint.mm) stores one layout per station and binds the selected port to each encounter in flight history.
- [models.cpp](Perihelion/app/models.cpp) builds the hub and attachments. [landscape.mm](Perihelion/app/landscape.mm) draws them in flight and caches the preview used by [Mission Control](Perihelion/app/mission_control.mm).
- [Physics checks](Perihelion/simulation/tests/assembly.cpp) · [Mac launch, handoff and replay tests](Perihelion/app/tests/construction.mm) · [Flight guide](Perihelion/experiments/01-solar-system/ASSEMBLY43.md)

## Fleet and display timing in 0.42

- [fleet.mm](Perihelion/app/fleet.mm) assigns spacecraft identities, samples inactive orbits and transfers control. [mission_control.mm](Perihelion/app/mission_control.mm) draws the selectable list and locator. [checkpoint.mm](Perihelion/app/checkpoint.mm) saves each flight in the same mission file.
- [ascent.cpp](Perihelion/simulation/ascent.cpp), [booster.cpp](Perihelion/simulation/booster.cpp) and [entry.cpp](Perihelion/simulation/entry.cpp) provide fractional display samples. The native view in [main.mm](Perihelion/app/main.mm) runs the optional live window benchmark. [landscape.mm](Perihelion/app/landscape.mm) and [world.cpp](Perihelion/app/world.cpp) reuse terrain geometry in a moving local frame.
- [Fleet test](Perihelion/app/tests/fleet.mm) · [Analytical motion test](Perihelion/simulation/tests/smooth.cpp) · [Live and offscreen timings](Perihelion/experiments/01-solar-system/PERFORMANCE42.md)

## Station missions in 0.41

- [station.mm](Perihelion/app/station.mm) moves the payload into the persistent world, synchronizes it with the active mission and manages the two burns. [rendezvous.cpp](Perihelion/simulation/rendezvous.cpp) searches for arrival times and solves the trajectory independently of the Mac UI.
- [orbit_control.hpp](Perihelion/simulation/orbit_control.hpp) stores the pending velocity match and latest release state. [docking.hpp](Perihelion/simulation/docking.hpp) takes over as the ports approach. [tracking.mm](Perihelion/app/tracking.mm) and [flight_map.mm](Perihelion/app/flight_map.mm) display the same target.
- [Targeting study](Perihelion/experiments/01-solar-system/TARGET41.md) · [End-to-end test](Perihelion/app/tests/station.mm) · [Flight and save guide](Perihelion/experiments/01-solar-system/STATION41.md)

## Flight systems in 0.40

- [contact.hpp](Perihelion/simulation/contact.hpp) implements the contact law. [booster.cpp](Perihelion/simulation/booster.cpp) integrates leg loads. [debris.cpp](Perihelion/simulation/debris.cpp) handles impacts between detached fragments.
- [resources.hpp](Perihelion/simulation/resources.hpp) routes propellant and integrates battery charge. [damage.hpp](Perihelion/simulation/damage.hpp) defines the detached fin and heat shield states. [polar.hpp](Perihelion/simulation/polar.hpp) includes the section stall and drag models.
- [docking.hpp](Perihelion/simulation/docking.hpp) integrates the service module, capture, shared connections and release. [orbital_flight.mm](Perihelion/app/orbital_flight.mm) synchronizes the hardware clock with the primary trajectory. [checkpoint.mm](Perihelion/app/checkpoint.mm) and [history.mm](Perihelion/app/history.mm) preserve those states through saves and rewind.
- [Flight guide](Perihelion/experiments/01-solar-system/FLIGHT40.md) · [Conservation tests](Perihelion/simulation/tests/docking.cpp) · [Mac practice flights](Perihelion/app/tests/recovery.mm)

## Flight physics in 0.36

- [earth.hpp](Perihelion/simulation/earth.hpp) transforms rotating and inertial states. [tracer.cpp](Perihelion/engine/src/tracer.cpp) evaluates differential gravity and the optional J₂ correction. [flight.cpp](Perihelion/simulation/flight.cpp) advances the probe and predicts the map path. [earth.cpp](Perihelion/simulation/tests/earth.cpp) checks the frame changes, nodal drift and forecast.
- [booster.cpp](Perihelion/simulation/booster.cpp) integrates translation and angular motion after separation. [part_health.cpp](Perihelion/simulation/part_health.cpp) assigns heat and structural loads to each attached rocket part. [flight_state.cpp](Perihelion/simulation/flight_state.cpp) and [checkpoint.mm](Perihelion/app/checkpoint.mm) store the changing state and replay frames.
- [polar.hpp](Perihelion/simulation/polar.hpp) computes wing drag. [aero_polar.py](Perihelion/experiments/01-solar-system/analysis/aero_polar.py) fits and checks that relation on separate test flights. [Run all five experiments](Perihelion/experiments/01-solar-system/PHYSICS36.md).

## Graphics in 0.35.1

- [landscape.mm](Perihelion/app/landscape.mm) sets the chase camera, poses both stages and chooses the renderer. [world.cpp](Perihelion/app/world.cpp) builds the adaptive ground mesh and reprojects nearby views.
- [gpu.mm](Perihelion/app/gpu.mm) orders Metal passes and lends each completed image to AppKit. [gpuShaders.hpp](Perihelion/app/gpuShaders.hpp) contains light-space depth, material shading, bloom and display resolve. [skyShaders.hpp](Perihelion/app/skyShaders.hpp) builds a 3D noise volume and integrates cloud density along the camera rays. [weather.cpp](Perihelion/app/weather.cpp) supplies the broader weather field and the software fallback. [finishes.hpp](Perihelion/app/finishes.hpp) maps vehicle parts to materials.
- [spheres.cpp](Perihelion/app/spheres.cpp) shades the orbital map in parallel. [graphics.mm](Perihelion/app/tests/graphics.mm) checks terrain reprojection, weather, mesh attributes and Metal image lifetime. [Graphics guide](Perihelion/experiments/01-solar-system/GRAPHICS.md)

## Independent stages and the solar map in 0.34

- [ascent.cpp](Perihelion/simulation/ascent.cpp) protects the landing reserve. [booster.cpp](Perihelion/simulation/booster.cpp) takes the separated mass and integrates its powered descent. [history.mm](Perihelion/app/history.mm) routes inputs to the selected stage.
- [landscape.mm](Perihelion/app/landscape.mm) poses both vehicles in the same tangent frame. [world.cpp](Perihelion/app/world.cpp) defines terrain under the fixed recovery pad. [hud.hpp](Perihelion/app/hud.hpp) holds the shared control styles.
- [flight_map.mm](Perihelion/app/flight_map.mm) supplies the vehicle states and current planetary sample. [atlas.mm](Perihelion/app/atlas.mm) and [tracking.mm](Perihelion/app/tracking.mm) share camera math and rendering between the tracking station, preview overlays and live flight.
- [Recovery walkthrough and measurements](Perihelion/experiments/01-solar-system/RECOVERY.md)

## Moving fuel, wheels and rewind in 0.33

- [slosh.hpp](Perihelion/simulation/slosh.hpp) stores liquid displacement and velocity per tank. [rocket.cpp](Perihelion/simulation/rocket.cpp) uses them in the moving mass properties. [aircraft.cpp](Perihelion/simulation/aircraft.cpp) combines them with wheel forces. [aircraft_models.cpp](Perihelion/app/aircraft_models.cpp) poses the undercarriage.
- [history.hpp](Perihelion/app/history.hpp) defines the recording and playhead. [history.mm](Perihelion/app/history.mm) records, seeks and branches. [transport.mm](Perihelion/app/transport.mm) owns the clock and scrubber. [checkpoint.mm](Perihelion/app/checkpoint.mm) encodes the vehicle and its history.
- [The flight guide](Perihelion/experiments/01-solar-system/REWIND.md) explains the equations, controls, assumptions and pending comparisons.

## Six degrees of freedom in 0.32

- [main.mm](Perihelion/app/main.mm) tracks held keys. [atlas.mm](Perihelion/app/atlas.mm) dispatches button actions and tank transfers. [cockpit.mm](Perihelion/app/cockpit.mm) draws the shared navball and uses the same layout for clicks.
- [aircraft.cpp](Perihelion/simulation/aircraft.cpp) and [ascent.cpp](Perihelion/simulation/ascent.cpp) integrate the vehicle state. [attitude.hpp](Perihelion/simulation/attitude.hpp) defines the body rotation. [actuators.hpp](Perihelion/simulation/actuators.hpp) allocates wheel torque and thruster effort.
- [orbit_control.hpp](Perihelion/simulation/orbit_control.hpp) advances the upper stage. [orbital_flight.mm](Perihelion/app/orbital_flight.mm) passes its velocity changes to [flight.cpp](Perihelion/simulation/flight.cpp). [solar_snapshot.cpp](Perihelion/app/solar_snapshot.cpp) records fractional impulse times. [checkpoint.mm](Perihelion/app/checkpoint.mm) stores the rest of the vehicle.
- [The flight exercises](Perihelion/experiments/01-solar-system/PILOT.md) link the controls to the measurements.

## Dynamic stability, atmosphere and debris in 0.31

- [stability.cpp](Perihelion/simulation/stability.cpp) integrates paired pitch tests from the forces in [aircraft.cpp](Perihelion/simulation/aircraft.cpp) and [rocket.cpp](Perihelion/simulation/rocket.cpp). [lab.mm](Perihelion/app/lab.mm) caches the time histories and uses the selected time to pose the 3D preview.
- [atmosphere.hpp](Perihelion/simulation/atmosphere.hpp) supplies air properties. [ascent.cpp](Perihelion/simulation/ascent.cpp) handles stabilization, flexible joints and firing order. [debris.cpp](Perihelion/simulation/debris.cpp) propagates the released bodies. [flight_state.cpp](Perihelion/simulation/flight_state.cpp) persists their trajectories and hardware state.
- [mission.mm](Perihelion/app/mission.mm) connects the flight controls to the instruments. [landscape.mm](Perihelion/app/landscape.mm) follows the selected body while [flight_map.mm](Perihelion/app/flight_map.mm) shows its gravity-only forecast. [flight_film.mm](Perihelion/app/tests/flight_film.mm) records a demonstration directly from the simulation. See [measurements and replays](Perihelion/experiments/01-solar-system/DYNAMICS.md).

## Flight controls and structural limits in 0.30

- [controls.hpp](Perihelion/simulation/controls.hpp) defines the angles, the most loaded member and the result of a fixed-control pitch test. The [Flight lab](Perihelion/app/lab.mm) asks the aircraft or rocket force model to evaluate each point on the plot.
- [aircraft.cpp](Perihelion/simulation/aircraft.cpp) converts attitude targets into hinge motion. [ascent.cpp](Perihelion/simulation/ascent.cpp) steers the core engines and [rocket.cpp](Perihelion/simulation/rocket.cpp) computes the resulting forces and joint loads. The [control experiments](Perihelion/experiments/01-solar-system/CONTROLS.md) show how to audit those calculations.
- [aircraft_models.cpp](Perihelion/app/aircraft_models.cpp), [models.cpp](Perihelion/app/models.cpp), [attached.cpp](Perihelion/app/attached.cpp) and [effects.cpp](Perihelion/app/effects.cpp) use the actual control angles and failure record to render the moving parts, exhaust and damage. [articulation.mm](Perihelion/app/tests/articulation.mm) checks movement directions.

## Forces and collisions in 0.29

- [centers.hpp](Perihelion/simulation/centers.hpp) exposes the three reference points in local metres. [placement.mm](Perihelion/app/placement.mm) projects them onto the same camera as the hardware and previews selected fuel and stage settings.
- [rocket.cpp](Perihelion/simulation/rocket.cpp) computes mass properties, thrust and aerodynamic moments. [ascent.cpp](Perihelion/simulation/ascent.cpp) combines them with bounded control torque. [aircraft.cpp](Perihelion/simulation/aircraft.cpp) handles wing and pod loads, body rates and ground strikes.
- [clearance.cpp](Perihelion/app/clearance.cpp) tests convex envelopes of solid parts from the mesh generators. [The force lab](Perihelion/experiments/01-solar-system/FORCES.md) explains the equations, comparison flights and limitations. [force_steps.py](Perihelion/experiments/01-solar-system/analysis/force_steps.py) varies solver rates outside the app.

## Part placement and tracking in 0.28

- [attachments.hpp](Perihelion/simulation/attachments.hpp) defines the mount and symmetry group shared by both builders. [placement.mm](Perihelion/app/placement.mm) casts the pointer ray through the hangar camera, handles edits and estimates the mass center. [attached.cpp](Perihelion/app/attached.cpp) turns the same local coordinates into hardware and booster exhaust.
- [tracking.mm](Perihelion/app/tracking.mm) interpolates camera distance, follows live body positions and projects the markers for drawing and picking. [atlas.mm](Perihelion/app/atlas.mm) supplies the tracking station and timeline. [The walkthrough](Perihelion/experiments/01-solar-system/WORKSHOP.md) explains the model and its limits.

## The space center in 0.27

- [main.mm](Perihelion/app/main.mm) opens the window and translates keyboard input into actions. [atlas.mm](Perihelion/app/atlas.mm) decides which scene owns each action. [spaceport.mm](Perihelion/app/spaceport.mm) draws the campus, workshop interiors and airfield. The campus shares one camera between drawing and click detection.
- [builder.mm](Perihelion/app/builder.mm) and [aviation.mm](Perihelion/app/aviation.mm) edit temporary designs. [rocket.hpp](Perihelion/simulation/rocket.hpp) and [aircraft.hpp](Perihelion/simulation/aircraft.hpp) hold the physical parts. Rolling out creates a flight. Canceling restores the previous scene.
- [aircraft.cpp](Perihelion/simulation/aircraft.cpp) computes runway and airborne dynamics. [aircraft_models.cpp](Perihelion/app/aircraft_models.cpp) builds the geometry. [landscape.mm](Perihelion/app/landscape.mm) positions the vehicle from its simulated pose.
- [flight_map.mm](Perihelion/app/flight_map.mm) reads position and velocity and draws the instantaneous Earth orbit. [checkpoint.mm](Perihelion/app/checkpoint.mm) handles designs and flight checkpoints. [The walkthrough](Perihelion/experiments/01-solar-system/SPACE-CENTER.md) links each choice to a measurement.

The synthetic examples further down explain the foundational code. They run in separate experiments and fixtures. The spaceflight app has no binary editor or sandbox switch.

## 1. The workspace

Dorian Dynamics is the whole portfolio. Perihelion is its first working application. Episode numbers describe the public series, while versions indicate software progress. Versions 0.1 through 0.44.1 belong to episode 01.

```text
Dorian Dynamics/
├── README.md                 Series index and quick start
├── STRUCTURE.md              This guide
├── PROGRESS.md               Latest working version, tests and open questions
├── .gitignore                Local files excluded from Git
├── Perihelion/               Orbital mechanics and the Mac application
├── Vector/                   Future local flight and booster catch study
└── Aether/                   Future fluid dynamics study
```

Vector and Aether currently hold briefs. Their future physics models will differ from point-mass gravitational dynamics.

## 2. Inside Perihelion

```text
Perihelion/
├── Perihelion.app            Local Finder application after installation
├── README.md                 Launch, compile and test
├── DESIGN.md                 Decisions, mathematical model and future milestones
├── design/                   Stock file study, optional audit and interactive fuel example
├── CMakeLists.txt            Build targets, dependencies, tests and app packaging
├── requirements.txt          Pinned Python and CMake tools for development
├── engine/                   Reusable C++ equations and integration
│   ├── ARCHITECTURE.md       Proposed sessions, vehicles, forces and replay
│   ├── include/perihelion/   Interfaces used by the app and experiment
│   ├── src/                  Implementations of those interfaces
│   └── tests/                Checks for reusable numerical behavior
├── simulation/               Solar timeline, optional Earth flight and checkpoints
├── worlds/solar-system/      Shared JPL epoch, import script and C++ catalogue
│   ├── jd2451545-v1/         Starting system and shared DE440 gravity parameters
│   └── earth-moon-v1/        Earth and Moon separately at the same epoch
├── app/                      Desktop viewer, camera and user controls
│   └── tests/                Camera, clock, selection and rendering tests
├── experiments/              The scientific questions and their evidence
│   ├── 01-solar-system/      Working binary and validation scripts
│   │   ├── analysis/         Independent measurement and plotting
│   │   ├── reference/        Same-epoch control and six later dates for tests
│   │   ├── tests/            Scenario and recording checks
│   │   └── outputs/          Generated trajectories, metrics and plots
│   ├── 02-roadster/          Future tracer study
│   ├── 03-mars-transfers/    Future trajectory search
│   └── 05-three-body/        Future sensitivity study
├── build/                    Generated binaries, intermediate files and test views
└── .venv/                    Local Python environment, CMake and plotting tools
```

Saved `.perihelion` snapshots and `.perirocket` designs are personal simulation data. Put them wherever you choose outside generated folders. They are excluded from Git. Open them in Finder or from the application's File menu.

The installed `Perihelion.app` is a macOS application bundle. Finder presents it as one icon. Inside it, `Contents/MacOS/Perihelion` is the compiled executable, `Contents/Resources` contains the icon and `Info.plist` describes the app to macOS. You can run it without Python or a Terminal window. The separate `build/Perihelion.app` is a build product. Running the install command copies the latest version into the project folder. Quit an older running copy before opening an updated one.

**What to preserve.** Keep the source, tests, documentation, icon resources, CMake configuration, dependency list, inputs and any irreplaceable observations. `.venv/`, `build/`, `outputs/` and the app bundle are generated locally. A rebuild can reproduce the example outputs. Keep a separate copy of any run you want to preserve before regenerating its files. Change source files outside the generated directories.

## 3. Why the code is divided this way

### The engine knows how gravity works

- [`binary.hpp`](Perihelion/engine/include/perihelion/binary.hpp) defines the public interface. A `Vec3` is three double-precision numbers. A `Body` groups a gravitational parameter, position and velocity. `Bodies` is a vector whose index identifies a body within the run. A `Simulation` owns those bodies, the acceleration cache, step size and integer clock.
- [`binary.cpp`](Perihelion/engine/src/binary.cpp) implements `gravity` and `Simulation::step`. It computes a complete candidate state before replacing the old one. A singular update leaves the last complete state intact.
- [`binary_tests.cpp`](Perihelion/engine/tests/binary_tests.cpp) checks the force law, a genuine three-dimensional step, collision rejection, momentum and independent instances. These checks do not need a window.

- [`nbody.cpp`](Perihelion/engine/tests/nbody.cpp) checks inertial motion, a rotating triangle and all 24 orderings of a four-body example. The original filenames `binary.hpp` and `binary.cpp` remain in place. The same loop now handles every unordered pair.

A `.hpp` header tells other files what types and operations exist. A `.cpp` file supplies compiled C++ code. The `include/perihelion/` path lets clients include `perihelion/binary.hpp` by a stable name. CMake compiles the engine as one library and links that library into both programs. Changing gravity in one place affects both.

### From the pad to orbit and back

- [Continuous flight](Perihelion/experiments/01-solar-system/CONTINUOUS-FLIGHT.md) follows the default rocket through the whole application.
- [Rocket data](Perihelion/simulation/rocket.hpp) and [mass calculations](Perihelion/simulation/rocket.cpp) serve both the [editor](Perihelion/app/builder.mm) and the flight solver. The editor holds a draft until rollout.
- [World](Perihelion/app/world.cpp) provides the terrain and height query. [Landscape](Perihelion/app/landscape.mm) transforms the globe, vehicle and port into the chase camera frame. [Models](Perihelion/app/models.cpp), [effects](Perihelion/app/effects.cpp) and [lighting](Perihelion/app/lighting.cpp) feed [Metal](Perihelion/app/gpu.mm) or the [CPU fallback](Perihelion/app/raster.cpp). [Weather](Perihelion/app/weather.cpp) generates the spherical cloud and haze layer and surface detail tile. [Metal shaders](Perihelion/app/gpuShaders.hpp) interpolate normals and blend the terrain texture according to slope.
- [Attitude](Perihelion/simulation/attitude.hpp) advances a rigid body's spin. [Atmosphere](Perihelion/simulation/atmosphere.hpp) supplies density, drag and heating. [Orbital flight](Perihelion/app/orbital_flight.mm) owns the temporary solar timeline during 3D coast.

- [`ground.cpp`](Perihelion/simulation/ground.cpp) advances the small hop vehicle and defines the terrain. [`ground.mm`](Perihelion/app/ground.mm) draws the site and handles flight controls.
- [`ascent.cpp`](Perihelion/simulation/ascent.cpp) integrates one to four stages. [`entry.cpp`](Perihelion/simulation/entry.cpp) computes the deorbit burn and simulates descent. [`mission.mm`](Perihelion/app/mission.mm) draws both and passes accepted results to the solar session.
- [`flight.cpp`](Perihelion/simulation/flight.cpp) computes burn vectors, trials and circularization. [`maneuver.mm`](Perihelion/app/maneuver.mm) lets you edit those inputs and inspect the prediction. [`solar.cpp`](Perihelion/simulation/solar.cpp) replays the ordered velocity changes.
- The [flight exercise](Perihelion/experiments/01-solar-system/FLIGHT.md) follows all four models and their assumptions.

### One spacecraft uses three layers

1. [`engine/src/tracer.cpp`](Perihelion/engine/src/tracer.cpp) can advance a test particle relative to any primary. Give it SI vectors and the massive bodies at the start of a step. It has no Earth preset, buttons or file paths.
2. [`simulation/flight.hpp`](Perihelion/simulation/flight.hpp) defines the Earth-specific settings, the insertion step and the stored flight states. [`simulation/solar.cpp`](Perihelion/simulation/solar.cpp) advances the optional spacecraft alongside the ten massive bodies, keeps daily checkpoints and replays the appropriate segment after a seek.
3. [`app/spacecraft.mm`](Perihelion/app/spacecraft.mm) draws the preview, instrument panel and orbit guide. [`app/atlas.mm`](Perihelion/app/atlas.mm) switches between that view and the planetary maps without advancing time. Pressing **C** opens the preview or frames a live flight. Pressing **Return** in preview calls `Timeline::place` with the requested orbit.

To trace a result independently, start with [the derivation](Perihelion/experiments/01-solar-system/SPACECRAFT.md), then read [the C++ tests](Perihelion/experiments/01-solar-system/tests/spacecraft.cpp) and [the SciPy comparison](Perihelion/experiments/01-solar-system/analysis/spacecraft.py). Only the tests require SciPy.

### The world catalogue defines the starting state

[`worlds/solar-system`](Perihelion/worlds/solar-system) holds a single versioned starting epoch. `sources.py` can explicitly download a separate archive. During the build, `import_epoch.py` validates the local files and writes two SI tables into the build directory. `catalogue.cpp` compiles these read-only starting states. The app and `epoch01` use the ten-body model. `epoch01 --baseline` and `solar01 3072 --baseline` retain the original nine bodies. Each run copies only one roster, so the aggregate mass never appears together with Earth and the Moon. The Sun-relative control stays in the experiment's [reference folder](Perihelion/experiments/01-solar-system/reference). Only the tests read it. The [epoch walkthrough](Perihelion/experiments/01-solar-system/EPOCH.md) follows one vector through those steps.

### Experiment 01 knows which question we are asking

- [`circle.hpp`](Perihelion/experiments/01-solar-system/circle.hpp) owns the synthetic 4:1 scenario. Both executables call `initial_state()`. The sandbox derives the center of mass from each body’s gravitational parameter.
- [`ellipse.hpp`](Perihelion/experiments/01-solar-system/ellipse.hpp) converts eccentricity and inclination into a starting pair and chooses a fixed step. [`tests/ellipse.cpp`](Perihelion/experiments/01-solar-system/tests/ellipse.cpp) independently solves Kepler’s equation. [`ELLIPSE.md`](Perihelion/experiments/01-solar-system/ELLIPSE.md) explains the math and measurements.
- [`main.cpp`](Perihelion/experiments/01-solar-system/main.cpp) is the entry point of `orbit01`, the command-line experiment. It runs the three step sizes, writes SI data and records run metadata.
- [`measure.py`](Perihelion/experiments/01-solar-system/analysis/measure.py) independently evaluates the analytical circle at matching times. It calculates invariants, position error and convergence. It checks the input against the declared benchmark, so changing the scenario requires deliberate new reference calculations.
- [`plot.py`](Perihelion/experiments/01-solar-system/analysis/plot.py) draws the scientific plots. It cannot change the path it reads. [`tests/initial.cpp`](Perihelion/experiments/01-solar-system/tests/initial.cpp), [`recording.py`](Perihelion/experiments/01-solar-system/tests/recording.py) and [`accuracy.py`](Perihelion/experiments/01-solar-system/tests/accuracy.py) check the starting state, output schedule and full benchmark.
- [`BENCHMARK.md`](Perihelion/experiments/01-solar-system/BENCHMARK.md) records predictions and acceptance limits. [`WALKTHROUGH.md`](Perihelion/experiments/01-solar-system/WALKTHROUGH.md) explains the equations. [`README.md`](Perihelion/experiments/01-solar-system/README.md) records the measured results and commands.

### The app knows how to present the experiment

- [`lunar.hpp`](Perihelion/app/lunar.hpp) derives the shared center of mass and local ellipse from the current state. [`lunar.mm`](Perihelion/app/lunar.mm) draws the 3D pair, its path, Sun direction, scale and Sun-centered inset. [`spheres.cpp`](Perihelion/app/spheres.cpp) shades the enlarged markers with light from the current solar position.
- [`atlas.mm`](Perihelion/app/atlas.mm) draws the moving Solar System from the latest whole step, with instantaneous ellipses and arcs of past motion. [`drawing.hpp`](Perihelion/app/drawing.hpp) declares drawing functions shared with the simulation.

- [`main.mm`](Perihelion/app/main.mm) is the desktop entry point. It opens the window, installs the menu and routes timer ticks, keys, drags and gestures. `.mm` means Objective-C++. The same file can call Apple's AppKit methods and C++ objects directly.
- [`scene.hpp`](Perihelion/app/scene.hpp) and [`scene.cpp`](Perihelion/app/scene.cpp) contain `Insertion`, `Playback`, `Camera` and `View`. Playback decides how many fixed steps are due. Camera stores where you are looking. View projects world positions into screen coordinates for this frame. These classes are plain C++ and can be tested without opening a Mac window.
- [`checkpoint.mm`](Perihelion/app/checkpoint.mm) packages designs and format 8 mission saves. [`flight_state.cpp`](Perihelion/simulation/flight_state.cpp) restores flight phases and solver clocks. [`state_io.hpp`](Perihelion/simulation/state_io.hpp) reads and writes bounded fields in little-endian order. [`resume.mm`](Perihelion/app/tests/resume.mm) verifies resumption in a separate process.
- [`solar_snapshot.hpp`](Perihelion/app/solar_snapshot.hpp) and [`solar_snapshot.cpp`](Perihelion/app/solar_snapshot.cpp) save the map and solar clock as format 4, format 5 for simple probe flights, format 6 with impulses and format 7 for launch handoffs. [`Timeline::restore`](Perihelion/simulation/solar.cpp) validates the daily history and replays the current partial day. [`Info.plist.in`](Perihelion/app/Info.plist.in) declares the Finder file type.
- [`snapshot.hpp`](Perihelion/app/snapshot.hpp) and [`snapshot.cpp`](Perihelion/app/snapshot.cpp) store and validate sandbox snapshots as versioned text. [`snapshot_file.mm`](Perihelion/app/snapshot_file.mm) handles atomic writes and file loading with macOS Foundation. The file picker stays in `main.mm`.
- [`display.hpp`](Perihelion/app/display.hpp) and [`display.mm`](Perihelion/app/display.mm) define the on-screen controls, convert clicks into actions and draw the map. The same button rectangles drive drawing and hit detection.
- [`spheres.hpp`](Perihelion/app/spheres.hpp) and [`spheres.cpp`](Perihelion/app/spheres.cpp) produce the enlarged shaded spheres. Their colors and visual radii have no influence on mass or gravity. `icon.svg` is the icon artwork. `Perihelion.icns` contains the Mac icon sizes packaged by CMake.
- [`scene_tests.cpp`](Perihelion/app/tests/scene_tests.cpp) checks projection and timing. [`render.mm`](Perihelion/app/tests/render.mm) renders example frames and checks selection, zoom, reset and state preservation.

## 4. Trace one frame

For the Solar System, [`main.mm`](Perihelion/app/main.mm) measures wall time and passes it to [`solar::Timeline`](Perihelion/simulation/solar.cpp). The timeline converts the requested days per second to a whole-step target. `solar::Run` restores an earlier checkpoint when needed and runs the same C++ `Simulation::step` as the binary. [`atlas.mm`](Perihelion/app/atlas.mm) displays the result. [`solar_run.cpp`](Perihelion/experiments/01-solar-system/solar_run.cpp) uses `Run` without the Mac window. Only [the evaluator](Perihelion/experiments/01-solar-system/analysis/solar.py) compares that trajectory with the withheld epochs.

The diagram below follows the sandbox.

```text
                    circle.hpp   initial conditions
                          │
                          ▼
                C++ Simulation   fixed-step state
                    │         │
         orbit01    │         │   Perihelion.app
                    ▼         ▼
           trajectory CSV    Playback → Camera → Display
                    │                              │
                    ▼                              ▼
             measure.py                     Live Mac window
                    │
                    ▼
                plot.py
```

Each path creates its own simulation from the same starting data. The live app does not load a movie or consume the exported CSVs.

**When you drag**, `OrbitView::mouseDragged` reads pointer movement. `Camera::orbit` changes two angles. `Camera::view` constructs three perpendicular axes. `View::project` maps each body onto the window. `Display::draw` presents the result. The drag handler never calls `Simulation::step`. Try this while paused to isolate the camera's effect.

**When you press M**, the camera follows the changing center of mass. Every past point on the Moon’s trail uses the center at that past instant. Using the current center for all those points would leave a large displacement from the pair’s trip around the Sun. Press **E** to subtract Earth’s position and velocity from the Moon’s for inspection. None of those operations changes the ten bodies in the solver. [Work through the equations](Perihelion/experiments/01-solar-system/LUNAR.md).

**When time passes in the sandbox**, `updateClock` reads a monotonic clock. `Playback::advance` converts elapsed time into whole steps. `Simulation::step` applies gravity and velocity Verlet. `Playback::positions` interpolates a display sample for the unfinished fraction. Draw operations use that sample without feeding it back into the authoritative state.

**When you edit**, `Display` holds the existing timeline and a separate preview. Changing a slider constructs the candidate orbit from `Elements`. The preview camera stays independent while you inspect it. Start orbit moves the preview into the live session. Cancel discards the preview. Neither action modifies files on disk.

**When you add a body**, `Insertion::initialState` in [scene.cpp](Perihelion/app/scene.cpp) takes the last complete solver state, appends the new mass and changes to the new center-of-mass frame. The preview runs a separate `Simulation` to draw the dashed paths. Pressing Return accepts the new timeline. The [worked example](Perihelion/experiments/01-solar-system/MUTUAL-GRAVITY.md) explains why the map then shows a different speed from the slider.

**When you rewind**, [`Playback::moveTo`](Perihelion/app/scene.cpp) restores the checkpoint at the start of the target time window and runs forward to the requested step. The [timeline tutorial](Perihelion/app/TIMELINE.md) works through a fractional step and a 100-orbit test.

## 5. Where would I make a change?

| Goal | Start in | First check |
| --- | --- | --- |
| Change gravity or the integrator | `engine/src/binary.cpp` | Force and Verlet tests, then circular accuracy |
| Create a different physical scenario | A new fixture beside `circle.hpp` | Derive a new independent reference |
| Change playback speeds | `app/scene.hpp` | Timeline and snapshot tests |
| Change the saved data format | `app/checkpoint.mm`, `simulation/flight_state.cpp`, `app/solar_snapshot.cpp` or `app/snapshot.cpp` | Round-trip, version and corruption checks |
| Change zoom sensitivity or viewing angle | `app/scene.cpp` and `app/main.mm` | Camera tests, pause and drag |
| Change the planet colors | `app/spheres.cpp` | Render the system and close-up views |
| Change labels and overlay placement | `app/display.mm` | Inspect the small-window and default views |
| Add a measured diagnostic | `analysis/measure.py` | Check against an exact or independent reference |
| Add a test or executable | `CMakeLists.txt` | Reconfigure, build and run CTest |

## 6. How CMake turns the files into an app

[`CMakeLists.txt`](Perihelion/CMakeLists.txt) specifies what to compile and which pieces to link. A library is code another target can call. An executable has its own entry point. A build target is a named result or action that CMake can produce.

| Target | Role |
| --- | --- |
| `perihelion` | Builds the reusable gravity and integration code. |
| `solar_catalogue` | Checks local JPL inputs, converts them to SI and builds the C++ table. |
| `solar_snapshot` | Saves and restores the solar timeline and camera without AppKit. |
| `solar_session` | Advances dated states, stores daily checkpoints and supports rewind. |
| `spacecraft_tests` | Checks placement, isolated orbits and flight replay. Also exports hourly states for the independent one-day comparison. |
| `solar01` | Emits a full year of daily states and invariant diagnostics for the chosen steps per day. |
| `solar_report` | Verifies refinement, DOP853 and 72 comparisons for 0.8 alongside 54 for the 0.7 control. |
| `epoch01` | Prints the ten initial states (nine with `--baseline`) as CSV for inspection and validation. |
| `orbit01` | Links the engine to the experiment's command-line entry point. |
| `orbital_scene` | Links the engine to the C++ camera and playback code. |
| `mac_map` | Adds native drawing and sphere shading to the scene on macOS. |
| `PerihelionApp` | Links the map to the Mac window and input handlers. Packages the result as `Perihelion.app`. |
| `demo01` | Runs `orbit01`, then measurement and plotting in sequence. |

CTest runs the registered checks. If a number looks wrong in the viewer, compare it with `solar01` at an elapsed day boundary or `orbit01` at the corresponding binary step. Agreement narrows the search to the shared physics, the inputs or your reference. If only the image looks wrong, pause and test the camera and rendering separately.

The Mac build has 24 registered tests. [Build and launch instructions](Perihelion/README.md#build-and-test-on-this-mac) include the command to refresh the Finder copy.
