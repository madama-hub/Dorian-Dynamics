# Perihelion 0.45 · Sage Flats runway

## Fly the same aircraft from takeoff to landing

Open **Aircraft hangar** at Sage Flats, keep the stock Swift and choose **Runway**. Stay at 1× and press **Space** to start the roll. Watch the clock. At about 13–14 seconds, while the aircraft is still low over the pavement, press **L** or click **Land 36**. Guidance lowers the nose, deploys 15° flaps, flares, then brakes after contact. The aircraft keeps its velocity, attitude, fuel and elapsed time throughout. Waiting too long leaves too little room to stop.

**M** opens the live map. Click **Vehicle** to see the runway from above, then **Inspect** for a close view of the aircraft. **Sage Flats** centers the campus. Press **M** again to return to the chase camera. **Esc** opens the menu. Use **History** to revisit rotation or contact.

For a longer approach, open **Aircraft hangar → Final approach**. This starts the selected design in flight, aligned with the southern threshold. The stock design also has a shortcut from the repository root.

```sh
open -n Perihelion/Perihelion.app --args --landing
```

Leave guidance on for a demonstration. **L** disconnects landing guidance. **W/S** pitch down/up, **A/D** yaw and **Q/E** roll. **G** controls the gear, **Option+F** cycles flaps and **U** switches the position lights. Cut power with **X** and hold **B** for manual braking. A landing requires stopping on the strip. A heavy airframe, high sink rate, asymmetric thrust or an overrun can defeat the assist.

### Reproduce a flight and replay it

From the repository root, build the test and optional movie tool. Use a fresh destination for each render. The test writes screenshots and a replay into the current directory. The film shows one uninterrupted takeoff and landing at 1.5 times real speed.

```sh
cd Perihelion
.venv/bin/cmake --build build --parallel 7 --target pause_menu_tests flight_film
mkdir -p build/045
cd build/045
../pause_menu_tests --images
../flight_film Runway.mp4 --runway
open -n -a ../../Perihelion.app Sage-Flats.perihelion
```

With the Swift at 1×, the app test requested landing at 13.4 s and reached a full stop 930.86 m past the threshold at 27.283 s. It recovered a checkpoint made after the command and rewound to 12.4 s. In the exported save choose **Replay** to watch the recorded landing, or steer to start a new branch. A second check launched a final approach with three spacecraft already in orbit. The test compared a parked spacecraft before and after the return to the hangar, including the fractional solar step.

## Where the runway lives

The previous flight view drew a separate field. The hangar exit, chase camera and map now use one 1,210 m by 34 m strip. Its center lies 277 m west of the launch pad. The markings follow the direction of travel. Runway 36 points north, with 18 at the opposite end.

- [runway.hpp](../../simulation/runway.hpp) defines the thresholds, the grade of the valley and the transformation from aircraft coordinates to the rotating Earth.
- [spaceport.mm](../../app/spaceport.mm) draws the pavement, threshold bars, edge lamps and taxiway beside the hangars. The pavement follows the spherical surface in panels at most 40 m long.
- [ground.cpp](../../simulation/ground.cpp) and [relief.hpp](../../simulation/relief.hpp) define the local grading and broader procedural relief sampled by the wheels and [world.cpp](../../app/world.cpp). Around the runway, the terrain mesh retains enough detail to prevent a large hillside triangle from covering the strip in map view.
- [landscape.mm](../../app/landscape.mm) displays the aircraft and buildings in the same camera frame. [flight_map.mm](../../app/flight_map.mm) projects the live state at the aircraft's simulation time.
- [aircraft.cpp](../../simulation/aircraft.cpp) integrates forces and torque at 120 Hz. Each wheel tests its own ground height and pavement boundary. Nose-wheel steering, rudder and differential braking can resist a yawing moment during the roll.

## Why the speed on the map matters

The aircraft origin is 85 m inside the southern threshold. Local distances are north along the runway `x`, vertically above the spherical datum `y`, and east across the runway `z`, in metres. The initial local coordinates are all zero. With Earth radius `R = 6,378,137 m`, the ray through the tangent plane is

```text
b = (R, −277 + z, x − 520)
n = b / |b|
p = (R + y) n
```

At the pad the fixed Cartesian axes point up, east and north. Normalize the ray so that motion along the field preserves the altitude datum. Differentiating the same position gives the Earth-fixed velocity

```text
d = (0, vz, vx)
v = vy n + (R + y) / |b| × (d − n (n · d))
```

The existing spin transform rotates the state to the current world time and adds the velocity from Earth's rotation. A parked aircraft therefore moves through inertial space. The cockpit and lower map readout show speed relative to the airfield, which is zero at rest. The map uses the inertial state to draw the aircraft at the correct place on Earth. The solar timeline and parked vehicle positions are sampled at the flight epoch plus elapsed time.

## Guidance and contact

The practice approach begins 1,250 m before the threshold. A three-degree path aims 115 m beyond that threshold. Initial horizontal speed is the larger of 48 m/s and 1.26 times the design's full-fuel stall estimate. The pilot or guidance controls the same actuators. Guidance uses lift trim and a vertical-speed correction to approach the path. Close to the ground it reduces the requested sink rate and cuts thrust. Contact location depends on the resultant motion and can be well beyond the aim point.

The stock aircraft has three compliant wheels. Wheel compression, spin, steering, grip and brake torque determine rollout. Stopping requires both main wheels loaded, low throttle, low speed and small pitch and roll rates. A save records the start type separately from the active guidance mode, so taking manual control does not change where a reset will start.

## Reproduce the checks

From the repository root on macOS, with the project environment installed, run

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel 3 --target aircraft_tests aircraft_motion_tests aircraft_forces_tests aircraft_controls_tests
ctest --test-dir Perihelion/build -R aircraft --output-on-failure
Perihelion/build/aircraft_tests
```

[The headless check](../../simulation/tests/aircraft.cpp) verifies surveyed coordinates, the four edges, contact with raised terrain, the initial gear reaction and deterministic continuation from an approach save. It also compares the analytic map velocity with the centered difference of inertial positions. The acceptance bound is 0.000002 m/s at a 1 s half-interval with at least a threefold reduction from 2 s. The measured discrepancies were 1.738 × 10⁻⁶ m/s at 2 s and 4.343 × 10⁻⁷ m/s at 1 s. This checks the coordinate transformation. It does not measure the flight model against a real aircraft.

| Stock guided final | Measured result |
| --- | ---: |
| First wheel contact | 30.067 s |
| Distance past southern threshold at contact | 206.09 m |
| First wheel sink speed | 0.446 m/s |
| Maximum wheel sink speed during touchdown | 1.446 m/s |
| Time at full stop | 37.967 s |
| Distance past threshold at full stop | 396.76 m |

These are simulated results for a fictional airframe. The model still uses windless local dynamics, constant gravity and vertical suspension reactions. Earth's rotation enters the map transformation. Planet-scale navigation, weather, collisions with scenery objects and detailed tire behavior on steep slopes are outside this model.
