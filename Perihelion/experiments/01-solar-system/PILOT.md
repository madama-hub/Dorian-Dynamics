# Fly the vehicle · Perihelion 0.32

[Mac controls](../../app/README.md) · [Code tour](../../../STRUCTURE.md) · [Checkpoints](../../app/TIMELINE.md) · [Flight lab](DYNAMICS.md)

## Turn around

Open **Perihelion.app**, press **A**, then press **Return** twice. Start with the stock airplane, flaps up, wheel motors off. Leave guidance on for the first 60 seconds of flight. Alternatively, open `Turn-practice.perihelion` and press **Space**. Use **1×** for the timings below.

1. Hold **→** or **E** for about 1.5 s, then release. You should see roughly 44° of bank. The chart button shows the bank angle.
2. Watch the heading above the ball move from east toward west. Let the airplane turn for about 24 s. The horizontal component of lift bends the path. With the stick centered, SAS holds the tilt and lets the heading change.
3. At about 268° on the ball, hold **←** or **Q** for roughly 1.5 s to level out. Allow the motion to settle. Use **G** to return to guidance.

The automated 120 Hz run used 23.75 s between the two roll commands. After a further 4 s the heading was 269.82°, bank −0.83° and height 202.14 m. The ground track turned through 180.06°. Heading measures the nose direction. Track measures the velocity direction. A pilot can point the nose sideways while inertia carries the aircraft forward. The runway model constrains sideways motion and has no reverse gear.

## Fly through vertical

Start from the same climb. Press **Z** for full power and hold **↑** or **S** to raise the nose. In `Ready-for-loop.perihelion` full throttle is already set. Resume with **Space**. The ground half of the navball moves above the sky as the plane goes inverted. Keep pulling through the top. Release when level again. **↓** or **W** pushes the nose down. A full loop took 18.68 s of held input in the automated run. Airspeed and fuel load matter.

The plane has three translational and three rotational degrees of freedom in free flight. Body axes point forward, up and right. The local world axes point east, up and south. Pitch, roll and yaw inputs act about body axes. The aerodynamic and inertial responses can couple even when the controls are independent. In direct mode **T** disables stabilization and the keys command surface deflection.

[The solver](../../simulation/aircraft.cpp) sums forces, applies moments about the instantaneous mass center and advances the orientation quaternion. For a force at displacement **r**, the moment is **r** × **F**. In body coordinates, a rigid vehicle with a wheel momentum vector **h** obeys

$$
I\dot{\boldsymbol\omega}
=\boldsymbol\tau_{\rm external}-\dot{\mathbf h}
-\boldsymbol\omega\times (I\boldsymbol\omega+\mathbf h).
$$

Inertia is held fixed over each short interval. Propellant leaving a tank carries its local spin. The attitude is advanced by a small rotation and normalized. A heading becomes undefined at vertical, so the ball displays a dash there. [The instrument](../../app/cockpit.mm) projects the local horizon, angular grid and velocity into the pilot's frame. The green circle indicates motion ahead. A crossed amber circle indicates the opposite direction when moving backwards relative to the nose. Moving the camera leaves the ball unchanged.

## Change the fuel load

Click **Fuel** or press **U** on the runway. Select a tank and change its load in 10% steps. Pump left or right to transfer fuel between the two internal wing tanks, including during flight. Each transfer moves up to 10% of one tank capacity, bounded by the supply and the free space. Pumping is instantaneous. At full capacity there is no space to receive fuel. Try reducing the right wing by 10% first.

The aircraft draws from external pods before the wing pair. Emptying the stock right tank moves the lateral mass center 0.284 m to the left. On the rocket the same panel shows the automatic feed. Active core tanks empty from the forward end, radial tanks share the stage fill fraction and later stages keep their fuel. The model puts liquid against the aft end of each shell. It omits slosh and arbitrary crossfeed. The main gauge shows the active stage fraction. The chart shows total main fuel.

A four-stage rocket has three bending interfaces. Each has two small bending angles and two rates. Moving one interface moves every upper stage, producing inertial coupling between joints. [Ascent](../../simulation/ascent.cpp) advances the coupled system by implicit midpoint at 64 Hz. A single remaining joint uses a constant-load oscillator solution. In the four-stage test the three simultaneous moments after a half-second command were 3.64, 2.25 and 0.54 MN·m. The illustrative joint limit and small-angle model are suitable for comparing designs. A real failure prediction would need material, attachment and test data.

## Use RCS in orbit

Launch the default rocket with **O** then **Return** at the space center. Leave guidance on for insertion. **− / +** adjust time compression. The stock run reached 327.496 km at T+1068.75 s. Reduce the speed to 1×. Alternatively, open `Orbit-RCS.perihelion` and press **Space**. That save already has RCS armed.

| Action | Keys |
| --- | --- |
| Pitch up / down | ↑ / ↓ or S / W |
| Roll left / right | ← / → or Q / E |
| Yaw left / right | A / D |
| Toggle wheel motors or RCS | Y or R |
| Translate forward / back | H / N with RCS armed |
| Translate left / right | J / L with RCS armed |
| Translate down / up | I / K with RCS armed |
| Inspect fuel and body rate | / or chart button |
| Live trajectory and back | M |
| Keep the orbit or keep it and plan a maneuver | Return or B |

Try switching **R** off and holding roll with **Y** enabled. A reaction wheel takes angular momentum from the bus. At its storage limit it can no longer accelerate in that direction. Reversing the command unloads it. Turn on **R** for external torque. A thruster pair can push in the same direction for translation, or in opposite directions to make a couple.

The installed KSP text settings informed the W/S, A/D, Q/E and translation keys. Numerical references were the inline stabilizer's 15 kN·m rating and the 1 kN thruster block's 240 s vacuum and 100 s sea-level specific impulses. The C++ model, mass properties, storage limits and flight controllers belong to Perihelion. KSP's global lift and drag multipliers depend on its own area and coefficient conventions. Applying them to this simulator's SI forces would change the calibration. The app has no KSP dependency.

[Actuators](../../simulation/actuators.hpp) cap a rocket wheel at 15 kN·m and 30 kN·m·s per axis. The optional aircraft wheels use one tenth of those values. No electrical system is simulated. A rocket starts with 120 kg of RCS propellant included in its payload budget. Each axis uses a nominal 2 kN pair. A pure torque spends fuel even when the net translational force vanishes. The mass used is total absolute jet impulse divided by `9.80665 × Isp`. Lever arms and nozzle grouping are idealized.

The launcher runs translation at 8 Hz and attitude at 64 Hz. Orbital control runs four rotational updates per 125 ms and records each nonzero translational impulse at its own fractional timestamp within the 28.125 s gravity step. The epoch is JD 2451545.0 TDB. The orbit is Earth-relative in ICRF axes. The upper stage carries its current attitude, wheel momentum, propellant and rates into orbit. An extreme-spin guard caps orbital rates at 4 rad/s. Insertion and planned burns are still impulsive. The separate return exercise and a probe placed directly on the map do not have a piloted rocket's hardware.

**Replay limit.** RCS pulses and planned maneuvers share a 4,096-event budget. At the limit the app pauses on a rejected pulse and restores the propellant. Map rewind reconstructs orbital motion and impulses. The pilot and fuel resume from the last accepted hardware state. Use **⌘S** for exact vehicle checkpoints before experimenting. Older orbital assemblies with no pilot record assume full remaining tanks and a local prograde attitude.

## Reproduce the checks

From the repository root with the [Mac environment](README.md#run-on-this-mac) prepared, run

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build -R '^(actuators|aircraft_motion|stack|orbit_impulse|orbit_control|lab|articulation|resume_write|resume_reopen)$' --output-on-failure
mkdir -p Perihelion/build/flight32
(cd Perihelion/build/flight32 && ../lab_tests)
cmake --build Perihelion/build --target flight_film
(cd Perihelion/build/flight32 && ../flight_film Pilot.mp4 --pilot)
```

The last command needs an unused output name. The 15 s movie uses the live physics at 2× and renders 24 frames per second. The tests and examples are deterministic with no random input.

| Independent check | Measured result |
| --- | --- |
| Four-second torque-free revolution | Maximum body-axis error 1.2 × 10⁻¹⁵ |
| Eight-second asymmetric tumble, 120 Hz | Relative inertial angular momentum drift 1.65 × 10⁻⁶ |
| Same test with isolated 240 and 480 Hz builds | Drift 4.13 × 10⁻⁷ and 1.03 × 10⁻⁷ |
| 100 s vacuum translation compared with `ve ln(m0 / mf)` at 4, 8 and 16 Hz | Velocity errors 8.60 × 10⁻⁷, 2.15 × 10⁻⁷ and 5.38 × 10⁻⁸ m/s |
| Timed impulse and 16.875 s coast versus 64 subdivisions | Position difference 5.60 × 10⁻⁷ m |

Halving the step reduced the two integration errors by about a factor of four. The banked turn is more sensitive. With identical command times at 120, 240 and 480 Hz, final track changes were 180.06°, 180.64° and 180.92°. Those are numerical comparisons for a fictional vehicle. They do not measure agreement with real flight data.
