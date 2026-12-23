# From the launchpad to a new orbit and back

[App controls](../../app/README.md) · [Initial spacecraft model](SPACECRAFT.md) · [Where the code lives](../../../STRUCTURE.md)

This walkthrough records the earlier 0.11–0.15 measurements. Start with [continuous 3D flight](CONTINUOUS-FLIGHT.md) for the current vehicle controls and results. Try them in this order. The results below come from one short connected exercise on this Mac with the synthetic vehicles. They describe the simulation. No real launch vehicle telemetry was used.

## 1. Fly the landing range · 0.12

From a Solar System view press **V**, then **Return**. The first challenge is a short flight between two concrete pads at Sage Flats. This fictional site has uneven terrain between level pads. The same height function drives the drawing and foot contact.

- **A** toggles automatic guidance. **↑ / ↓** change throttle by 3 percentage points. **← / →** change tilt by 2°. The arrows give you manual control. **X** cuts power.
- **Space** pauses. **S / F** change speed. **R** resets. **Esc** returns to the parked Solar System.
- Aim within 8 m of the second pad, 90 m east. Arrive with vertical speed at most 3 m/s, lateral speed at most 2 m/s and tilt within 7° of upright.

The [hop vehicle](../../simulation/ground.cpp) starts at 18,000 kg including 6,000 kg of propellant. At full power it produces 380 kN. For upright hover in still air, thrust balances weight. Throttle is $mg/T_{\max}$, approximately **46.5%** at ignition. As fuel leaves at $\dot m=-T/v_e$, holding the same throttle gives increasing acceleration. The effective exhaust speed is 2,860 m/s. Tilting diverts some thrust horizontally.

Local $x$ points east, $y$ up. The integrator uses a 1/120 s midpoint step, constant $g=9.81$ m/s² and quadratic drag with $C_D A=4$ m² and an exponential atmosphere of scale height 8,500 m. The guidance law tracks velocity targets and limits climb speed by the distance left to brake. Our first approach to 120 m overshot by 24.2 m. The revised approach reached **120.425 m**, landed at $x=90$ m after **27.9 s** and recorded **−0.784 m/s** vertical velocity.

The hop and orbital missions use different vehicles. The range now uses a 3D chase view with instantaneous tilt and bank controls. Tower collisions, rotational dynamics, wind and structural stresses are outside the model.

## 2. Launch to orbit · 0.13

Press **O** at the range or in the Solar System. Press **Return** to launch, **F** to accelerate and **Space** to pause. At **Orbit achieved**, the 3D coast starts automatically. Press **Return** to accept the result and open the map for this exercise. Acceptance replaces the previous spacecraft and any future history. **Esc** before acceptance leaves the solar run alone.

[The ascent model](../../simulation/ascent.cpp) starts from rest on the $+x$ axis of a nonrotating spherical Earth. It pitches toward $+y$. The initial vehicle has 380 t propellant and 42 t dry mass including payload. The booster separates after 150 simulated seconds. The upper stage builds horizontal speed, cuts off and coasts. The model uses inverse-square Earth gravity, finite thrust, decreasing mass and drag in a still exponential atmosphere with scale height 7,800 m. Its midpoint step is 0.125 s.

Watch the pressure and acceleration separately. Dynamic pressure $q=\rho v^2/2$ can fall while speed rises because density drops with altitude. The load indicator measures nongravitational acceleration. An ideal coasting vehicle can register nearly zero load while gravity keeps curving its path.

The last circularization is an instantaneous correction near apogee. It removes remaining radial velocity and sets the transverse speed to $\sqrt{\mu_E/r}$. Propellant use follows $m_{\rm used}=m(1-e^{-|\Delta v|/v_e})$. The nominal result was a **172.7 m/s** correction using about **915 kg**. The vehicle reached **284.271 km** and **7,734.87 m/s** after **956.25 s**.

Exactly 225 ascent steps fit into each 28.125 s solar step. The accepted example advanced the planets by 34 steps. The [handoff](../../simulation/solar.cpp) transfers the full Earth-relative position and velocity in meters and m/s into the ten-source gravitational model. Rewind in that model can cross insertion. The earlier ascent itself is a separate exercise.

## 3. Change the trajectory · 0.11

You can also skip ascent. Press **C**, choose a starting orbit and press **Return**. With the spacecraft in view, press **B**. The clock holds while the [planner](../../app/maneuver.mm) works on a copy of the current whole step.

| Input | Effect |
| --- | --- |
| ← / → | Move ignition by one solar step, up to 24 h ahead |
| ↑ / ↓ | Adjust the transverse component by 1 m/s |
| 1 / 2 / 3 | Preset +100 m/s transverse, −50 m/s transverse, or +300 m/s normal |
| Sliders and + / − | Adjust delay, transverse, radial and normal components |
| Drag, scroll, R | Rotate, zoom, fit both paths |
| Return | Coast to ignition, apply the impulse and pause |
| Escape | Cancel and return to the original view |

The dashed cyan curve is the current two-body ellipse. Mint shows the approach to the burn. The diamond marks ignition. Amber shows the new integrated trajectory for up to one estimated orbit or 24 h, ending earlier at sampled surface contact. The arrow shows the projected direction of the impulse. Its screen length is fixed.

The [solver](../../simulation/flight.cpp) constructs three unit vectors at the chosen instant. Radial points away from Earth, normal follows $\mathbf r\times\mathbf v$, and transverse is normal crossed with radial. **Prograde** in this interface denotes that forward transverse direction. On an ellipse the spacecraft may also have radial speed. Each component is limited to ±3,000 m/s.

At ignition position stays continuous and $\mathbf v^+=\mathbf v^-+\Delta\mathbf v$. The specific energy changes by

$$
\Delta\epsilon=\mathbf v^-\cdot\Delta\mathbf v+\tfrac12|\Delta\mathbf v|^2.
$$

A forward impulse in a circular orbit increases energy. The burn point becomes the new low point and the opposite side rises. The panel estimates the two-body extrema from the new energy and angular momentum. The path itself uses all ten gravitational sources. An impact or escape warning is a consequence you can choose to explore. Orbital impulses are ideal and have no fuel budget.

## 4. Finish the transfer · 0.15

From the accepted ascent, press **B**, **1**, **→** once and **Return**. Press **B** again and select **Apogee (A)**. The preview now shows the second burn. Press **Return**, then **Space** to watch the new orbit.

The first 100 m/s burn gave a predicted **284.271 × 640.302 km** orbit. The second burn came **2,812.5 s** later and used **98.7074 m/s**. Its two-body prediction was circular at **640.3 km**. The combined maneuver cost was **198.7074 m/s**.

For a descending transfer, try **2** then circularize at **Perigee (P)**. The search detects a change in sign of the radial velocity over the next 24 hours and chooses the sample closer to zero. It removes the remaining radial velocity and adjusts tangential speed at that radius. The burn time is quantized to the solar grid. An already circular orbit may have no useful correction. Ordinary orbital motion can still perturb the new circle.

Multiple burns can be executed in sequence. Rewinding replays each saved Cartesian impulse at its original step. Committing a new plan while rewound replaces events after the planning step. Save the original first if you need both branches.

## 5. Bring the capsule back · 0.14

From flight view press **D**. The return needs a bound orbit at a current altitude between 180 and 2,000 km where a retrograde impulse can reach the target. Press **Return** to deorbit. Let the clock slow automatically near the ground. **Esc** restores the pre-return orbit. After touchdown **Finish** retires the spacecraft and advances the planets to the first whole step at or after contact.

The [return exercise](../../simulation/entry.cpp) uses the current spacecraft state and planner impulse calculation. It cancels radial motion and lowers the vacuum perigee to 20 km. For a transfer with apogee $r_a$ and perigee $r_p$, the desired departure speed is $\sqrt{\mu_E(2/r_a-2/(r_a+r_p))}$. Drag changes that ideal trajectory as air density rises.

Earth gravity and quadratic drag advance the capsule in 3D with RK4 at 1/16 s. The atmosphere is stationary with scale height 7,200 m. The synthetic ballistic coefficient $m/(C_D A)$ changes from 300 to 3.2 kg/m² over 25 s as the parachute opens below 2.5 km at 150 m/s or less. The simulation marks a parachute landing at 10 m/s or less as successful. The two-burn exercise reached **7.156 m/s** after **2,789.21 s** with peak drag load **8.24 g**.

In 0.15 the capsule landed on a spherical surface. There is no landing-site targeting, terrain, heating, lift, wind, Earth rotation or crew safety model in this phase. Version 0.25 replaces the old side views with 3D scenes and adds terrain contact, shared air density and an illustrative heat flux. The local exercises do not share fuel or atmospheric states across phases.

## Repeat the short check

From the repository root with the [existing environment](README.md#run-on-this-mac), run

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target PerihelionApp render_tests
ctest --test-dir Perihelion/build -R '^flight_controls$' -V
open -n Perihelion/build/Perihelion.app --args --launch-site
```

[The connected exercise](../../app/tests/render.mm) covers guided flight, handoff, the two impulses, in-memory rewind across a burn and recovery. No snapshot round trips, full regression suite, numerical convergence study or independent validation of these new flight phases were run in this pass.
