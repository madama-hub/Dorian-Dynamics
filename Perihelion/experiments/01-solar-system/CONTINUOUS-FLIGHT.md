# From the launchpad to orbit in one view

Perihelion 0.25 · Experiment 01 · [Controls](../../app/README.md) · [Code tour](../../../STRUCTURE.md) · [Orbital mechanics](SPACECRAFT.md)

## Fly it first

From the repository root on macOS, launch the installed app on the pad.

```sh
open -n Perihelion/Perihelion.app --args --flight
```

1. **Return** launches the two-stage reference vehicle from Sage Flats. Stay with automatic guidance and automatic staging for the first flight. Watch the tower disappear below the engines. Drag in the scene to orbit, scroll or pinch to zoom, Shift-drag to raise or lower the camera, **C** to recenter and **H** for an unobstructed view.
2. **F** accelerates time, **S** slows it and **Space** pauses. The default 4× speed takes just under four minutes to reach orbit. Stay at 4× around T+150 s to see the booster drop, then try 32× for the coast.
3. At insertion the camera continues following the upper stage. The orbital altitude readout now includes perigee and apogee. Equal values indicate a circular orbit at that instant. Accelerate time to watch sunrise and sunset.
4. **D** previews deorbit from the current state. **Return** fires the impulse, separates the capsule visually and starts guided descent. The simulation reduces time acceleration during entry and landing. The parachute deploys when both height and speed permit. **Return** at touchdown finishes the mission and retires the flight.
5. For a transfer instead, **M** or **Return** in orbit commits the flight and opens the orbital map. **B** commits and opens the maneuver planner. **Z** in the spacecraft map resumes the external view. Before accepting a launch, **Esc** in orbit discards the new flight. **Esc** during descent cancels descent first. Keeping a new launch or finishing a return replaces the previous spacecraft and later timeline history.

**W** opens the assembly editor. Alternatively, start with `--builder`. **O** on the map goes directly to the configured rocket. **V** opens the separate 90 m landing-range exercise. **U** on a selected planet or the Moon inspects its surface. Only Earth hosts flight missions.

## 0.16 · Build a rocket

Select a stage in the right column or press **1–4**. Stage 1 fires first. Choose an engine, a tank and their quantities on the left. Add, remove or move whole stages on the right. Payload changes by 500 kg. The editor allows one through four stages and one through five identical engines and tanks of each type per stage. The catalogue in [rocket.hpp](../../simulation/rocket.hpp) is fictional.

For the default vehicle, three Ridge engines provide 6 MN. Loaded mass is 422,000 kg. The editor estimates pad thrust-to-weight as $T/(m g_0)=1.45$ with $g_0=9.81$ m/s². Ratios at or below one block rollout. Increasing tank count increases both usable propellant and empty mass. Increasing engine count raises thrust and the rate at which fuel leaves.

The rocket equation applies to each powered interval separately. Each denominator retains that stage's dry mass until separation. Using tonnes in these ratios gives

$$
\Delta v_\mathrm{ideal}=3000\ln(422/122)+3550\ln(92/12)
=10{,}953.88\ \mathrm{m/s}.
$$

Gravity, drag and steering consume part of this budget. Guidance follows a fixed schedule. A positive liftoff margin and high ideal Δv still allow an unsuccessful mission.

Try **A** in the editor for manual staging. **Return** rolls out, a second **Return** launches. **J** separates in flight. At burnout the vehicle coasts until separation. An early separation discards unused fuel and the spent dry mass. The retained stack inherits position and velocity. The short animation of the discarded stage is illustrative.

## 0.17–0.22 · What the camera sees

| Version | Implemented behavior | Source |
| --- | --- | --- |
| 0.17 | AppKit presents frames from native Metal on macOS. A software rasterizer can draw the same meshes. Camera-relative metres, near clipping and inverse depth preserve small parts at high altitude. | [gpu.mm](../../app/gpu.mm), [raster.cpp](../../app/raster.cpp) |
| 0.18 | The terrain and orbital map use the same body-fixed geography. The site stays at +X. Local axes at the pad are east +Y, up +X and south −Z. | [landscape.mm](../../app/landscape.mm), [spheres.cpp](../../app/spheres.cpp) |
| 0.19 | Six cube faces project onto the sphere. A quadtree refines nearby patches, stitches adjacent edges, caches surface samples and limits work beyond the horizon. Earth oceans are solid at zero elevation. Other bodies have separate radii. | [world.cpp](../../app/world.cpp) |
| 0.20 | The Sun direction comes from the solar catalogue state. A small optical-depth table, horizon shading, shadow projection and night fill model the appearance of daylight. | [lighting.cpp](../../app/lighting.cpp), [gpuShaders.hpp](../../app/gpuShaders.hpp) |
| 0.21 | Procedural rocket parts match the selected stack. The port uses a simplified version at distance. | [models.cpp](../../app/models.cpp) |
| 0.22 | Exhaust follows the active nozzles, ground dust reacts to power, and the entry glow uses heat flux. | [effects.cpp](../../app/effects.cpp) |

The surfaces are synthetic. Mountains, clouds, coastlines and craters are for orientation. The gas giants show illustrative cloud decks. No water dynamics, imported game artwork or surveyed elevation data are involved. The optical model is artistic. A future cross-platform renderer could replace the native Metal backend behind the mesh interface.

## 0.23–0.24 · What the rocket feels

The [stationary atmosphere](../../simulation/atmosphere.hpp) uses one density profile for ground flight, ascent and entry. With height $h$ in metres above the reference sphere,

$$
\rho=1.225\exp(-\max(h,0)/7800),\qquad q=\tfrac12\rho v^2,
\qquad \mathbf a_D=-\frac{\rho C_D A}{2m}|\mathbf v|\mathbf v.
$$

The heat flux proxy is $1.8\times10^{-4}\sqrt{\rho/R_n}\,v^3$ in W/m² with nose radius 1 m during ascent or 1.5 m for the capsule. The trapezoidal integral gives exposure in J/m². A measured temperature or a material failure prediction would need a separate thermal model.

During [powered flight](../../simulation/ascent.cpp), translation uses midpoint steps of 0.125 s. Eight shorter attitude steps per translation step integrate angular velocity in principal axes and rotate a unit quaternion. The governing equation is

$$
I\dot{\boldsymbol\omega}=\boldsymbol\tau-\boldsymbol\omega\times (I\boldsymbol\omega).
$$

The thrust vector follows that orientation. Each attached stack is approximated by a uniform cylinder with changing mass. The controller applies bounded torques. **A** switches between automatic and manual guidance in flight. **↑/↓** change throttle, **←/→** command pitch, **Q/E** yaw and **Z/X** roll. A control input engages manual guidance. **Delete** aborts. At the pad **Q/E** set the launch plane instead. Manual flight retains assisted stabilization and insertion. Control jets have no separate fuel budget.

## 0.25 · The handoff

The mission starts at the most recent whole solar step of the selected epoch. The local Earth model holds the surface fixed in inertial axes. Guidance targets 200–500 km and permits a final impulse up to 500 m/s if propellant allows. Rotating both position and velocity around +X chooses the nominal launch plane. The achieved state sets the orbit.

The local and solar clocks meet every 225 translation steps, or 28.125 s. The app branches a temporary [solar timeline](../../simulation/solar.cpp), advances the massive bodies to insertion and keeps the remaining fraction of the display frame. The orbit uses Earth's gravity plus the other nine bodies' differential accelerations. Fractional views sample the current orbit. A deorbit command uses precisely that displayed state.

[Entry](../../simulation/entry.cpp) uses RK4 at 1/16 s, a synthetic ballistic coefficient, an opening canopy and contact against the same terrain height function used for rendering. The final step brackets ground contact. Orbital coast and entry use simpler attitude models than powered flight. Operational limitations include ideal impulsive maneuvering after insertion, no wind or Earth spin, no tower collision or structural damage and no targeting of a particular recovery site.

## Render a continuous film locally

The optional Mac exporter drives the same display and simulation through a smooth camera path. It retimes the mission clock for a 29-second silent flight from pad to sunlit coast. It writes 696 frames at 24 fps and 1280 × 800. Use a fresh filename for each render. It refuses to overwrite an existing movie.

```sh
source Perihelion/.venv/bin/activate
cmake --build Perihelion/build --target flight_film --parallel
Perihelion/build/flight_film "$PWD/Perihelion/build/Launch-preview.mp4"
```

## Repeat the short checks

After [environment setup](README.md#run-on-this-mac), run from Dorian Dynamics.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target PerihelionApp render_tests spacecraft_tests
Perihelion/build/spacecraft_tests launch
ctest --test-dir Perihelion/build -R '^(continuous_flight|flight_controls)$' -V
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
```

On the development Mac, the reference rocket reached **284.263 km** at **7,734.88 m/s** after **956.25 s**. In the uninterrupted run the capsule touched down on terrain at **1,428.15 m** with a speed of **7.84 m/s**. A separate polar launch, two-burn transfer and return ended at **7.33 m/s**. Landing speed depends on elevation and the time of the deorbit burn.

The free symmetric top's angular velocity error after one second fell from 6.51 × 10⁻⁴ to 1.63 × 10⁻⁴ and 4.07 × 10⁻⁵ rad/s as steps shrank from 1/16 to 1/32 and 1/64 s. The roughly fourfold reduction is consistent with second-order integration. This isolates rotational integration. Independent validation of a complete ascent and reentry is still open.

At 1280 × 800, the first 32-frame moving ascent sample after two warmup frames gave median/p95 times of 17.87/18.82 ms on Metal and 19.35/23.88 ms with `PERIHELION_CPU=1`. This offscreen test includes drawing and readback. It does not measure sustained window refresh. New launch designs and active local scenes live in memory. The existing orbital snapshot format stores the accepted orbital state and burns. A reopened orbital snapshot uses a generic spacecraft for 3D viewing.
