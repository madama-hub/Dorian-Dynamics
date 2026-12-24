# 0.34 · Fly a reusable first stage

**For 0.40** see [landing contact and rebound](CONTACT40.md). First touch now leads to a settling interval. For 0.36 see [the earlier flight times and controls](PHYSICS36.md) and [rigid booster dynamics](BOOSTER36.md). The controls below still work. The planar model, two-body forecast and original measurements describe 0.34.

## Try a landing on macOS

From the repository root, open a practice approach.

```sh
open -n Perihelion/Perihelion.app --args --recovery
```

The shortcut flies a fresh stock mission up to T+490 s and pauses with the first stage selected. **Space** starts a guided descent at 1×. In 0.40 first touch follows about 34 seconds later and the stock stage settles after about 47 seconds. The timer at the upper left starts at separation. The history strip measures time from launch. **Tab** switches vehicles. **M** follows the same mission on the solar map.

For the whole flight, use `--flight` instead. **Return** launches. The pad's **Recovery** control or **C** reserves 5% of the first-stage tank capacity on a multistage vehicle. It is enabled for new multistage launches. Disable it for an expendable launch. With automatic staging off, press **B** to separate the spent stage when the reserve is reached. Separating early carries extra propellant down and leaves more work for the upper stage.

| Control | While following the booster |
| --- | --- |
| Tab or **Upper stage** | Switch vehicles without advancing the clock |
| G | Toggle guided descent and manual control |
| ↑ / ↓, A / D, ← / → | Pitch, yaw and roll. Steering takes manual control |
| Shift / Control or ] / [ | Increase or decrease power. Use the brackets while on the map |
| Z / X | Full power or engine cutoff |
| V | Extend or retract the four landing legs |
| / | Inspect terrain clearance, pad distance, velocity, attitude, thrust and fuel |
| + / − | Change the shared flight speed |
| Comma, Space, period | Rewind, pause or replay, return to latest |
| ⌘S / ⌘O | Save and reopen the paired flight |

For a first manual attempt, watch a guided touchdown. Rewind to just before the flare, press **Take control**, then **G**. Keep the vehicle nearly upright. Adjust throttle to arrest the sink, monitor lateral speed, and extend the legs before contact. Re-enabling guidance cannot guarantee recovery after the remaining fuel or stopping distance becomes insufficient.

## Why the stages move independently

The stock first stage has 300,000 kg of propellant. Recovery protects the last 15,000 kg, leaving 285,000 kg for powered ascent. The [stage handoff](../../simulation/ascent.cpp) removes the released mass from the upper vehicle. A separation spring applies equal and opposite impulses. A vessel of mass `m` receives a velocity increment `J/m`. The two velocities change by different amounts while the total linear momentum stays constant. The released stage is registered once, which prevents a second ballistic copy of the booster.

[Booster dynamics](../../simulation/booster.cpp) integrate the mass center in the same Earth-relative launch plane as the upper stage. The inertial map rotates both states through the launch inclination about the pad radius. Positions are metres, velocity is m/s, forces are N and time is simulated seconds. The solver advances with explicit midpoint substeps under gravity, velocity-dependent drag and thrust along the finite-rate body axis. Exhaust speed converts thrust into propellant flow. No random seed is used.

The descent controller initially turns toward retrograde. It spends part of the reserve braking through entry, then tilts to reduce lateral drift. Close to the ground it follows a speed target that shrinks with clearance. For a constant upward braking acceleration `a` and remaining distance `h`, the target speed satisfies `v² = v_touch² + 2ah`. The linear profile near contact softens the transition. During the final descent guidance deploys the legs below 400 m. A touchdown requires deployed legs, a vertical speed of at most 3 m/s, lateral speed at most 2 m/s and tilt at most 7°. These are simulator thresholds.

Pad 02 is a permanent, level apron on the equator 621.700 km east of Sage Flats. This site was placed using the downrange distance of the stock 0° flight. The surface and contact solver share the same height function. Pad radius is 12 m and the landing feet extend 4.5 m from the stage axis. The guidance controls descent rate and horizontal velocity. It has no geographic target-seeking or boostback burn. Changing the inclination or design can move the landing well outside the pad. A safe touchdown elsewhere still counts as a landing.

The booster uses a point mass and a rate-limited attitude controller. Grid fins are visual. Individual fin torques, booster slosh after separation, leg compliance, wind, lift from Earth rotation and landing on a moving ship are outside this model. The two piloted stages share a clock until the upper stage reaches orbit. The orbital hardware record carries the booster through the transition. Mission version 15 stores both bodies and the selected pilot. Legacy missions have no recoverable stage unless a new one is launched.

## One solar map

The [flight map](../../app/flight_map.mm) and [tracking station](../../app/tracking.mm) share the planet renderer, camera projection and hit testing. **M** changes the view. A launch, aircraft flight or return supplies a local vehicle state and elapsed time. The solar bodies are sampled from the parked mission epoch with the same Verlet integrator. In orbit the map reads the orbital timeline, including the fraction of a solar step. The predicted path is an instantaneous two-body estimate. It does not anticipate thrust, atmospheric drag or pilot decisions.

Drag to orbit, scroll or pinch to zoom, and right-drag or Shift-drag to pan. Double-click a planet or a vehicle to follow it. **8**, **9** and **0** select Earth, the Earth–Moon system and the Solar System in the flight map. **Tab** selects which stage receives commands. The tracking station keeps its own camera pose so leaving a flight restores the previous view. Flight map zoom and pan are transient across app restarts.

Camera distance is in metres. Zooming over Earth scales clearance above the spherical surface. This avoids crossing the globe while approaching the surface. The viewport fills the window, with a 10 m camera clearance floor. The tracking station's **Bodies** and spacecraft **Info** panels reveal secondary data on demand. Mission planning and insertion preview draw their trajectory overlays on the same planet renderer.

## Reproduce the measurements

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target PerihelionApp booster_tests recovery_tests tracking_tests
ctest --test-dir Perihelion/build -R '^(booster|recovery|continuous_tracking)$' --output-on-failure
mkdir -p Perihelion/build/034-shots
(cd Perihelion/build/034-shots && ../recovery_tests pictures)
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
```

[The integrated mission](../../app/tests/recovery.mm) checks vehicle switching, independent manual throttle, the practice shortcut, saving and reopening a descent, rewind through insertion and the stock touchdown. On the Mac the stock stages separated at T+142.5 s. The booster landed at T+514.195 s, 1.79 m from pad center, at −1.109 m/s vertical and 0.000195 m/s lateral with 2,642 kg left. The upper stage reached a 242.48 km orbit at T+815.625 s. The pad result measures this calibrated trajectory only.

[The solver experiment](../../simulation/tests/booster.cpp) uses an independent 350 m terrain shelf. Separation momentum residual was 1.49 × 10⁻⁸ kg·m/s. For a 300 s circular vacuum coast the position error decreased from 0.499 mm at 32 Hz to 0.125 mm at 64 Hz, consistent with a second-order integrator. This comparison checks the translation method. Powered landing accuracy requires independent aerodynamic and engine data.
