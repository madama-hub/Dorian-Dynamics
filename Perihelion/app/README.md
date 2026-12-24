# Perihelion 0.45 · From orbital mechanics to a Mac window

[Fly the runway at Sage Flats](../experiments/01-solar-system/RUNWAY45.md) · [Flight keys](../experiments/01-solar-system/KEYS45.md) · [Structural response](../experiments/01-solar-system/STRUCTURE45.md)

Press **Esc** to freeze the current view. **Esc** again restores the previous clock state. **Resume** also starts a loaded paused flight. Use the arrow keys and **Return** to navigate. **Space Center** and **Quit Perihelion** ask for confirmation. Use **Action groups** to select a set and key, then select any combination of actions. These bindings stay on this Mac across launches. Number keys run groups during flight.

[Follow the rotating launch site](../experiments/01-solar-system/MAPS44.md) with **Sage Flats** in Tracking Station or the flight map. [Landscape](landscape.mm) projects the orbital camera onto the same terrain used for launch. The building controls in Tracking Station use that projection for picking.

[Run the outpost](../experiments/01-solar-system/OUTPOST44.md) with `open -n Perihelion/Perihelion.app --args --outpost` from the repository root. Mission Control lets you inspect individual ships, remove an outer module, balance supplies or top up one ship. [Fleet](fleet.mm) hands control between pilots. [Station operations](station.mm) rebuild the rigid assembly and preserve its orbit at each handoff.

[Spaceport](spaceport.mm) projects Sage Flats into the window and picks a building with the same camera used for drawing. Drag to orbit, Shift-drag to pan, scroll to zoom and press **R** to reset. [Tracking](tracking.mm) transfers the settled orbital camera between views. [Map models](map_models.mm) draw the same vehicles in both. See the [map comparison](../experiments/01-solar-system/MAPS44.md).

[Modular stations](../experiments/01-solar-system/ASSEMBLY43.md) use the same port geometry for guidance, cockpit rendering and the Mission Control preview. Use **Option+[** and **Option+]** to select a free port, **O** to start a transfer and **Resume** to close the final gap. After capture, choose **Install** to leave that payload permanently or **O** to separate. Crew vehicles can visit. The chart icon shows the station mass properties during approach and combined properties after capture.

[Mission Control](../experiments/01-solar-system/FLEET42.md) opens with **J** at Sage Flats and **Shift+J** in orbit. Use **↑/↓** and **Return** to select a pilot, then **Resume** to fly. The panel and hangar pause the shared clock. A handoff keeps the orbital trajectory and begins a new pilot history. [Measure 1× motion](../experiments/01-solar-system/PERFORMANCE42.md#live-window-check) with the self-closing `--profile-1x` command.

[Two-launch station guide](../experiments/01-solar-system/STATION41.md). In the hangar **S** selects Station. In orbit **O** deploys that first payload. On the next flight **O** starts rendezvous with the persistent target. From the repository root `open -n Perihelion/Perihelion.app --args --rendezvous` opens the transfer map after both launches. **Resume** restarts the clock, **M** switches cameras, and the simulator pauses for final approach.

[Docking controls and reference flight](../experiments/01-solar-system/FLIGHT40.md). In a crew orbit without a deployed station **O** introduces a nearby practice module and starts approach. **Option+F** switches pilots while separate. **O** releases the joined vehicles. **Option+U** shows electrical supply, feed controls on ascent and a service link while docked. Click **End encounter** once separate to continue to the maneuver planner or reentry. The live **M** map works throughout.

[Follow a launch from the rotating ground to orbit](../experiments/01-solar-system/PHYSICS36.md). On the pad the selected angle controls the launch plane. Earth’s spin changes the resulting inclination. During ascent **F3** shows the hottest attached part in kelvin and the critical part’s fraction of its allowable load. **M** previews a gravity-only coast using the same orbital solver as playback.

[How Metal draws the flight](../experiments/01-solar-system/GRAPHICS.md). The graphics guide explains the local camera, sun shadows, volumetric clouds, material finishes, terrain reuse, frame profiling and offscreen movie export.

[Stage recovery, camera navigation and common controls](../experiments/01-solar-system/RECOVERY.md). Press **Option+C** on the launchpad to change the reserve and **Tab** after separation to take the booster. **Option+G** controls guidance and **G** toggles the legs. Double-click a planet on the live **M** map to follow it. **Bodies** and **Info** expose the station's secondary data.

[Development build and flight guide](../experiments/01-solar-system/REWIND.md). Open the clock for flight history. **Option+comma** rewinds. **Replay** plays the selection. **Option+period** returns to the latest record. **Take control** starts a branch, as does steering in the past. In an aircraft use **G** for retractable gear, **A/D** to steer and hold **B** to brake. Inspect the selected tank with **Option+U**.

[Project structure](../../STRUCTURE.md) · [Physics walkthrough](../experiments/01-solar-system/WALKTHROUGH.md) · [Scientific benchmark](../experiments/01-solar-system/BENCHMARK.md)

Open **Documents → Dorian Dynamics → Perihelion → Perihelion.app**. Click the tall rocket building, the low aircraft hangar or the tracking dishes. The same choices appear along the bottom.

## Dynamic stability and SAS

Press **D** in the Flight lab. Drag the time plot to compare the assisted and fixed-control responses. [Try the experiments and replay a joint failure](../experiments/01-solar-system/DYNAMICS.md).

[Flight controls on Mac](../experiments/01-solar-system/KEYS45.md) covers every vehicle binding. **F3** opens flight data. Click **Fuel** or press **Option+U** to inspect tanks. **Tab** switches between the active stages.

| Aircraft and launched rockets | Control |
| --- | --- |
| Pitch down / up, roll left / right, yaw left / right | **W / S**, **Q / E**, **A / D** |
| Throttle up / down | Hold **Shift / Control**. **Z** full, **X** cut |
| Guidance / SAS | **Option+G** / **T**. Hold **F** to invert SAS briefly |
| Reaction wheels | **Y** |
| Rocket RCS | **R** arms. Use **H / N** forward / back, **I / K** down / up, **J / L** left / right |
| Pause and time rate | **Esc** opens the menu. **, / .** lower and raise warp. Slash resets to 1× |
| Camera | Arrows orbit. Backtick resets. **F2** hides instruments. Right-drag raises or lowers the camera |

## Flight lab and controls

Press **T** inside either hangar. Drag the sliders and the pitch curve. **V** switches to a close-up. **S** selects a rocket stage. **R** resets the conditions. **T** returns to the editor. [Read the curve and replay a fin failure](../experiments/01-solar-system/CONTROLS.md). The gauge names the member closest to its limit. At 100% in flight the aircraft stops at the failure. Rocket sections separate and follow independent trajectories.

On aircraft **Option+F** cycles flaps. On a rocket **Option+V** toggles gimbal lock. A locked gimbal travels back to center at its usual rate.

## Balance and clearance

Press **C** in either hangar to toggle the markers. **R** fits the camera. Inside **P** placement, use **F** for empty or full tanks and **S** to cycle rocket stages. Watch the projected thrust line and read its distance from the mass center in the footer. The violet diamond marks the reference for lift on the wings or fins. Red marks identify overlaps. **Review** selects affected groups. You can save a draft with overlaps and correct it before rollout.

[Compare a right-side jet with a mirrored pair](../experiments/01-solar-system/FORCES.md). The model computes roll, pitch and yaw moments about the current mass center. The hangar lab shows detailed surface and nozzle motion.

## Space center and aircraft

| At Sage Flats | Try this |
| --- | --- |
| **W** | Rocket hangar. Select Crew, Survey or Cargo above the vehicle, then configure the stack. |
| **A** | Aircraft hangar. Choose a fuselage, wing, jet, landing gear, tank and tail. **⌘S** saves a `.periplane` design. |
| **M** | Tracking station. Explore the planets or follow a spacecraft. **Esc → Space Center** brings you home. |
| Aircraft hangar | **Return** rolls out. Drag to rotate and scroll to zoom. **Back** cancels the draft. |
| Runway | **Space** starts the roll. **L** at 13–14 s requests a landing on the same strip. Choose **Final approach** in the hangar to start 1,250 m before the threshold. |
| Airborne | Take over by steering. Release to hold bank and pitch with SAS on. **Option+G** restores guidance. The ellipsis menu includes Restart. |
| During a flight | **M** switches between the live Earth map and the vehicle. Use backtick to fit the camera. **Esc** pauses in place. Save before exiting the flight itself. |

[First flight and the physics of the parts](../experiments/01-solar-system/SPACE-CENTER.md)

## Place parts in either hangar

Press **P**. Drag from the tray or choose a part, preview it and click to mount. **X** cycles symmetry. Drag a handle to move a group. Blue handles slide the original aircraft assemblies. Switch between side and top views, try the inspector arrows, toggle snap with **G** and toggle mass, thrust and lift markers with **C**. Use **Delete** to remove a group and **⌘Z** to undo. **Return** finishes placement. [Complete controls, assumptions and checks](../experiments/01-solar-system/WORKSHOP.md)

## Viewing the 0.26 graphics update

Start from the project root with `open -n Perihelion/Perihelion.app --args --flight`. Press **Return** to launch, **F2** to toggle the instruments and **+** to accelerate. The [render checks](../experiments/01-solar-system/GRAPHICS.md) also create `Low-Earth-orbit.perihelion`. Open that sample with **⌘O** to inspect the clouds at the saved altitude without flying the ascent. Choose **Resume** to continue.

## Saving a rocket or flight

| In the app | What happens |
| --- | --- |
| **W** then **⌘S** | Save the current stack as a `.perirocket` design, including drafts with too little thrust to launch. |
| **⌘S** on the pad, in flight or at touchdown | Choose a named `.perihelion` checkpoint. The file panel suspends the clock. |
| **⌘O** or open from Finder | A rocket opens in the builder. **Back** returns to the parked mission. Rolling out a new rocket replaces the current launch. Opening a flight replaces the solar session. |
| **File → Resume Last Flight** | Return to the most recently saved or opened flight, including the recovery copy from normal quit or window close. **Resume** continues a paused flight. **Return** launches from a ready pad. |

Keep a named copy before replacing a flight. Recovery has one slot and runs on a normal exit from an active flight. Save designs, ready pads and finished flights explicitly. Close maneuver or placement previews and the surface explorer before using file controls. The app does not recover from a crash or force quit. [See the restart check](TIMELINE.md#saving-rockets-and-resuming-flights-in-026).

## Launch, maneuver and return

| Where | Try this |
| --- | --- |
| Solar System | **W** builds a rocket. **U** visits the selected planet or Moon. **V** opens the hop range, **O** opens orbital launch, **C** opens spacecraft placement or tracking. |
| Assembly | **1–4** select the stage. Pick engines and tanks, adjust counts and payload, and move stages up or down. **A** switches staging mode. **Return** rolls out. |
| 3D scenes | Drag to orbit. Scroll or pinch to zoom. Right-drag to lift. Backtick recenters. |
| Hop range | **Return** launches. **Option+G** toggles guidance. **Shift / Control** change throttle, **W/S** tilt, **Q/E** bank and **X** cuts power. |
| Launch pad | **Q/E** change the orbital plane by 5°. Click Hangar to edit. **Return** launches. |
| Ascent | **Space** separates, **Option+G** switches guidance, **Delete** aborts. |
| 3D orbital coast | **P** previews deorbit. **M** toggles the live flight map. **Return** keeps the flight. **Option+B** keeps it and opens the planner. |
| Orbital map | **M** or **Z** resumes external flight when the spacecraft is in orbit. **J** rewinds on the map. |
| Spacecraft | **B** opens the maneuver planner. **D** opens return. **N** replaces the orbit. |
| Planner | **1 / 2 / 3** raise, lower or tilt. **← →** move ignition. **↑ ↓** change transverse speed. **A / P** plan circularization at apogee or perigee. **Return** commits and pauses. |
| Return | **Return** starts deorbit. At touchdown **Return** retires the spacecraft. The back button restores the pre-return orbit. |

[Continuous flight](../experiments/01-solar-system/CONTINUOUS-FLIGHT.md) covers assembly, telemetry, controls and terrain. [The flight lesson](../experiments/01-solar-system/FLIGHT.md) explains the two burns and the simplified vehicle models. Save on the orbital map before a new mission or a change to earlier history. The solar timeline retains rewind and branching. Local exercises resume from the chosen instant.

## Fly the first spacecraft

Press **C** in the Solar System to open the preview, or to return to an existing probe. The game freezes the clock during preview. **N** always opens the editor from a Solar System view. [Try the two orbit experiments](../experiments/01-solar-system/SPACECRAFT.md).

| Action | Control |
| --- | --- |
| Preview a low, polar or high orbit | 1 / 2 / 3 while editing |
| Set altitude from 200 to 36,000 km | Top slider, ↑ / ↓ or + / − for 10 km steps |
| Set inclination from 0° to 180° | Lower slider, ← / → or + / − for 1° steps |
| Place or replace a spacecraft at the current complete step | Return in preview |
| Cancel and restore the old camera | Click Cancel in preview |
| Pause at placement | Return in flight or To insertion |
| Follow Earth and the Moon while the probe coasts | Click Earth–Moon, then press C to return |
| Discard the probe and keep the planetary timeline | Remove probe |

**Placement replaces any previous probe and clears later history.** Use ⌘S before editing to preserve the previous flight. The new flight starts at 168.75 simulated seconds per second. With a flight present, the slowest rate is 84.375×. Use J to rewind past insertion. The panel switches to Pending, shows planned values and draws the guide without the spacecraft. The probe returns at the original step. Use ⌘O to reopen a saved flight paused.

The local map shows the orbit and Earth at a shared scale. The illustrative satellite is enlarged. A dashed segment indicates that Earth blocks the line of sight. The period is the current two-body estimate. [How flight checkpoints work](TIMELINE.md#spacecraft-snapshots-in-010)

## Explore the moving Solar System

From the center press **M**. Single-click a body on the map or in the list to select it. Double-click to follow it. The first Earth close-up frames the Moon’s orbit. Double-click Earth again for a closer look. Double-click the Moon itself to track it. **Scroll** or pinch to zoom out from there into the Solar System. The entire tracking station uses one camera and timeline. The Earth–Moon, Inner and Full buttons are framing presets. Small markers are enlarged.

Select **Earth–Moon**, then press **E** to inspect the Moon's velocity relative to Earth. Press **H** to see its motion relative to the Sun. Press **G** to bring back the list. [Earth–Moon dynamics](../experiments/01-solar-system/LUNAR.md)

| Action | Solar System control |
| --- | --- |
| Save or reopen a snapshot | ⌘S / ⌘O, the File menu or the wide toolbar |
| Face the Sun from the Earth–Moon system | L |
| Align the camera with the Moon behind Earth | K |
| Pause or resume forward motion | Esc → Resume |
| Rewind or pause rewind | J |
| Faster or slower | F / S or ] / [ or the + / − buttons beside the rate |
| Seek in recorded history | Drag the timeline, or click Start / Latest |
| Step backward or forward | , / . |
| Clear the solar timeline and restart at noon on 1 January 2000 | Return |
| Select | Click a marker or list entry, or use 1–9 |
| Frame Earth and select Moon, fit inner planets or full system | Click Earth–Moon / I / 0 |
| Open or close live position and velocity | G |
| Set vector origin to the Solar System barycenter, Sun or Earth (in Moon view) | B / H / E |
| Toggle orbital guides and past arcs | T |
| Rotate, zoom, pan or reset the camera | Drag, scroll, Shift-drag or R |
| Return to the space center | Esc → Space Center |

The clock starts at 2 simulated days per wall second. Switching views preserves time and rate. Return restarts at 2 d/s in Moon view or 8 d/s in Inner and Full. Without a flight, rates range from 0.125 to 512 d/s. The timeline spans the period from the epoch to the furthest time reached. Its handle stays at the right edge while history grows. [Solar snapshots](TIMELINE.md#solar-system-snapshots-in-09) preserve the full recorded interval. Use ⌘S before quitting. After reopening, press **J** to rewind, drag the timeline to any earlier time or choose **Latest**. Opening a flight replaces the current flight.

For a slow crossing, pause, press **K**, slow to 0.125 d/s with **S**, then resume. The Moon starts exactly behind Earth. The camera holds this orientation as the orbit evolves. Earth fades only when the projected disks overlap and the Moon is farther from the camera. The label follows the Moon and a line connects it to the marker. Click the label to select it. Press **L** to follow the Sun’s direction, or click **Earth–Moon** for the usual tilted view.

## Historical gravity exercises

The following controls document earlier builds and retained test fixtures. The spaceflight app no longer exposes the synthetic editor or loads its snapshots. Those exercises are reserved for future missions.

## Add a body

1. Save with ⌘S if you want to keep the current timeline. Press **B** or choose **Add body**. The simulation waits at its last completed step.
2. Drag the five sliders or use up/down to select a row and left/right to adjust it. Mass is measured in secondary masses. Distance and speed refer to the current center of mass. Azimuth chooses the starting direction in XY and tilt rotates the tangent out of the plane. The preview map reports speeds relative to the **new** center of mass.
3. **Add & run** or Return starts at time zero with all the bodies. Click Cancel to leave. Repeat up to nine bodies. Solid paths show the elapsed part of the current window. Dashed paths forecast the rest. If a body escapes the view, press **R**.
4. Press **G**. White arrows show the projected direction of acceleration. Click a body to see the individual contributions and net magnitude in mm/s². Use **0** for the center of mass. The [worked example](../experiments/01-solar-system/MUTUAL-GRAVITY.md) explains the vector sum and the numerical tests.
5. The app pauses if an encounter becomes too fast for the fixed step. Rewind with **J**, restart with Return, or use **E** to create a fresh binary.

## Change the orbit

Choose **Edit orbit** or **New binary** in the top left or press `E`. The original simulation waits while the preview shows the new starting state at periapsis. The dashed circle stays in the original XY plane. The colored curves show the numerical prediction and the arrows show forward motion.

| Action in the editor | Control |
| --- | --- |
| Change eccentricity by 0.01 between 0 and 0.80 | Top slider, minus / plus, left / right arrows |
| Change inclination by 1° between 0° and 180° | Lower slider, minus / plus, down / up arrows |
| Choose a preset | Circle or 0.50 / 30° |
| Inspect the plane | Drag to rotate, scroll to zoom, R to reset the preview camera |
| Replace the current history and play from periapsis at 1× | Start orbit or Return |
| Leave the original time, speed and camera intact | Cancel or E |

Use ⌘S **before editing** to preserve your current timeline. After starting, ⌘S stores the new orbital settings. Return in the main view restarts the selected orbit. For an experiment, set inclination to 90°, then 180°. See the [inclined ellipse guide](../experiments/01-solar-system/ELLIPSE.md) to predict what should change.

## Try the timeline

1. **Press F twice.** At 4× one time window takes eight seconds. For a binary that is one nominal orbit. Watch the step number increase. Press S to slow down.
2. **Press J.** The time and the step number now decrease. Click the timeline to hold a frame. Drag the white handle to any point between **Start** and **Latest**. Click either label to jump there. The timeline covers the history reached so far, so its handle stays at the right edge while you simulate new time.
3. **Press comma and then period.** Each moves to an adjacent whole integration step. The clock reports days and time since the synthetic epoch.
4. **Save a snapshot** with ⌘S. Choose a filename and a folder you want to keep. Press Return to restart. Open the saved `.perihelion` file with ⌘O. It reopens paused at the saved instant with the earlier history, speed and camera. Choose Play to continue forward.

**Start** retains your recorded future. **Return** clears the current session’s in-memory history and starts over at 1×. Opening a file replaces the current run. Save first to keep it. The [timeline walkthrough](TIMELINE.md) explains the file format and replay tests.

## Explore the camera

1. **Click the timeline.** Freeze the bodies. Drag vertically until you are looking along the orbital plane. The two circles collapse into apparent line segments. Drag back toward a pole and they become circles again. Gravity has stayed the same.
2. **Press 2.** Zoom toward the blue body. Choose Play to follow it while time passes. Its path now looks very different because the camera is moving. The speed beside the body is still measured in the original inertial frame.
3. **Press R.** Return to the opening view. Choose the minus sign beside the playback rate. One orbit now takes 64 seconds. Use the magnifier on the right to change the distance without changing playback.
4. **Press H.** The interface disappears. Press H again to restore it. Use the question mark in the lower right to see the shortcuts.

| Action | Input |
| --- | --- |
| Orbit the camera | Drag the background or use arrow keys |
| Move the point of interest | Shift-drag or right-drag |
| Zoom | Pinch, scroll, use the right-side magnifiers or press `+` / `−` |
| Roll around the viewing direction | Two-finger rotation gesture |
| Add another mass / configure a binary | `B` / `E` |
| Show gravity arrows and focused acceleration details | `G` |
| Follow a body | Click a sphere or press `1` through `9` |
| Center on the barycenter and keep the angle | `0` |
| Reset distance, pan, angle and focus | `R` |
| Pause either direction or start forward | Esc → Resume |
| Rewind or pause rewind | `J` or the double left arrow |
| Seek and pause | Drag the timeline, click Start / Latest or use Home / End |
| Step to the preceding whole step | `,` or the previous-step control |
| Advance to the next whole solver step and pause | `.` or the step button |
| Slow down or speed up | `S` / `F` or bottom minus / plus, from 0.25× through 128×. `[` / `]` also work on layouts with those characters. |
| Save / open a simulation snapshot | ⌘S / ⌘O or the Save / Open buttons |
| Restart the simulation at normal playback | Return or the circular arrow |
| Toggle orbit guides or labels | `T` or `L` |
| Toggle all interface elements | `H` |
| Controls | `?` or `/` |
| Quit | Command-Q |

## 1. Four different times

The numbers below describe the default circle. The [ellipse settings](../experiments/01-solar-system/ELLIPSE.md) keep the period fixed and increase the step count for eccentric orbits. The C++ solver advances the two point masses from [`circle.hpp`](../experiments/01-solar-system/circle.hpp) with the same [Velocity Verlet step](../engine/src/binary.cpp) as 0.1. Its inputs are SI values. Camera motion supplies no forces.

| Quantity | Meaning |
| --- | --- |
| $T=200000\pi$ s | One physical revolution, about 7.2722 days |
| $h=T/4000=157.0796326795$ s | One integration step, fixed throughout the run |
| $32/4000=0.008$ s | Wall time per step at the default playback rate |
| Frame interval | Time between display updates, which can vary |

At normal playback, 1 wall second requests 125 steps. A 60 Hz timer usually requests 2 or 3 steps per callback. The unused fraction carries over. If a frame arrives after 40 ms, five steps are due. Advancing once using $5h$ would change the truncation error and spoil the accuracy comparison.

**Read** `Playback::advance` in [scene.cpp](scene.cpp). An integer playhead measures time in quarter-nanoseconds of 1× playback. At 1× it adds four units per wall nanosecond. Each step occupies 32 million units. Integer arithmetic avoids frame-by-frame rounding of fractional steps. Speed and direction control how fast this playhead moves. `OrbitView::updateClock` in [main.mm](main.mm) skips fully obscured or minimized intervals and ignores gaps over two seconds to avoid replaying hours of sleep.

Between solver steps, `Playback::positions` displays the fraction $\alpha$ of the straight line between the current positions and one step ahead. A disposable copy computes that next step.

$$
\mathbf r_{\mathrm{display}}=(1-\alpha)\mathbf r_k+\alpha\mathbf r_{k+1}.
$$

That straight chord is slightly inside the curve. For radius $r=80{,}000$ km the expected midpoint gap is approximately $r(1-\cos(\pi/4000))=24.67$ m. The first midpoint differed from a separate half-step integration by **24.674 m**. This compares two approximations. The interpolated position is never used for force evaluation, conservation tests or the CSV export.

## 2. An orbiting camera in three dimensions

The default orbit lies in the inertial $xy$ plane. Point-mass gravity cannot create out-of-plane motion from these initial conditions. A viewpoint above or below the plane produces the changing perspective.

`Camera::view` in [scene.cpp](scene.cpp) chooses the center of mass, a body or a panned offset as the target $\mathbf t$ in meters. The mass-weighted center is $0.8\mathbf r_1+0.2\mathbf r_2$ for this example. The forward unit vector $\hat{\mathbf f}$ points from the camera to the target. For azimuth $a$ and elevation $e$ in radians,

$$
\hat{\mathbf f}=(-\sin a\cos e,\ \cos a\cos e,\ -\sin e),\qquad
\mathbf c=\mathbf t-D\hat{\mathbf f}.
$$

Here $\mathbf c$ is the camera position in meters and $D$ is the viewing distance. The right and up vectors are built from the same angles, then rotated for roll. Constructing the basis this way keeps both poles usable.

To project a body at $\mathbf p$, subtract the camera in double precision, $\mathbf v=\mathbf p-\mathbf c$. Resolve that difference onto the right, up and forward axes. Similar triangles give

$$
d=\mathbf v\cdot\hat{\mathbf f},\quad
x=x_0+f\frac{\mathbf v\cdot\hat{\mathbf r}}d,\qquad
y=y_0+f\frac{\mathbf v\cdot\hat{\mathbf u}}d.
$$

$d$ is depth in meters and $f$ is focal length in Mac screen points. A point behind the camera has $d\le0$ and must not be drawn. For $f=1320$ points and a lateral offset of 10,000 km, the projected offset is 132 points at a depth of 100,000 km and 66 at 200,000 km. The automated test confirms both values.

Dragging changes azimuth and elevation by 0.006 radians per point. Zoom multiplies $D$ by an exponential, so opposite increments undo each other away from the bounds. Panning moves the target by approximately $D/f$ meters per screen point. The scale bar is calibrated at the focus plane. Different depths have different scales.

## 3. From projected centers to shaded spheres

[`globe` and `shade`](spheres.cpp) treat the bodies as enlarged display spheres. The physics model assigns no surface radii. The display starts from visual radii of 6,400 km and 4,100 km, with minimum and maximum on-screen sizes for legibility. The colors, bands, stars, atmospheric rim and camera-relative lighting are illustrative. No physical atmosphere, rotation or surface model is simulated.

For each pixel near a projected body, `View::ray` supplies a unit direction $\mathbf d$. Let $\mathbf w$ point from the camera to the center of the sphere. The ray passes the center at perpendicular distance $b=\lVert(\mathbf w\cdot\mathbf d)\mathbf d-\mathbf w\rVert$. A positive forward projection and $b<r$ give a hit. For example, at $b=0.6r$, the half chord length is $\sqrt{r^2-b^2}=0.8r$. The normal at the near intersection controls the shading. Evaluating a fixed three-dimensional noise field at that normal keeps the cloud pattern attached to the body while you move around it.

[`Display::draw`](display.mm) paints the sky, guide lines, center mark, depth-ordered spheres, labels and controls. `Playback::predictOrbit` calculates 801 guide points for circles and 1,025 for ellipses from an independent simulation copy at the start of each nominal period. Brighter segments indicate the direction of motion near each body. They are a visual emphasis on the computed curve. The guide shows a forecast. It is drawn behind the spheres. Overlays can simplify depth relationships when the camera is nearly edge-on.

## 4. What was verified

- The [solar map](atlas.mm) shares its clock with the headless solar tests. The map test exercises all nine selection rows, inner markers, camera, coordinate origins, disabled editing and session restoration. It writes `solar.png`, `outer.png`, `solar-compact.png`, `solar-rewind.png` and `solar-vectors.png`.

- The [0.5 tests](../experiments/01-solar-system/MUTUAL-GRAVITY.md) cover selection through body nine, insertion slider limits, cancel, restart, a coincident position, close-encounter stopping, loading a nine-body run and replaying through multiple checkpoints. The installed app was exercised with keyboard controls for additions, focus, speed, rewind and centering.

- The [0.4 benchmark](../experiments/01-solar-system/ELLIPSE.md) checks an independent Kepler solution. The editor test covers slider bounds, small adjustments, cancel, presets, starting a run and retaining settings on restart. The other replay checks include 0.3 compatibility and a retrograde ellipse.

- [`scene_tests.cpp`](tests/scene_tests.cpp) supplied 24, 60 and 120 Hz callback schedules for 32 seconds. Every run reached step 4,000 with both position and velocity vectors exactly matching the headless C++ run. This checks scheduling independence. It does not measure screen refresh performance.
- The same tests checked focus at both poles, projection at two depths, translation by trillions of meters, panning, pause, speed changes, the first display midpoint and a single step.
- [`render.mm`](tests/render.mm) renders binary and many-body views using the same display code and checks the controls and simulation state. CTest writes `binary.png`, `rewind.png`, `follow.png`, `edge.png` and `help.png` into the build directory.
- In the running app, a drag at paused step 40 changed the azimuth from −26.4° to −95.1° and the elevation from 32.7° to 70.5°. Wheel zoom moved the camera from 255,000 km to 372,883 km and back, still on step 40. Body focus, view reset, speed changes and restart were also exercised. Pinch and trackpad rotation have handlers but were not physically tested.
- [Experiment 01](../experiments/01-solar-system/README.md) measured **516.771 m** relative closing error at 4,000 steps. The [100-orbit test](TIMELINE.md) separately measures longer-term drift and compares replay with uninterrupted integration.

## 5. Build and reopen

Use the [Mac build commands](../README.md#build-and-test-on-this-mac) from the project root. For a useful exercise, pause the app and try to predict whether the projected orbit will look larger or smaller when you double the distance. Then zoom while keeping the same orientation. The measured velocities should stay the same.
