# Placing parts and following planets · 0.28

This page records the 0.28 controls and measurements. In [0.29](FORCES.md), **C** toggles three markers, **F** previews fuel use and **S** cycles stages during rocket placement. The new flight model includes moments from asymmetric parts. Resolve overlaps before rollout.

On macOS open Perihelion from the project root.

```sh
open -n Perihelion/Perihelion.app
```

## First build · Four boosters

1. **W** opens the rocket hangar. Leave the reference core assembled. **P** opens **Place parts**.
2. Choose **4** in the symmetry row. Drag **Booster** from the tray to the lower stage. Alternatively click a part, move the cursor to preview the group, then click to attach. A mounting point above the stage boundary assigns the group to the next stage.
3. Drag a green handle to move the group. Try **Top view** to change the angle and distance from the centerline, then **Side view** to move it along the rocket. Click **Fit** to recover the standard camera.
4. Switch to one copy and inspect the orange mass marker. Switch back to four. Undo and redo change the whole group. **⌘S** stores the complete design. **Return** finishes placement, another **Return** rolls out and a third launches.
5. Press **M** during flight. The gold trajectory changes as the engine accelerates the rocket. Press **M** again to return to the vehicle.

A single booster weighs 20,000 kg fully loaded, carries 18,000 kg of propellant and produces 450 kN. The reference launcher's 422,000 kg and 6,000 kN become 502,000 kg and 7,800 kN with four boosters. First-stage propellant rises from 300,000 to 372,000 kg. These are the values checked by the [integration test](../../app/tests/center.mm). Each additional fin adds 150 kg. Each external tank adds 16,000 kg of propellant and 1,500 kg of dry mass.

All engines on one stage share its propellant pool and throttle. With different exhaust speeds, the appropriate effective exhaust speed is total thrust divided by total mass flow.

$$ v_{e,\mathrm{eff}} = \frac{\sum_i F_i}{\sum_i F_i / v_{e,i}} $$

The [rocket model](../../simulation/rocket.cpp) uses this speed for ideal delta-v. [Ascent](../../simulation/ascent.cpp) also uses it to consume fuel. Moving or removing a stage moves or removes its attachments. They separate with their parent stage. The center stack still owns the original engine clusters, tank counts and module.

## Second build · Balance a plane

Press **A** at the space center, then **P**. Use **Top view**. Slide a blue main wing handle toward the nose. The other wing moves with it. You can also move the original jets, main gear, fuel tanks and tail along the fuselage. To mount additional parts choose **Single** or **Mirror** and drag a wing panel, jet pod or fuel pod into the scene.

The extra jet supplies 6 kN per copy. A fuel pod holds 170 kg. A horizontal panel adds 6 m². As its angle around the fuselage increases, the vertical lift contribution in this simplified model scales with $\cos^2(\theta)$. The wing-to-tail distance also changes the commanded pitch rate. Try a mirrored pair of horizontal panels and compare the estimated stall speed with the original wings alone.

| While placing parts | Control |
| --- | --- |
| Choose an attachment in tray order | **1**, **2**, **3** |
| Change the selected group or next placement | **X** cycles symmetry. Rockets support 1, 2, 3, 4, 6 or 8 copies. Planes support 1 or 2. |
| Toggle 15° and 0.25 m snapping | **G** |
| Move along the vehicle | **↑ ↓** |
| Rotate around the vehicle | **← →** |
| Change radial offset up to 6 m | **[ ]** |
| Cycle through parts, including hidden ones | **Tab** or inspector arrows |
| Copy a group to a new location | **D**, then click to place |
| Remove a mounted group | **Delete** |
| Undo or redo in this placement session | **⌘Z** or **⇧⌘Z** |
| Show or hide estimated full-tank mass center | **C** |
| Orbit the view or zoom | Drag empty space or scroll |
| Cancel a pending placement | **Esc** |
| Finish placing and return to the hangar | **P** or **Return** |

### What the handles mean

[Placement](../../app/placement.mm) casts a ray from the camera through the pointer. The intersection with the body gives the axial location and angle. Beyond the silhouette, the closest point on the ray to the body axis gives the extension. The [mesh generator](../../app/attached.cpp) and editor use the same local coordinates. Rocket positions are relative to the stage, aircraft positions to the fuselage. Up to 32 attachment groups can be stored in a design.

A radial group has angles $\theta_k = \theta + 2\pi k/N$ for $k=0,\ldots,N-1$. Mirroring the plane changes the sign of the lateral coordinate. The editor estimates $\mathbf r_\mathrm{cm} = \sum m_i\mathbf r_i / \sum m_i$ with full tanks, approximate core centroids and attachment mass at each mounting point. A symmetric rocket ring should cancel its lateral contributions.

In 0.28 the marker was a design estimate. In that earlier version the rocket dynamics approximate mounted mass as rings and omit off-axis thrust moments. The aircraft flies as a point mass. Changing engine, tank or gear location moves the model and the marker without adding a full torque model. The editor permits overlaps. It warns about some extreme angles and clearances. There is no general collision or structural solver.

## Follow Earth and the Moon

From the center press **M**. Single-click a body or its row to select it. Double-click **Earth** to ease into a view of the Moon's whole orbit. Double-click Earth again for a closer look, or double-click the Moon to follow it instead. Scroll back out through the inner planets. **I**, **0** and the Earth–Moon button provide camera presets. **Space** pauses simulation time, **J** rewinds, **S/F** adjust the rate and **T** toggles the orbit guides. Dragging or scrolling takes control of the camera during a transition.

[Tracking](../../app/tracking.mm) reads the same ten positions and velocities as the [solar simulation](../../simulation/solar.cpp). The camera changes its reference point and interpolates distance logarithmically, so equal progress changes distance by comparable ratios. During a long planet-to-planet move the camera first backs out to show the separation. The view continues to follow the selected target as it moves. Animation uses elapsed display time, so you can pause physics and still explore.

Planetary distances are physical. Small disks are enlarged for picking. The orbit guides are instantaneous two-body ellipses. Their curves are visual predictions. The ten-body integration remains active. The Moon is the only natural satellite in this catalogue. The flight map and maneuver editor retain their flight-specific controls.

## Repeat the checks

After [building](../../README.md#build-and-test-on-this-mac), run from `Perihelion/`.

```sh
source .venv/bin/activate
cmake --build build --parallel --target center_tests tracking_tests
ctest --test-dir build -R '^(space_center|continuous_tracking)$' -V
```

The tests create PNGs and sample designs in the build folder. They exercise edit history, mirrored and radial geometry, stage routing, saving and reopening designs and active flights, and [following a moving body](../../app/tests/tracking.mm). The camera test checks that a paused zoom leaves the simulation clock unchanged and that the followed body projects within 0.001 screen points of the view center after settling.

To repeat the time-step study, use the [aircraft sampling procedure](SPACE-CENTER.md#reproduce-the-checks) and replace `solar::PlaneFlight f;` with the following lines before compiling the three frequencies.

```cpp
solar::Aircraft d;
using K=solar::PartKind;
d.parts={{K::wing,0,.7,0,0,2},{K::jet,0,.4,0,1.8,2},{K::pod,0,.5,0,3.8,2}};
solar::PlaneFlight f(d);
```

| Guided takeoff at 30 s | Forward distance | Height | Speed |
| ---: | ---: | ---: | ---: |
| 120 Hz | 1,656.6571 m | 171.4246 m | 74.60045 m/s |
| 240 Hz | 1,656.6480 m | 171.3962 m | 74.59999 m/s |
| 480 Hz | 1,656.6435 m | 171.3820 m | 74.59976 m/s |

Halving the step reduced the successive height differences from 2.84 cm to 1.42 cm. This is a check of integration sensitivity for one layout. Agreement with a real aircraft remains untested.
