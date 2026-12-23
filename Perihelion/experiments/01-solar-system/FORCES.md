# Why does one more engine turn the plane? · Perihelion 0.29

The flight measurements below describe 0.29. [The 0.30 comparison](CONTROLS.md#repeat-the-checks) includes finite actuator travel and the new load limits.

From the repository root, run `open -n Perihelion/Perihelion.app`. Press **A** for the aircraft hangar or **W** for the rocket hangar. The vehicles and aerodynamic coefficients are fictional. All distances in the physics model are in metres.

## Try it in the hangar

1. Press **P** and choose **Top view** on an airplane. Select **Single** and drag a **Jet pod** onto the right side, forward of the wing. Move the part until the red marks disappear.
2. Follow the green dashed thrust line. The amber target is the center of mass. Thrust on the right pushes that side forward, so the nose should turn left. The footer shows the perpendicular offset and the size of the turning moment at rated thrust.
3. Switch to **Mirror**. The lateral offset vanishes. Check **Side view** too. A vertical offset can still pitch the aircraft. **C** toggles the markers. **F** compares full and empty tanks without changing the saved design. In a rocket **S** cycles the firing stage. The selected stage drains, earlier stages contribute nothing and later stages remain full. The full model stays visible so you can keep editing it.
4. Save the design with **⌘S**. Press **Return** to finish placement, again to roll out and again to start. Watch heading, runway offset and signed moments in flight. **M** opens the live trajectory. Reopen a flight with **⌘O** and continue with **Space**.

**Try a collision.** Put a mirrored pair on the aircraft centerline, or place two boosters at the same station and angle. Red crosses mark intersections and red handles identify the affected copies. In a label like `Jet pod 1.2` the first number is the group and the second is the copy. **Review** steps through the affected groups. Move a handle, adjust angle or offset, change symmetry, or delete the selected group. You can save the draft throughout. Clear all overlaps before rollout. A clear design can still be unstable.

## What the three markers measure

The mass center follows the remaining fuel. The thrust center weights the engines by their rated force, since all the active nozzles are parallel and throttle together.

$$
\mathbf c_m = \frac{\sum_i m_i\mathbf r_i}{\sum_i m_i},
\qquad \mathbf c_T = \frac{\sum_i T_i\mathbf r_i}{\sum_i T_i}.
$$

With all vectors expressed in the same body frame, an applied force contributes

$$
\boldsymbol{\tau}_i=(\mathbf r_i-\mathbf c_m)\times\mathbf F_i.
$$

Moving along the thrust line leaves this cross product unchanged. Its magnitude is thrust times perpendicular distance. The hangar reports the magnitude at rated thrust even in the empty preview, which describes the instant just before cutoff. Airborne instruments use the actual thrust and aerodynamic loads before controller corrections. Rockets show each moment's magnitude. Aircraft show signed roll, yaw and pitch.

**Example.** A 450 kN booster 4.37 m from the rocket axis shifts both centers. With a 20,000 kg booster, 442,000 kg total mass and 6.45 MN total thrust, the offset between the two centers is $4.37(450000/6450000 - 20000/442000) = 0.10715$ m. The resulting moment is about 691 kN·m. Using the full 4.37 m as the lever arm for the booster alone would miss the contribution of the main engines about the shifted mass center.

The violet diamond is a **lift reference**. Each lifting surface contributes a point at its average quarter chord. Aircraft panels are weighted by their effective vertical lifting area, including the squared cosine of the mounting angle. Rockets use the fin areas and have no lift marker without fins. The diamond helps compare layouts. Actual aerodynamic force depends on air density, velocity, orientation and stall. It vanishes in still air at rest. The diamond alone cannot establish stability.

## How the flight evolves

- [Rocket geometry and loads](../../simulation/rocket.cpp) use +X along the nose, +Y east and +Z north at launch. These components correspond to mesh `(y, x, −z)`. The active stack uses cylinders and lumped masses, a full symmetric inertia tensor and a common fill fraction for active-stage tanks. Each surface sees the translational flow plus $\boldsymbol\omega\times(\mathbf r_i-\mathbf c_m)$. The simple fin law opposes motion normal to the fin.
- [Ascent](../../simulation/ascent.cpp) uses midpoint translation at 8 Hz and eight rotational substeps per step. With attachments, the rotational solve uses $I\dot{\boldsymbol\omega}=\sum\boldsymbol\tau-\boldsymbol\omega\times(I\boldsymbol\omega)$, holding the inertia at midpoint fill for that step. The controller has bounded torque. Above 4 rad/s the mounted model stops at the last resolved step. A half-radian sweep per translation step already implies about 1% error for the impulse of a uniformly rotating thrust vector sampled at its midpoint. This is a solver limit. The unmodified stack retains the original cylindrical approximation.
- [Aircraft](../../simulation/aircraft.cpp) use +X forward, +Y up, +Z right at launch. At 120 Hz the solver updates thrust, drag and wing forces at their own positions, then advances translation and rotation with an approximate diagonal inertia and rate damping. Positive roll lowers the right wing, positive yaw turns right and positive pitch raises the nose. Heading can differ from the direction of travel. Wheels constrain roll and yaw during the takeoff run. The controller uses stock trim, partial automatic pitch correction and finite control authority. Pitch is limited to ±80° to avoid the Euler angle singularity.
- [Clearance](../../app/clearance.cpp) first rejects pairs with disjoint bounding boxes. The Gilbert–Johnson–Keerthi algorithm tests the remaining convex envelopes in vehicle coordinates. A 0.1% inset lets skins touch. Intakes count as solid, while connecting struts, the central skin and intentional stock joints are excluded. This can miss slight penetration or flag a fit inside a concavity. Aircraft also check exposed wings, pods, tanks and tail surfaces against flat ground at each flight step. A strike ends the flight. There is no deformation, breakup, debris contact, aerodynamic shielding, fuel slosh or measured wind-tunnel data.

## Repeat the measurements

Run these commands from Dorian Dynamics after [building](../../README.md#build-and-test-on-this-mac).

```sh
source Perihelion/.venv/bin/activate
cd Perihelion
ctest --test-dir build -R '^(rocket_forces|aircraft_forces|part_clearance|aircraft_dynamics|space_center)$' -V
python3 experiments/01-solar-system/analysis/force_steps.py
```

The [hangar check](../../app/tests/center.mm) writes `Right-jet.periplane`, `Mirrored-jets.periplane`, `Single-booster.perirocket`, `Forward-wings.periplane`, `tandem.periplane` and `Right-jet-24s.perihelion` in the test working directory. Load the files with **⌘O**. Each trial starts at local flight time zero with automatic guidance and no wind or random inputs.

| Guided test | Measured result |
| --- | --- |
| [One right jet](../../simulation/tests/aircraft_forces.cpp) at 78% of fuselage length, 0° angle and 2.1 m extension | 24 s after launch the nose had turned 13.45° left. The aircraft was 111.28 m left of center and 110.93 m high. |
| Same mount with mirrored jets | At 24 s the heading change and lateral motion were zero. Height was 121.40 m. Adding a jet also changes mass and thrust. |
| Extra wing pair 9.38 m from tail, then the same pair 0.88 m from tail | The forward layout struck its tail at 7.82 s with 34.3° pitch. The aft layout reached 92.78 m at 20 s with 7.28° pitch. |
| [Single booster](../../simulation/tests/rocket_forces.cpp) and mirrored pair | The single moment agreed with the calculation above within $1.2\times10^{-10}$ N·m. The pair left $8.1\times10^{-11}$ N·m. |
| [Part separation](../../app/tests/clearance.cpp) | All 696 sampled booster pairs outside the ambiguous band agreed with circle bounds. All 729 unmodified catalogue aircraft passed clearance. |

[Step refinement](analysis/force_steps.py) rebuilds the two local integrators in a temporary directory, holding the physical duration fixed. The aircraft runs the single right jet. The rocket runs the single booster at 4.37 m. The two z coordinates use different frames.

| Aircraft rate | Aircraft z at 24 s | Rocket translation rate | Rocket inertial z at 10 s |
| --- | ---: | --- | ---: |
| 120 Hz | −111.281894 m | 8 Hz | 0.384936 m |
| 240 Hz | −111.164254 m | 16 Hz | 0.384642 m |
| 480 Hz | −111.196807 m | 32 Hz | 0.384490 m |

Successive absolute changes fell from 11.76 cm to 3.26 cm for the aircraft and from 0.294 mm to 0.151 mm for the rocket. The aircraft difference changes sign. These checks measure numerical sensitivity in the chosen cases. The accuracy of the simplified aerodynamic coefficients against real vehicles remains unknown.
