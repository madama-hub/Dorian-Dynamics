# Perihelion 0.40 · What happens after a foot touches the ground?

## Fly a landing

From the repository root on macOS, run `open -n Perihelion/Perihelion.app --args --recovery`. **Space** releases the pause at T+490 s. Keep guidance on for a reference descent. Rotate the view close to ground level and watch the four pistons as the engines shut down. **Comma** rewinds. Switch guidance off with **G** to try changing the descent before contact.

The [booster](../../simulation/booster.cpp) records **first contact** when a foot reaches terrain. The engines shut down then. The leg forces continue to move and turn the vehicle until it settles, exceeds the suspension travel or strikes its body on the ground. During this interval the pilot cannot retract the legs or restart thrust. A low approach speed at the mass center alone cannot guarantee a landing.

The numerical test uses a 350 m shelf instead of the app's terrain. On that shelf, first contact occurred 523.625 s after launch with vertical speed −1.102 m/s and horizontal speed 0.0446 m/s at the foot. The booster settled at 525.887 s, 0.542 m short of the target. For the app's terrain, use the integrated flight check in [recovery.mm](../../app/tests/recovery.mm). The ground under a foot depends on its location.

## Four loads, one rigid body

The [flight model](BOOSTER36.md) uses a rotating Earth frame with the pad on +X and the launch plane rotated around that radius. The dry test booster has mass 30,000 kg and its center is 14 m above the base along body +X. Each deployed foot starts 1.5 m below the base, 4.5 m from the axis, at 45° to the transverse axes. Each drop starts at zero elapsed time on the equator. Quantities are in SI. No random seed, frame rate or calendar date affects the drops.

For each foot, let **r** point from the mass center to the contact point. In a common frame the foot velocity is

$$
\mathbf v_f=\mathbf v_{cm}+\boldsymbol\omega\times\mathbf r.
$$

A roll rate of 0.75 rad/s therefore gives 3.375 m/s tangential speed even when the center falls vertically. Friction acts on that motion. Each reaction contributes both force **F** and torque **r** × **F**. In the spinning drop the four contacts remove the roll and the vehicle settles.

The simulator samples terrain under the four uncompressed foot locations. Two adjacent edges define a local slope at each corner of this patch. The [spring and damper law](../../simulation/contact.hpp) uses overlap $x$ along the ground normal **n** and velocity relative to the stationary ground.

$$
F_n=\max(0,kx-c\,\mathbf v_f\cdot\mathbf n) \quad (x\ge0).
$$

A foot off the ground carries no load. Normal stiffness is 800 kN/m per foot and damping is 55 kN·s/m. The sign of the damping term means a descending foot increases the reaction. A rising foot unloads. The axial stroke is the normal overlap divided by the alignment of the body axis with the normal, with a lower bound of 0.1 on that alignment. At 0.72 m stroke the leg bottoms out and the vehicle crashes.

The ground retains a small elastic displacement under each loaded pad. Accumulated tangential motion loads a 240 kN/m spring with 34 kN·s/m damping. Both the elastic load and total tangential reaction are capped at $0.72F_n$. The spring forgets its displacement when the pad lifts off. This approximates static adhesion and sliding, including the moment from a skid. The values describe an assumed landing system. No measured landing-leg test underlies these constants.

The free flight uses midpoint steps no longer than 1/32 s. Interpolate the first crossing inside the flight step, refund the unused part of the engine burn and spend the remaining time on contact. After touch, integrate translation, body rates and orientation with midpoint steps no longer than 1/256 s. Contacts may unload and reengage. At least three loaded legs, speed below 0.01 m/s and body rate below 0.001 rad/s must persist for 0.25 s before settling. The save record includes shear memory, foot loads, compression, time since first touch via the stored timestamps, peak stroke, thermal fin state and the settling timer. Older completed recoveries retain their historical result.

## Check the spring law independently

On level ground a vertical drop shares the load across four feet. Freeze effective gravity $g$ at the initial position. While all feet carry load,

$$
m\ddot{x}+4c\dot{x}+4kx=mg.
$$

Set $x_e=mg/(4k)$, $b=2c/m$ and $w=\sqrt{4k/m-b^2}$. The closed form is

$$
x(t)=x_e+e^{-bt}\left[(x_0-x_e)\cos(wt)+
\frac{v_0+b(x_0-x_e)}{w}\sin(wt)\right].
$$

[The check](../../simulation/tests/contact.cpp) starts 0.1 mm below the plane of a fully extended leg, corrects the initial overlap for Earth's curvature and uses a downward speed of 1.5 m/s. Compare center displacement at 0.125 s. The full model keeps rotating gravity and individual ground samples.

| Step | Absolute compression difference |
| ---: | ---: |
| 1/256 s | 1.593 µm |
| 1/512 s | 0.513 µm |
| 1/1024 s | 0.143 µm |

For this short loaded interval the difference decreases on refinement. The analytic approximation omits local changes in gravity. The regression guard requires a coarse error below 1 mm and each refinement to leave less than 35% of the preceding error. These guards say nothing about the real stroke of a particular rocket.

Other tests exercise transitions where the linear solution no longer applies.

| Initial condition | Observed outcome |
| --- | --- |
| 1.5 m above flat ground, at rest | First touch at 0.554 s and −5.415 m/s. Peak stroke 0.387 m. Upward speed reached 1.928 m/s and all feet unloaded. Settled at 2.512 s with 0.0915 m compression at the first foot. |
| 8 m above flat ground | Leg travel exceeded. |
| 0.8 m above ramp center, 2% grade | Settled at −1.232° tilt. |
| Same start on 10% grade | Overturned and struck terrain at 6.813 s. |
| 2 cm above flat ground, initial lateral speed 1.5 m/s | Skid and rotation, settling 0.100 m from the release line. |

Saving during the bounce and during the skid and reopening produced byte-identical final booster records for the two tested continuations.

## Detached pieces striking each other

[Debris](../../simulation/debris.cpp) uses capsule proxies within the finite cylinder shapes. The closest points on two center segments determine the normal. Body points at one common contact location receive opposite impulses, including angular impulses. For an approaching contact with relative normal speed $v_n<0$, the normal impulse is

$$
J_n=\frac{-(1+e)v_n}{W_1+W_2},\qquad
W_i=\frac{1}{m_i}+(\mathbf r_i\times\mathbf n)^T I_i^{-1}(\mathbf r_i\times\mathbf n).
$$

The assumed coefficient of restitution is 0.18. A second impulse opposes the remaining slip, capped at $0.35J_n$. Grounded fragments act as fixed obstacles. Near pairs are checked more often, aiming for at most a quarter of the smaller proxy radius of travel per substep, capped at 256 substeps per outer tick.

[The impact check](../../simulation/tests/debris.cpp) compares unequal masses with the one-dimensional restitution solution. In an offset strike the linear momentum residual was $2.84\times10^{-14}$ kg·m/s, the angular residual was zero to reported precision, and kinetic energy fell by 3,590.53 J. A 200 m/s relative approach across a single 0.125 s launcher step also resolved the collision.

The proxies round off cylinder ends. This discrete scheme can miss a grazing encounter or an extreme speed beyond the substep cap. The terrain response of loose fragments remains perfectly inelastic. These pairwise collisions cover detached pieces in the same debris field. The controlled vehicle, other orbital craft and scenery meshes remain outside that solver. The booster uses a compliant footprint on a static height field, without flexible or destructible soil. Distributed contact patches and a deformable crash model remain future work.

## Reproduce the numerical tests

From the repository root on the configured Mac run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4 --target contact_tests booster_tests debris_tests
ctest --test-dir build -R '^(contact|booster|debris)$' -V
```
