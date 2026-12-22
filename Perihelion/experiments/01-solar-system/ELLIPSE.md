# Perihelion 0.4 · Changing the shape and tilt of an orbit

[Open and build the app](../../README.md) · [Controls](../../app/README.md) · [Circular benchmark](BENCHMARK.md) · [Test code](tests/ellipse.cpp)

## A first experiment

1. Save any run you want to keep with ⌘S. Press **E** or click **Edit orbit**. The app freezes your current run and starts a separate preview at the closest approach. Drag the background to change perspective.
2. Choose **0.50 / 30°**. The two colored curves are calculated by running gravity forward. The dashed circle is the original secondary's circular path in the reference plane. Arrows mark forward motion.
3. Adjust the sliders or click their minus and plus buttons. Left and right change eccentricity by 0.01. Down and up change inclination by 1°. The numbers in km are distances **between the two centers**. The shaded spheres are enlarged for visibility.
4. Choose **Start orbit** or press Return. This replaces the in-memory timeline and starts at 1×. **Cancel** or Escape returns to the previous time, camera and playback state. After starting, ⌘S includes your new orbital settings. Return outside the editor restarts the selected orbit.
5. Watch for 16 real seconds at 1×. Near their greatest separation the bodies move slowly. Another 16 seconds brings them close together again. Pause and rewind to inspect a second time.

## 1. What the sliders mean

The axes form a right-handed inertial system with the origin at the barycenter. The relative vector $\mathbf q=\mathbf r_2-\mathbf r_1$ describes the secondary as seen from the primary. We keep the original total gravitational parameter $\mu=10^{14}\ {\rm m^3/s^2}$ and set the relative semimajor axis $a=10^8$ m. All units in the solver are SI. Elapsed time starts at zero, with no astronomical epoch or random seed.

**Eccentricity** controls how far the focus lies from the center of the ellipse. The offset is $ae$. The nearest and farthest distances from that focus follow immediately.

$$
r_p=a(1-e), \qquad r_a=a(1+e).
$$

For $e=0.50$, these are 50,000 km and 150,000 km. For a circle, both are 100,000 km and every point is equally close. The editor uses the positive $x$ direction as the starting direction in that case.

**Inclination** measures the angle between the orbit's angular momentum and the positive $z$ axis. The editor tilts about $x$. At $0^\circ$ the motion is prograde in the reference plane. At $90^\circ$ it lies in the $xz$ plane. At $180^\circ$ it returns to the original plane with the direction reversed. Try comparing the arrows at 0° and 180° without moving the camera.

## 2. Why it speeds up near periapsis

At the two turning points the velocity is perpendicular to the separation. Conservation of specific angular momentum gives $r_p v_p=r_a v_a$. Conservation of specific energy gives $v_p^2/2-\mu/r_p=v_a^2/2-\mu/r_a$. Eliminate $v_a$ and use $r_p+r_a=2a$ to obtain

$$
v_p=\sqrt{\frac{\mu}{a}\frac{1+e}{1-e}},\qquad
v_a=\sqrt{\frac{\mu}{a}\frac{1-e}{1+e}}.
$$

These expressions have dimensions of speed. Both approach 1,000 m/s at $e=0$. The 0.50 preset has relative speeds of 1,732.05 m/s and 577.35 m/s. The bodies move in opposite directions, and their displayed speeds are one fifth and four fifths of the relative speed. Compare the labels near either end.

[`Elements::initialState`](ellipse.hpp) rotates the starting tangent through $i$ and splits the relative state about the center of mass.

$$
\mathbf q_0=(r_p,0,0),\qquad \mathbf v_0=(0,v_p\cos i,v_p\sin i).
$$

At $30^\circ$ for the preset, $\mathbf v_0=(0,1500,866.0254)$ m/s. Multiplying both vectors by $-0.2$ gives the primary state and by $0.8$ gives the secondary state. This preserves the barycenter and total momentum. The [same velocity Verlet integrator](../../engine/src/binary.cpp) then advances each body. Editing sets initial conditions. A mid-flight maneuver would be a different experiment.

Kepler's third law gives $T=2\pi\sqrt{a^3/\mu}$. Neither slider changes $a$ or $\mu$, so every setting has the same theoretical period of about 7.2722 days.

## 3. Choosing a fixed step for each run

Time near periapsis gets short as $e$ increases. A useful local scale is $r_p/v_p=\sqrt{a^3/\mu}(1-e)^{3/2}/\sqrt{1+e}$. It falls from 100,000 s for the circle to about 6,667 s at $e=0.80$. The app chooses a finer step for higher eccentricities and keeps that step fixed throughout the run.

| Eccentricity | Steps per nominal period | Physics seconds per step |
| --- | ---: | ---: |
| 0.00 | 4,000 | 157.0796 |
| 0.01–0.50 | 16,384 | 38.3495 |
| 0.51–0.65 | 32,768 | 19.1748 |
| 0.66–0.80 | 65,536 | 9.5874 |

The 0.80 ceiling keeps the closest approach at or above 20,000 km in the analytical model. More eccentric or unbound trajectories would need their own error checks. The fixed 32-second wall time per nominal orbit at 1× is shared by all settings. [Playback](../../app/scene.cpp) divides the same integer clock into a different number of steps. Rewind still restores the last nominal orbit boundary and advances forward.

## 4. Checking against Kepler

The [independent evaluator](tests/ellipse.cpp) solves $u-e\sin u=M$ by bisection. $M=2\pi t/T$ advances uniformly in time. The eccentric anomaly $u$ generally does not. Substituting $u$ into the parametric ellipse gives a position without any time stepping.

$$
\mathbf q_*(t)=a\left(\cos u-e,\ \sqrt{1-e^2}\sin u\cos i,\ \sqrt{1-e^2}\sin u\sin i\right).
$$

For the 0.50 / 30° case we compare 128 equal time intervals, including the endpoint. The largest sampled distance $\|\mathbf q-\mathbf q_*\|$ is reported. The [roadmap](../../DESIGN.md#roadmap) specified a 10,000 m limit at the **finest** resolution, order from 1.8 to 2.2, and peak relative energy error below $10^{-5}$ over 100 periods.

| Steps per period | Maximum sampled error | Order from preceding run |
| ---: | ---: | ---: |
| 4,096 | 10,544.651 m | — |
| 8,192 | 2,636.132 m | 2.000017 |
| 16,384 | 659.031 m | 2.000004 |

The coarsest trial exceeds 10 km. At the selected step the error is roughly 0.66 km. The order follows from $p=\log_2(E_N/E_{2N})$. An additional polar check at 0.65 / 90° gave 967.820 m. The 0.80 / 147° and 0.80 / 180° cases each gave about 3,523 m. These are sample cases, with no error guarantee for every combination.

| Case over 100 periods | Peak relative energy error | Signed angular error at return | Relative position error at return |
| --- | ---: | ---: | ---: |
| 0.50 / 30° | 3.997 × 10⁻⁷ | −0.001318 rad | 65.903 km |
| 0.80 / 147° | 1.319 × 10⁻⁶ | −0.017615 rad | 352.315 km |

The signed angle is measured in the original orbit plane from the initial separation toward the initial velocity, wrapped to ±π. It includes accumulated orientation and timing errors. Small energy error alone cannot establish arrival accuracy.

## Reproduce the checks

After the [Mac build](../../README.md#build-and-test-on-this-mac), run these from Dorian Dynamics.

```sh
source Perihelion/.venv/bin/activate
Perihelion/build/ellipse_tests
Perihelion/build/scene_tests elements
ctest --test-dir Perihelion/build --output-on-failure
```

The render tests write `editor.png`, `inclined.png` and `retrograde.png` into `Perihelion/build/`. The original `demo01` command still measures the circular baseline.

**Check your understanding.** With $e=0.50$, why is the relative speed three times greater at periapsis than at apoapsis? If you change only inclination, which quantities should stay the same? Why can a circular path look like an ellipse in the app?
