# Perihelion 0.5 · What changes when you add a third body?

[Mac controls](../../app/README.md) · [Gravity implementation](../../engine/src/binary.cpp) · [Numerical tests](../../engine/tests/nbody.cpp) · [Replay tests](../../app/tests/scene_tests.cpp)

## Try a controlled experiment

1. Open the app and click **Start** on the timeline. This pauses the original circular binary at step zero. Press **G**, then **2**. The secondary feels an acceleration of 8 mm/s² toward the primary. That follows directly from $8\times10^{13}/(10^8)^2=0.008$ m/s².
2. Press **0** to see both bodies and **B** to preview a third. Move the mass slider. The dashed curves of the original bodies change too. The preview runs gravity on a copy. Escape restores the original run.
3. For a reproducible case, keep the defaults of 0.75 secondary masses, 155,000 km, 125°, 810 m/s and 20°. Press **Add & run**. Use **2** to follow the secondary. Each contributor in the panel gives one acceleration magnitude. The net value includes direction.
4. Press **J** to rewind, then pause and try adding a fourth body at a different instant. Save with **⌘S** before adding if you want to keep both branches. **Return** outside an editor restarts the entire current system. **E** previews a fresh binary.

The crosshair marks the center of mass. With three or more bodies the solid segments show the elapsed part of the current time window and dashes predict the remainder. Each window lasts 32 wall seconds at 1×. The path can remain open or even leave the screen. Press **R** to reframe the current positions.

## One pull, then all the pulls

In the inertial frame, write $\mu_j=Gm_j$ in m³/s². Define $\mathbf d_{ij}=\mathbf r_j-\mathbf r_i$ in meters. The acceleration of body $i$ is

$$
\mathbf a_i = \sum_{j\ne i} \mu_j
    \frac{\mathbf d_{ij}}{|\mathbf d_{ij}|^3}.
$$

One power of distance turns the displacement into a direction. The remaining two give the inverse-square law. The gravitational force on $i$ contains $m_i$, which cancels when dividing by its inertial mass. Doubling a body's mass doubles the acceleration it causes at a fixed distance. Its own acceleration at fixed positions is unchanged.

For each pair the [engine](../../engine/src/binary.cpp) computes the direction once, adds the pull of $j$ to $i$ and the opposite pull of $i$ to $j$. Their accelerations can differ. The identity $m_i\mathbf a_{ij}+m_j\mathbf a_{ji}=0$ explains why total momentum stays constant up to rounding. Three bodies give three pairs. Nine give $9(9-1)/2=36$.

All bodies get a half kick using the old accelerations, drift for the full step, then receive the final half kick using accelerations from **all** the new positions. The engine reuses scratch arrays. Only a complete successful step replaces the state.

At step 5,500 of the default insertion, the map reports about 10.3 and 0.793 mm/s² acting on the secondary, with a net magnitude of 10.4 mm/s². The two pulls point in different directions. In general $|\mathbf a+\mathbf b|\le|\mathbf a|+|\mathbf b|$. The fixed-length white arrows show projected directions. The readouts use full 3D magnitudes at the last completed step. A nearly end-on arrow can disappear when projected.

## How the editor creates a new run

The original binary lives in a right-handed Cartesian frame. Its reference plane is XY and +Z points along its original angular momentum. Time starts at a synthetic epoch with no calendar date or random initial conditions. [Insertion::initialState](../../app/scene.cpp) uses the last completed step so positions and velocities belong to the same instant.

| Control | Range | Interpretation before recentering |
| --- | --- | --- |
| Secondary masses | 0.01–5.00× | Multiply the original secondary's $\mu_2=2\times10^{13}$ m³/s² by this factor |
| Distance | 20,000–400,000 km | Distance from the old barycenter in the XY plane |
| Azimuth | 0°–359° | Angle $\theta$ from +X toward +Y |
| Speed | 0–2,000 m/s | Tangential speed relative to the old barycenter |
| Tilt | 0°–180° | Rotate that tangent about the outward radial direction by $i$ |

Convert km to m and degrees to radians. Relative to the old center the position and velocity are

$$
\mathbf r = r(\cos\theta,\sin\theta,0),\qquad
\mathbf v = v(-\sin\theta\cos i,\cos\theta\cos i,\sin i).
$$

Their dot product vanishes. At 90° the velocity points along +Z. At 180° it runs backward in the XY plane. Zero speed makes the tilt immaterial. This editor deliberately offers tangential insertion, so arbitrary radial launch velocities are outside its scope.

Adding mass changes the system's total momentum and energy. This is a new initial condition. Compute its center $\mathbf R=\sum_j\mu_j\mathbf r_j/\sum_j\mu_j$ and velocity $\mathbf V$ by the analogous sum. Subtract $\mathbf R$ and $\mathbf V$ once from every body. This leaves every old relative position and relative velocity intact. The new body's displayed speed in the default preview is about **704 m/s**, since $810/(1+0.15)\approx704$. The editor still reads **810 m/s** relative to the previous center.

## How we tested the math

Three equal masses at the vertices of a rotating equilateral triangle give an exact solution. For side $R$, the distance to the center is $R/\sqrt{3}$. The two pulls at each vertex are 60° apart, so the inward acceleration is $\sqrt{3}\,\mu_{\rm one}/R^2$. Equate it to $\omega^2 R/\sqrt{3}$ to get

$$
\omega^2=\frac{3\mu_{\rm one}}{R^3}.
$$

Use $R=10^8$ m, total $\mu=10^{14}$ m³/s² and tilt 25°. Then $\omega=10^{-5}$ rad/s. Compare all three vertices at every step with rigid rotation for one period $T=200000\pi$ s. The maximum over all times and vertices on this Mac was

| Steps | Maximum error | Error / side | Order after halving the step |
| ---: | ---: | ---: | ---: |
| 1,000 | 4,987.87 m | 4.988 × 10⁻⁵ | — |
| 2,000 | 1,246.98 m | 1.247 × 10⁻⁵ | 1.99998 |
| 4,000 | 311.746 m | 3.117 × 10⁻⁶ | 2.00000 |

The 2,000-step target was below $10^{-4}R$ or 10 km. The measured order $p=\log_2(E_h/E_{h/2})$ lies in the required 1.8–2.2 band. The maximum center displacement was below one micrometer. This one-period test establishes short-term accuracy for the symmetric case. Long-term stability of a perturbed triangle is a separate question.

An asymmetric four-body case tested all 24 permutations of the input order. An independent ordered sum formed displacement divided by distance cubed for each source and target. The worst acceleration difference divided by the largest reference magnitude was **1.506 × 10⁻¹⁶**, below $10^{-12}$. The tests also check inertial motion with one body and exact cancellation between equal opposite pulls.

## How accurate is the example in the app?

For three through nine bodies, $h=T/16000\approx39.27$ s. We reran the default third-body insertion from the circular binary at step zero, halving $h$ twice. Each column gives the largest position difference for any body at matching times through that row. These are differences between resolutions. An exact trajectory for this case is unknown.

| Through app step | Closest sampled pair | $h$ versus $h/2$ | $h/2$ versus $h/4$ |
| ---: | ---: | ---: | ---: |
| 5,500 | 87,971 km | 5.203 m | 1.301 m |
| 16,000 | 5,522 km | 2,615 m | 654 m |

The difference grows substantially after the close pass. Halving the step still reduces it by about four. An arbitrary configuration can encounter much larger errors.

The app checks both the local dynamical time $\sqrt{r^3/(\mu_i+\mu_j)}$ and the crossing time $r/|\Delta\mathbf v|$ when relative speed is nonzero. If either is at most eight fixed steps, the forecast ends and playback pauses when it reaches that state. **J** rewinds. This is a resolution warning. It gives no universal error bound. The model contains point masses, with no collision radii, merging, drag or force softening. The drawn spheres are enlarged. Their apparent contact has no physical effect.

## Repeat on this Mac

From Dorian Dynamics after [building](../../README.md#build-and-test-on-this-mac), run

```sh
Perihelion/build/nbody_tests
Perihelion/build/scene_tests many
ctest --test-dir Perihelion/build -R 'mutual_gravity|multibody_replay|body_editor' --output-on-failure
```

The [render test](../../app/tests/render.mm) writes `insertion.png`, `gravity.png`, `pulls.png`, `nbody.png`, `nine.png` and `compact.png` in the build folder. These frames use the app's drawing code without a live window. The [snapshot walkthrough](../../app/TIMELINE.md) explains how to replay the same initial conditions.
