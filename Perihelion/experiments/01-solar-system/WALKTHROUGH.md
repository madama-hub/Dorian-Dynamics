# Perihelion 0.1 · From a gravitational force to a measured miss

[Run the experiment](README.md) · [Derive the predicted error](BENCHMARK.md) · [Inspect the C++ step](../../engine/src/binary.cpp)

Two bodies orbit one another 100,000 km apart. At normal scale the numerical paths look like circles. The 1,000-step calculation still arrives 8.268 km behind the exact relative position after one period. The most useful question to ask at every stage is **what observable could expose a mistake here?**

## 1. Why the heavier body also moves

Work in a right-handed inertial frame. Each position $\mathbf r_i$ is in meters and each velocity $\mathbf v_i$ in m/s. Define $\mathbf q=\mathbf r_2-\mathbf r_1$ and $R=\lVert\mathbf q\rVert$. The direction from body 1 to body 2 is $\mathbf q/R$. Their masses $m_i$ are in kg. Take $G=6.67430\times10^{-11}\ \mathrm{m^3\,kg^{-1}\,s^{-2}}$. The force on 1, in newtons, is

$$
\mathbf F_1=\frac{Gm_1m_2}{R^2}\frac{\mathbf q}{R},\qquad \mathbf F_2=-\mathbf F_1.
$$

Divide each force by its own mass and write $\mu_i=Gm_i$ in m³/s².

$$
\mathbf a_1=+\frac{\mu_2}{R^3}\mathbf q,\qquad
\mathbf a_2=-\frac{\mu_1}{R^3}\mathbf q.
$$

The heavier body feels the same force magnitude. Its larger inertia gives it a smaller acceleration. We choose $\mu_1=8\times10^{13}$ and $\mu_2=2\times10^{13}$ m³/s², so body 1 is four times heavier. At $R=10^8$ m with body 2 at the right, $a_{1x}=+0.002$ m/s² and $a_{2x}=-0.008$ m/s². Their difference gives $-0.010$ m/s² for the relative acceleration. Fixing body 1 in place would lose 20% of that acceleration.

**Read** [`gravity()`](../../engine/src/binary.cpp#L12). The code forms a unit direction and divides the other body's GM by the distance twice. Both accelerations see a single state. Zero separation is singular. The function throws an error instead of inventing a minimum distance. A step that crosses a collision between samples can still go undetected.

**Check** [`forces()`](../../engine/tests/binary_tests.cpp#L19) tests a tilted separation, equal and opposite forces, swapping the bodies and doubling their separation. Doubling the separation reduced the acceleration to one quarter within the test tolerance.

## 2. Construct a circle around the center of mass

The center of mass is the mass-weighted mean. Let $M=m_1+m_2$ in kg.

$$
\mathbf R_{\rm cm}=\frac{m_1\mathbf r_1+m_2\mathbf r_2}{M}.
$$

Place it at rest at the origin. Substitute $\mathbf r_2=\mathbf r_1+\mathbf q$ into the numerator and set it to zero. This yields $\mathbf r_1=-m_2\mathbf q/M$ and $\mathbf r_2=m_1\mathbf q/M$. Differentiation gives the same split for $\mathbf u=\mathbf v_2-\mathbf v_1$. This sets the total momentum to zero. The mass fractions equal the corresponding fractions of GM because $G$ cancels.

Subtracting the accelerations gives $\ddot{\mathbf q}=-(\mu_1+\mu_2)\mathbf q/R^3$. For circular motion, gravity supplies the inward acceleration required to turn the velocity. Equate its magnitude with $v^2/R$, where $v=\lVert\mathbf u\rVert$.

$$
v=\sqrt{\frac{\mu_1+\mu_2}{R}}=1{,}000\ \mathrm{m/s},\qquad
T=\frac{2\pi R}{v}=628{,}318.530718\ \mathrm{s}.
$$

Both bodies complete one revolution in $T$. The heavier one covers one fifth of the relative circumference at one fifth of the relative speed. Giving the lighter body the whole 1,000 m/s would change the initial momentum and relative orbit.

| Body | Initial position (m) | Initial velocity (m/s) |
| --- | --- | --- |
| 1 · heavier | (−20,000,000, 0, 0) | (0, −200, 0) |
| 2 · lighter | (+80,000,000, 0, 0) | (0, +800, 0) |

**Read** [`initial_state()`](circle.hpp#L14). Only the experiment knows these constants. [`initial.cpp`](tests/initial.cpp) checked a center at 0 m and total momentum of 0 kg m/s on this build. The frame stays inertial throughout. No step recenters it.

## 3. Work the first Verlet step on paper

Let $h=T/1000=200\pi$ s. Over a short interval, acceleration changes velocity by roughly $h\mathbf a$. To account for the changing force direction, use half of the velocity change at each end of the interval. Integrating a constant acceleration over the drift gives the usual position Taylor term $\tfrac12 h^2\mathbf a_0$.

$$
\begin{aligned}
\mathbf v_{1/2}&=\mathbf v_0+\tfrac h2\mathbf a_0,\\
\mathbf r_1&=\mathbf r_0+h\mathbf v_{1/2}
=\mathbf r_0+h\mathbf v_0+\tfrac12h^2\mathbf a_0,\\
\mathbf a_1&=\mathbf a(\mathbf r_1),\\
\mathbf v_1&=\mathbf v_{1/2}+\tfrac h2\mathbf a_1 .
\end{aligned}
$$

Here subscripts denote **times** and each row applies to both bodies. The engine updates both positions before evaluating the new pair force.

| Quantity | Heavier body (x, y) | Lighter body (x, y) |
| --- | ---: | ---: |
| Initial acceleration (m/s²) | (+0.002, 0) | (−0.008, 0) |
| Half-step velocity (m/s) | (+0.628319, −200) | (−2.513274, +800) |
| New position (m) | (−19,999,605.216, −125,663.706) | (+79,998,420.863, +502,654.825) |
| New acceleration (m/s²) | (+0.001999961, +0.0000125664) | (−0.007999842, −0.0000502655) |
| New velocity (m/s) | (+1.256625, −199.996052) | (−5.026499, +799.984209) |

All $z$ components are zero. The half-step values are hand calculations. Full-step results come from the C++ run, rounded for display. Body 1 has moved downward, so its acceleration now has an upward component. You can predict that sign before calculating it.

**Read** [`Simulation::step()`](../../engine/src/binary.cpp#L43). The current state stays intact while the next state is computed. A cached acceleration saves one gravity evaluation on the following step. No circular formula enters this function. The [first-step test](tests/initial.cpp) compared the new relative position with $(10^8-200\pi^2,200000\pi,0)$ m to within $10^{-5}$ m. A separate [3D test](../../engine/tests/binary_tests.cpp#L42) checks the second kick and a singular drift endpoint.

## 4. Separate the clock from the recording

An integer step count $k$ gives time $t_k=kh$ in seconds. With 1,000 steps, step 37 is at $23{,}247.7856$ s. Saving every 37th sample still requires performing all 1,000 steps. Since 37 does not divide 1,000, explicitly save the last state as well.

**Read** [`Simulation`](../../engine/include/perihelion/binary.hpp#L36) and [`run()`](main.cpp#L36). Each simulation owns its two bodies, acceleration cache, clock and step size. The output schedule belongs to the runner. [`recording.py`](tests/recording.py) matched all fields at every shared step for strides 1 and 37. [`independence()`](../../engine/tests/binary_tests.cpp#L62) alternated advances of two different simulations. Both reproduced the standalone states exactly. The [0.2 viewer tests](../../app/README.md) also reproduced the final state with simulated 24, 60 and 120 Hz callbacks.

## 5. Measure timing and convergence

[`reference()`](analysis/measure.py#L49) evaluates the exact circle independently using $\theta=2\pi k/N$ radians. At the endpoint it uses the start directly, avoiding a small numerical sine of $2\pi$. [`measure_run()`](analysis/measure.py#L62) uses

$$
\mathbf q_* = R(\cos\theta,\sin\theta,0),\qquad
\mathbf e_k=(\mathbf r_2-\mathbf r_1)-\mathbf q_*,\qquad d_k=\lVert\mathbf e_k\rVert.
$$

Project $\mathbf e_k$ onto the radial unit vector and onto the forward tangent $(-\sin\theta,\cos\theta,0)$. At step 1,000 the displacement is −0.342 m radially and −8,268.216 m tangentially. The negative tangent means the numerical body pair is behind. At 1,000 m/s this angular lag corresponds to approximately 8.27 seconds of ideal circular travel. We did not stop the simulation 8.27 seconds early.

Velocity Verlet matches the exact position and velocity expansions through $h^2$. Local errors of order $h^3$ accumulate over $T/h$ steps to an expected global error of order $h^2$ for a fixed smooth interval. For closing error $d_N\approx Ch^p$, dividing errors at $h$ and $h/2$ cancels the unknown coefficient $C$.

$$
p=\log_2(d_N/d_{2N}).
$$

[`evaluate()`](analysis/measure.py#L134) found $8268.216/2067.077\approx3.99995$, hence $p=1.999984$. The next refinement gave $1.999996$. The largest sampled miss in the first run was 8,639.239 m at 86.3% of the orbit. A final-point comparison alone would miss this peak. [`validate()`](analysis/measure.py#L118) uses the [predeclared limits](BENCHMARK.md). See the [complete results](README.md#measured-results).

## 6. Explain the conservation results

[`invariants()`](analysis/measure.py#L41) reconstructs the masses from GM and computes energy in J, linear momentum in kg m/s and angular momentum in kg m²/s.

$$
E=\tfrac12 m_1|\mathbf v_1|^2+\tfrac12 m_2|\mathbf v_2|^2-\frac{Gm_1m_2}{|\mathbf q|},
\qquad
\mathbf P=\sum_i m_i\mathbf v_i,\qquad
\mathbf L=\sum_i m_i\mathbf r_i\times\mathbf v_i.
$$

The forces cancel pairwise, so $\mathbf P$ should be constant. The forces act along the separation, so their combined torque is zero. Center drift is the distance from $\mathbf R_{\rm cm}(0)+t\mathbf P(0)/M$. Normalize momentum drift by $Mv$, because dividing by zero initial momentum is meaningless.

**Why did two residuals vanish?** This 4:1 split is unusually favorable. A factor of four is a power of two, and the updates preserve the scaled opposite states on this build. The asymmetric control had a center residual of $1.02\times10^{-15}$ m after 1,000 steps. Exact cancellation in one example does not guarantee it for other inputs.

**Why does the energy error fall faster than the position error?** At fixed specific angular momentum $\ell=|\mathbf q\times\mathbf u|$, the energy per unit reduced mass is

$$
\varepsilon=\tfrac12\dot r^2+\frac{\ell^2}{2r^2}-\frac{\mu_1+\mu_2}{r},\qquad r=|\mathbf q|.
$$

At the circular orbit $\dot r=0$ and $\ell^2=(\mu_1+\mu_2)R$, so the derivative of the last two terms with respect to $r$ vanishes there. Small radial and radial-speed errors enter quadratically when angular momentum is preserved. Errors of order $h^2$ can therefore produce an energy variation of order $h^4$ on this special orbit. The measured peak fell by about 16 on the first halving. Angular momentum errors near floating-point precision need not fall monotonically as the number of operations grows.

Energy contains no angle. A phase-shifted circular orbit has the same energy. Always compare positions at matched times as well as conservation laws.

## 7. Read the plots

[`orbit()` and `error_plot()`](analysis/plot.py) read the recorded data. On the first plot the colored paths are computed and the dashed paths are analytical. The markers are enlarged and show the same instant at 15% of the period. On the second plot the vertical scale is the error in kilometers. It measures the **relative position vector**, so the lighter body's barycentric miss is only 80% of that value in this example.

## Questions to try with the 0.2 viewer

1. Why does the heavier body move at 200 m/s while the lighter body moves at 800 m/s?
2. Why can a trajectory conserve energy closely yet miss its target by kilometers?
3. If a viewer drops half its frames, what should happen to the integration step and the final state?
