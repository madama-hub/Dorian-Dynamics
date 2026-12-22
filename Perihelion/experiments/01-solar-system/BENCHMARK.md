# Can an orbit look perfect and still arrive late?

**Version 0.1 · [Measured results](README.md#measured-results) · [Study walkthrough](WALKTHROUGH.md)**

We predict a closing gap on paper, then give the simulator only two starting states and the law of gravity. After exactly one period, we measure where the bodies actually arrived. A nearly circular trace alone cannot tell us whether the bodies were at the right places at the right times.

[Experiment brief](README.md) · [Perihelion design and roadmap](../../DESIGN.md)

## 1. Start with a system we can solve exactly

Use two isolated Newtonian point masses. Choose a right-handed inertial frame with the origin at their common center of mass, initially at rest. The relative position starts on the positive $x$ axis, motion is toward positive $y$, and $+z$ points out of the plane. Time starts at an arbitrary $t=0$ in seconds. There is no calendar epoch, randomness, external force or gravitational softening.

| Input | Value | Reason |
| --- | ---: | --- |
| Gravitational parameter $\mu_1=Gm_1$ | $8\times10^{13}\ \mathrm{m^3\,s^{-2}}$ | Heavier body |
| Gravitational parameter $\mu_2=Gm_2$ | $2\times10^{13}\ \mathrm{m^3\,s^{-2}}$ | Lighter body, one quarter of the mass |
| Separation $R$ | $10^8\ \mathrm{m}$ | A 100,000 km baseline |
| Steps per period $N$ | 1,000 and 2,000 | Repeat at 4,000 to check the trend |

These are synthetic values. The unequal masses make an accidental 50/50 split easy to spot. Defining the inputs by $\mu$ also matches how [JPL tabulates gravitational parameters](https://ssd.jpl.nasa.gov/astro_par.html). With the nominal $G=6.67430\times10^{-11}\ \mathrm{m^3\,kg^{-1}\,s^{-2}}$, the implied masses are approximately $1.19863\times10^{24}$ and $2.99657\times10^{23}$ kg. Use $\mu_i/G$ for diagnostics in kilograms. Keep the specified $\mu_i$ in the force calculation to avoid rounding them through those approximate masses.

### Why the sum of the masses enters the period

Define $\mathbf q=\mathbf r_2-\mathbf r_1$, $\mathbf u=\dot{\mathbf q}$ and $\mu=\mu_1+\mu_2$. The bodies accelerate toward each other. Subtract their accelerations to get the motion of the separation vector.

$$
\ddot{\mathbf r}_1=\mu_2\frac{\mathbf q}{|\mathbf q|^3},\qquad
\ddot{\mathbf r}_2=-\mu_1\frac{\mathbf q}{|\mathbf q|^3},\qquad
\ddot{\mathbf q}=-\mu\frac{\mathbf q}{|\mathbf q|^3}.
$$

Circular motion requires inward acceleration $v^2/R=\mu/R^2$. Gravity provides it. Consequently,

$$
v=\sqrt{\mu/R}=1{,}000\ \mathrm{m/s},\qquad
\omega=v/R=10^{-5}\ \mathrm{s^{-1}},\qquad
T=2\pi/\omega=200{,}000\pi\ \mathrm{s}\approx7.2722\ \mathrm{days}.
$$

The dimensions work because $\mu/R$ is speed squared. In the limit $m_2\ll m_1$, the familiar fixed-primary speed follows. At a 4:1 mass ratio that approximation would spoil the benchmark.

### Split the motion about the barycenter

Solve $\mu_1\mathbf r_1+\mu_2\mathbf r_2=0$ together with $\mathbf r_2-\mathbf r_1=\mathbf q$. Differentiate to obtain the velocity split.

$$
(\mathbf r_1,\mathbf v_1)=-\frac{\mu_2}{\mu}(\mathbf q,\mathbf u),\qquad
(\mathbf r_2,\mathbf v_2)=+\frac{\mu_1}{\mu}(\mathbf q,\mathbf u).
$$

| Body | Initial position (m) | Initial velocity (m/s) | Initial acceleration (m/s²) |
| --- | --- | --- | --- |
| 1 | (−20,000,000, 0, 0) | (0, −200, 0) | (+0.002, 0, 0) |
| 2 | (+80,000,000, 0, 0) | (0, +800, 0) | (−0.008, 0, 0) |

Both the mass-weighted position and total momentum vanish. Each body has the same angular speed. The heavier one travels a smaller circle. The relative position has the exact solution

$$
\mathbf q_*(t)=R(\cos\omega t,\ \sin\omega t,\ 0),\qquad
\mathbf u_*(t)=v(-\sin\omega t,\ \cos\omega t,\ 0).
$$

Integrate the two bodies separately. Use the circle only in the evaluator. Computing one orbit and reflecting it to draw the other would make the center-of-mass test meaningless.

### A first step you can check by hand

Take $h=T/1000=200\pi\ \mathrm{s}$. Initially the relative acceleration is $(-0.010,0,0)\ \mathrm{m/s^2}$. The first half kick adds $-\pi\ \mathrm{m/s}$ to the relative $x$ velocity. The drift then puts the separation vector at

$$
\mathbf q_1=(10^8-200\pi^2,\ 200{,}000\pi,\ 0)\ \mathrm{m}
\approx(99{,}998{,}026.07912,\ 628{,}318.53072,\ 0)\ \mathrm{m}.
$$

The second half kick changes only velocity. Check the first position against the exact expression to within $10^{-5}$ m. If $x$ stays at $10^8$ m, check whether the drift used the initial velocity and skipped the first half kick. If $x$ increases, check the sign of gravity.

## 2. Decide what would count as success

Take exactly $N$ full velocity Verlet steps of $h=T/N$. Label sample $k$ by $kh$ and compare with angle $2\pi k/N$. At $k=N$ the reference is exactly the initial state. Never end the run on a detected crossing or the nearest video frame. Either choice can hide a timing error.

For each run, record the full time series, the following maxima and the step at each maximum. These are the **predeclared acceptance limits** for this one synthetic problem. If any test fails, preserve the failed run and diagnose it before changing a limit.

| Test | Acceptance criterion |
| --- | --- |
| Input and force check | The two initial acceleration vectors above agree to $10^{-14}\ \mathrm{m/s^2}$ in norm. All states are finite. |
| Relative position after one period | $d_N=\lVert\mathbf q_N-\mathbf q_*(T)\rVert$. Require $d_{1000}/R<10^{-4}$ and $d_{2000}/R<2.5\times10^{-5}$. Report meters too. |
| Timing and path | At every step record the radial and tangential projections of $\mathbf q_k-\mathbf q_*(kh)$ onto the reference orbit. At 1,000 and 2,000 steps require a lag and a closing distance within 1% of the leading prediction below. Report the maximum distance over the entire orbit separately. |
| Convergence | Require $1.9\le p=\log_2(d_N/d_{2N})\le2.1$ on both refinements. A zero or unresolved distance makes this estimate inconclusive. |
| Energy | Maximum $\lvert E_k-E_0\rvert/\lvert E_0\rvert<10^{-8}$ over the orbit. Also report the signed final change. |
| Center of mass | Maximum displacement of the center from its expected inertial motion below $10^{-11}R$ (1 mm). Also check initial centering and velocity. |
| Linear and angular momentum | Require $\lVert\mathbf P_k-\mathbf P_0\rVert/[(m_1+m_2)v]<10^{-11}$ and $\lVert\mathbf L_k-\mathbf L_0\rVert/\lVert\mathbf L_0\rVert<10^{-11}$ at every step. Initial momentum is zero, so a relative change using it as denominator is undefined. |

Use the [engine definitions of energy and momentum](../../DESIGN.md#conservation-checks). For this circle an extra independent check comes from the specific relative energy $\tfrac12|\mathbf u|^2-\mu/|\mathbf q|=-\mu/(2R)=-500{,}000\ \mathrm{J/kg}$, per unit reduced mass. The specific angular momentum has magnitude $Rv=10^{11}\ \mathrm{m^2/s}$.

**Why test position and energy separately?** Shift an exact circular orbit by a constant angle. Its energy, angular momentum and radius remain identical. Its position at a specified instant can be completely wrong. A circle also suppresses the leading energy variation for this method, so use position to measure order and an eccentric orbit to stress energy conservation.

## 3. Make a prediction before the first run

For a smooth trajectory integrated to a fixed time by a second-order method, the leading position error usually scales as $Ch^2$. Halving $h$ should give about one quarter of the error while doubling the number of steps. For this particular orbit we can predict the coefficient as well.

| Steps in one period | Step (s) | Predicted relative closing distance | Measured |
| ---: | ---: | ---: | --- |
| 1,000 | 628.319 | 8.268 km | 8.268216 km |
| 2,000 | 314.159 | 2.067 km | 2.067077 km |
| 4,000 | 157.080 | 0.517 km | 0.516771 km |

The predictions are leading-order estimates for the **separation vector**. Body 2 alone should miss by approximately 80% of these values in the barycentric view. A plot must state which quantity it shows.

### Optional derivation of the coefficient

Scale lengths by $R$ and time by $1/\omega$. Write $\tau=\omega t$, $\delta=\omega h=2\pi/N$ and $\mathbf Q=\mathbf q/R$. Eliminating the velocities from velocity Verlet gives

$$
\mathbf Q_{k+1}-2\mathbf Q_k+\mathbf Q_{k-1}
=-\delta^2\frac{\mathbf Q_k}{|\mathbf Q_k|^3}.
$$

Taylor-expand the left side about the middle point and divide by $\delta^2$. With primes denoting derivatives in $\tau$, a smooth curve through the samples satisfies, to leading order,

$$
\mathbf Q''=-\frac{\mathbf Q}{|\mathbf Q|^3}
-\frac{\delta^2}{12}\mathbf Q^{(4)}+O(\delta^4).
$$

On the exact unit circle $\mathbf e_r=(\cos\tau,\sin\tau)$, $\mathbf e_r^{(4)}=\mathbf e_r$. Write $\mathbf e_t=\mathbf e_r'$ and resolve the small error into radial and tangential parts,

$$
\mathbf Q=\mathbf e_r+\delta^2(x\mathbf e_r+y\mathbf e_t)+O(\delta^4).
$$

Using $\mathbf e_t'=-\mathbf e_r$ and $|\mathbf Q|^{-3}=1-3\delta^2x+O(\delta^4)$, the terms of order $\delta^2$ give

$$
x''-2y'-3x=-1/12,\qquad y''+2x'=0.
$$

The first Verlet position is $(1-\delta^2/2,\delta)$. Its tangential component exceeds $\sin\delta$ by $\delta^3/6$ to leading order. Thus $x(0)=y(0)=x'(0)=0$ and $y'(0)=1/6$ for the smooth curve. That last derivative describes the interpolation through the discrete positions. The supplied physical velocity is still exact.

Integration gives $y'+2x=1/6$, then $x''+x=1/4$. Hence

$$
x=(1-\cos\tau)/4,\qquad y=\tfrac12\sin\tau-\tau/3.
$$

At $\tau=2\pi$ the leading radial error vanishes. The tangential term is negative, so the simulated orbit should finish **behind** the reference. Restoring units yields

$$
d_N=R\frac{2\pi}{3}\left(\frac{2\pi}{N}\right)^2+O(RN^{-4}).
$$

This calculation assumes a smooth circular orbit, the stated initialization, fixed steps and negligible roundoff. Different eccentricity, duration or solver requires a new analysis. The higher-order terms account for small differences between the predictions and measured errors.
