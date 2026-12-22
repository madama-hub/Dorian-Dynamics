# Perihelion 0.7 · Can we predict a year from one instant?

[Map controls](../../app/README.md) · [Starting data](EPOCH.md) · [Stage 6 protocol](../../DESIGN.md#a-reproducible-solar-system-comparison) · [Repeat the checks](#repeat-on-macos)

**Replaying this study in 0.8.** The app now starts in [Moon view](LUNAR.md). Press **I** and **Return** to see the inner planets at 8 d/s with Earth and the Moon simulated separately. The original nine-body calculation remains available from the command line. The controls below describe 0.7.

Open Perihelion. Watch Mercury and Earth–Moon for a few seconds. Both feel the Sun's gravity. Mercury is closer and travels around a shorter orbit at a higher speed. Press **F** twice to change the requested rate from 8 to 32 simulated days per second. Press **J** to rewind, then **Space** to pause. Drag the playhead and use **,** and **.** to inspect individual steps. **Start** pauses at noon on 1 January 2000. **Return** clears this history and starts over at 8 d/s.

Try **0** for the full system, **9** for Neptune and **F** several times. Use **I** to come back to the inner planets. **G** opens the selected system's position and velocity. Select the Sun with **1** and switch between **B** for the Solar System barycenter and **H** for the Sun. One set of numbers moves while the other stays zero. Why?

## The Sun moves too

We start with [nine geometric states](../../worlds/solar-system/jd2451545-v1) from JPL Horizons DE441 at JD 2451545.0 TDB, with gravitational parameters from DE440. The inertial origin is the Solar System barycenter (SSB), the axes are ICRF, and time is measured in elapsed TDB seconds. A day here is 86,400 s. The calendar label is TDB, with no conversion to local time. No random seed is needed.

Each source has $\mu=GM$, position in m and velocity in m/s. One marker represents a planetary system at its barycenter. Earth and the Moon share a single source, ID 3. Having separate gravity from Earth and Moon as well would double-count mass. The solver receives these nine starting states and no later observations.

For every pair the [gravity code](../../engine/src/binary.cpp) evaluates the two accelerations using the same separation. For body $i$ we sum

$$
\mathbf a_i = \sum_{j\ne i}\mu_j\frac{\mathbf r_j-\mathbf r_i}{\lVert\mathbf r_j-\mathbf r_i\rVert^3}.
$$

That is $9\times8/2=36$ pairs per evaluation. We use [velocity Verlet](../../DESIGN.md#why-start-with-velocity-verlet) to move all nine together. The Sun's position changes in the SSB frame. The camera follows it by subtracting its current position. The **Sun** readout also subtracts its velocity. No forces are added to hold the Sun at the center.

### What the lines mean

- The dots mark integrated positions. Their radii are enlarged to keep them visible. Dragging, zooming and changing the readout leave the integration untouched.
- The bright arc behind each dot connects past daily samples, each relative to the Sun at that sample. The history covers up to 7.5% of the current estimated period. At high zoom a straight segment can be visible between samples.
- The thin line is an **osculating ellipse**. It answers what would happen if only the Sun and this system interacted from this instant onward. Other bodies perturb that ellipse as the run advances. **T** hides or restores both kinds of lines.

The [map](../../app/atlas.mm) forms the instantaneous Sun-relative vectors $\mathbf r,\mathbf v$, specific angular momentum $\mathbf h=\mathbf r\times\mathbf v$, and eccentricity vector $\mathbf e=(\mathbf v\times\mathbf h)/\mu-\mathbf r/|\mathbf r|$, using the **sum** of the two gravitational parameters. Taking the dot product with a radial unit vector $\mathbf u=\mathbf r/|\mathbf r|$ gives $\mathbf e\cdot\mathbf u=|\mathbf h|^2/(\mu |\mathbf r|)-1$. Holding those two-body constants fixed and sweeping $\mathbf u$ around the plane gives the guide radius

$$
r(\mathbf u)=\frac{|\mathbf h|^2/\mu}{1+\mathbf e\cdot\mathbf u}.
$$

## Why rewind is reproducible

[Run and Timeline](../../simulation/solar.cpp) separate the solver clock from wall time. Every step lasts exactly 28.125 simulated seconds. We take 3,072 steps per day. At the default 8 d/s the requested work is 24,576 steps per wall second. Faster playback asks for more steps. On the Mac, a callback counts at most 50 ms toward solar playback to avoid a large backlog. Hidden windows and long sleep gaps do not advance the run. The displayed rate is a request. Measured frame throughput is a separate question.

An integer accumulator carries fractional steps between callbacks. The calendar, vectors and map use the last complete step. At the end of each elapsed day the session retains a copy of the nine bodies. To visit day 12.25, restore day 12 and advance 768 positive steps. This reproduces the same floating-point operations. Playing backward by negating the timestep could accumulate a different rounding history.

[The clock test](tests/solar_time.cpp) compared positions, velocities, cached accelerations and step counters at day 16 against a plain forward calculation. It passed at simulated 24, 60 and 120 Hz, at the slow and fast limits and after seeking. We also checked replay across a fractional step and a day boundary. The session stops at 73,050 days (200 Julian years), bounding state storage to about 37 MB of raw body records. The separate limit test traversed 224,409,600 steps and recovered the final state exactly after a rewind on this Mac. The accuracy study below covers the first 365 days only.

The sandbox has its own clock and file format. **P** switches between the two runs, preserving state in memory. File snapshots currently cover the sandbox. Closing the application discards the solar timeline.

## First check our equations against themselves

Before opening later Horizons data we reran the same initial conditions with eight step sizes. At days 1, 7, 30, 90, 180 and 365 we took the Euclidean distance between solutions at successive step sizes. The maximum below covers all nine sources and all six dates. A force evaluation computes all 36 pairs, with one initial evaluation then one per full step.

| Step (s) | Force evaluations | Maximum change from previous grid (m) |
| ---: | ---: | ---: |
| 3,600 | 8,761 | — |
| 1,800 | 17,521 | 3,112,789 |
| 900 | 35,041 | 778,204 |
| 450 | 70,081 | 194,551 |
| 225 | 140,161 | 48,637.9 |
| 112.5 | 280,321 | 12,159.4 |
| 56.25 | 560,641 | 3,039.85 |
| **28.125** | **1,121,281** | **760.349** |

The 56.25 s grid missed the 1 km refinement criterion. The next grid passed. In the 15 comparisons where the last change exceeded 1 m, observed order $\log_2(D_{2h}/D_h)$ ranged from 1.992 to 2.011. The other changes were too small for this order check. Rounding and cancellation can dominate a small residual.

[An independent Python calculation](analysis/solar.py) sums directed accelerations and uses [SciPy DOP853](https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html). We tightened relative tolerance from $2\times10^{-12}$ to $5\times10^{-14}$, absolute position tolerance from 0.001 to 0.00001 m and absolute velocity tolerance from $10^{-9}$ to $10^{-11}$ m/s. It used 2,396 and 3,704 derivative evaluations. The largest position change was **9.323 m**, below the 100 m target. The largest discrepancies between fine Verlet and tight DOP853 were **252.843 m** and **0.0001553 m/s**. These checks do not establish a rigorous error bound.

At the daily samples the peak relative energy change was $2.95\times10^{-13}$, angular momentum change $4.17\times10^{-14}$ and momentum residual $5.23\times10^{-14}$ relative to the initial sum of momentum magnitudes. Center-of-mass drift from uniform motion peaked at 0.000101 m. Weighting totals by $GM$ instead of mass cancels the shared factor $G$ in each ratio.

## Then compare with JPL

[Six withheld epochs per body](reference/year-v1) were obtained through the [Horizons vector API](https://ssd-api.jpl.nasa.gov/doc/horizons.html) after the numerical check. Each response records its request, retrieval time, raw lines and checksum. [The comparison loader](analysis/checkpoints.py) checks the source, target, center, frame, units and exact ordered dates. Only analysis reads this directory.

After 365 days **Earth–Moon was 56.233 km from the reference**, within the proposed 1,000 km target. The independent solver differed from our Earth–Moon position by just 10.11 m. The largest position difference from Horizons was **Venus, 98.547 km**. The largest velocity difference was **Mercury, 0.056727 m/s**. Both occurred at day 365. The nine-point model omits separate moons, smaller bodies, oblateness and relativity. A comparison with the [JPL model](https://ssd.jpl.nasa.gov/doc/Park.2021.AJ.DE440.pdf) cannot tell us how much each omission contributes without further experiments.

Each cell is a vector difference norm at a common instant. A dagger (†) means the difference is at most three times our numerical scale, so its physical interpretation is unresolved. The scale is the maximum of the two solvers' discrepancy, the DOP853 tightening change and one third of the last refinement change, evaluated for each quantity separately. The last estimate assumes second-order convergence and is only a diagnostic for very small changes.

### Position difference in km

| System | Day 1 | Day 7 | Day 30 | Day 90 | Day 180 | Day 365 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Sun | 2.33968e-06 | 0.000114781 | 0.00211089 | 0.0191019 | 0.075879 | 0.290088 |
| Mercury | 0.00690337 | 0.346226 | 9.18881 | 9.05995 | 18.7623 | 56.9047 |
| Venus | 0.00175607 | 0.086397 | 1.70966 | 19.0311 | 54.4959 | 98.5474 |
| Earth-Moon | 0.00301046 | 0.17059 | 1.54864 | 10.4634 | 36.0868 | 56.2329 |
| Mars | 0.00023568 | 0.011554 | 0.21301 | 2.02405 | 8.97442 | 39.6523 |
| Jupiter | 5.2523e-06 | 0.000211381 | 0.00393342 | 0.0356658 | 0.144187 | 0.615592 |
| Saturn | 8.63167e-07 † | 2.69132e-05 | 0.000504013 | 0.00457023 | 0.0186 | 0.0792232 |
| Uranus | 1.09863e-06 † | 1.77674e-05 † | 0.000241537 | 0.00207808 | 0.00819027 | 0.0335349 |
| Neptune | 6.55553e-06 † | 2.70192e-05 † | 0.000406563 | 0.00364699 | 0.014423 | 0.0596178 |

### Velocity difference in m/s

| System | Day 1 | Day 7 | Day 30 | Day 90 | Day 180 | Day 365 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Sun | 5.41588e-08 | 3.79576e-07 | 1.63242e-06 | 4.93618e-06 | 9.64471e-06 | 1.72882e-05 |
| Mercury | 0.000159712 | 0.00117625 | 0.0104305 | 0.0117129 | 0.0236554 | 0.0567266 |
| Venus | 4.06349e-05 | 0.000287182 | 0.00143179 | 0.0069051 | 0.016351 | 0.0309157 |
| Earth-Moon | 6.9772e-05 | 0.000635711 | 0.00064386 | 0.00267238 | 0.00653542 | 0.0121426 |
| Mars | 5.46328e-06 | 3.81937e-05 | 0.000165718 | 0.000559741 | 0.00137889 | 0.00387127 |
| Jupiter | 1.01539e-07 | 7.10875e-07 | 3.052e-06 | 9.21339e-06 | 1.88154e-05 | 4.11026e-05 |
| Saturn | 1.29641e-08 | 9.07964e-08 | 3.91219e-07 | 1.18884e-06 | 2.4315e-06 | 5.21402e-06 |
| Uranus | 5.89869e-09 | 4.12349e-08 | 1.76767e-07 | 5.29567e-07 | 1.05563e-06 | 2.12794e-06 |
| Neptune | 1.04084e-08 | 7.30296e-08 | 3.12094e-07 | 9.35023e-07 | 1.86888e-06 | 3.78968e-06 |


## Repeat on macOS

From Dorian Dynamics after [building](../../README.md#build-and-test-on-this-mac), run the following. The analysis uses the project environment with SciPy 1.17.1 and NumPy 2.4.6. The app requires neither package.

```sh
source Perihelion/.venv/bin/activate
ctest --test-dir Perihelion/build -R solar_ --output-on-failure
cmake --build Perihelion/build --target solar_report
Perihelion/build/solar_time_tests limit
```

The last command is a separate long replay test. The report writes eight daily histories and `comparison.csv` in `experiments/01-solar-system/outputs/solar/`. To isolate the integrator, run `Perihelion/build/solar01 3072 --baseline` for a daily CSV, or give [the evaluator](analysis/solar.py) the paths to `solar01` and `epoch01` followed by `--baseline --numerical-only`. All these checks run offline. To obtain a separate archive for inspection, run `python Perihelion/experiments/01-solar-system/analysis/checkpoints.py NEW_DIRECTORY`. No download is needed to reproduce this study.
