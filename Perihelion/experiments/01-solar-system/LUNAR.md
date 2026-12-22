# Perihelion 0.8 · One clock, two orbits

[Controls](../../app/README.md) · [Stage 7 plan](../../DESIGN.md#a-reproducible-solar-system-comparison) · [Nine-body control](SOLAR.md) · [Repeat on macOS](#repeat-on-macos)

Open Perihelion and press **M**. At the launch rate of two simulated days per second, watch for about 14 seconds. The Moon makes roughly one revolution while the blue point in the left panel travels only partway around the Sun. Pause with **Space**, press **I** to see Earth among the inner planets and **M** to return. Both views keep the same date and velocities.

## Why Earth moves too

At the starting instant, the Earth–Moon separation is **402,448.640 km** and their relative speed is **0.973962 km/s**. Their shared center of mass is about **147,101,079 km** from the Sun. If that annual orbit were 350 points across on screen, even a side-on Earth–Moon separation would be only about 0.48 points. This is why the app has two views.

Call the separation vector $\mathbf q=\mathbf r_M-\mathbf r_E$. Let $\mu_i=Gm_i$ and $f=\mu_M/(\mu_E+\mu_M)$. Start with the definition of the barycenter and collect the Earth terms.

$$
\mathbf R=\frac{\mu_E\mathbf r_E+\mu_M\mathbf r_M}{\mu_E+\mu_M}
         =\mathbf r_E+f\mathbf q,\qquad
\mathbf r_E-\mathbf R=-f\mathbf q,\qquad
\mathbf r_M-\mathbf R=(1-f)\mathbf q.
$$

The same formula works for velocities. The common factor $G$ cancels. The Moon carries about 1.215% of the total mass, so the center starts **4,889.99 km from Earth's center**. Watch Earth shift slightly in the close-up as the Moon moves. The blue point in the overview represents $\mathbf R$ relative to the moving Sun. Its overhead axes stay fixed to the initial orbital plane.

Press **M**, then **E**. The components now describe $\mathbf q$ and $\dot{\mathbf q}$. Press **H** for the Moon relative to the Sun. The large change in speed comes from changing which velocity you subtract. **B** gives the Solar System barycenter as origin. **G** restores the inset. None of these keys applies a force.

## Where the trajectories come from

[The 0.7 catalogue](EPOCH.md) used a single source for the Earth–Moon system, ID 3. The [importer](../../worlds/solar-system/import_epoch.py) replaces it with [Earth 399](../../worlds/solar-system/earth-moon-v1/399.json) and [Moon 301](../../worlds/solar-system/earth-moon-v1/301.json). Both came from [JPL Horizons](https://ssd-api.jpl.nasa.gov/doc/horizons.html) at JD 2451545.0 TDB, 1 January 2000 at 12:00. They are simultaneous geometric DE441 states, relative to the Solar System barycenter, expressed on ICRF axes. We reuse the [DE440 GM kernel](../../worlds/solar-system/jd2451545-v1/gm.json). The archived inputs include the request, response, UTC retrieval time and digest. Positions and velocities are multiplied by 1,000 to convert km and km/s to SI. GM is multiplied by $10^9$.

The [epoch test](tests/epoch.py) reconstructed the original ID 3 to within **0.0000323 m** in position and **6.34 × 10⁻¹² m/s** in velocity. This checks consistency of the starting data and unit conversion. It says nothing about observational precision. The importer also rejects an overlapping mass roster. Adding Earth and Moon on top of ID 3 would count their mass twice.

Each of the ten bodies accelerates under the [same pairwise gravity law](../../engine/src/binary.cpp). There are 45 distinct pairs. For intuition, subtract Earth's acceleration from the Moon's.

$$
\ddot{\mathbf q}=-\frac{(\mu_E+\mu_M)\mathbf q}{|\mathbf q|^3}
+\sum_{j\ne E,M}\mu_j\left[
\frac{\mathbf r_j-\mathbf r_M}{|\mathbf r_j-\mathbf r_M|^3}
-\frac{\mathbf r_j-\mathbf r_E}{|\mathbf r_j-\mathbf r_E|^3}\right].
$$

The first term bends the relative orbit. In the sum, the Sun pulls on both bodies with slightly different strengths and directions. That difference is a tidal acceleration. It arises automatically because the solver updates both bodies under the same sources. We integrate all ten states in the original inertial coordinates. There is no prescribed circular motion or change of force law when the camera moves.

- [The clock](../../simulation/solar.cpp) advances whole velocity Verlet steps of **28.125 s**. One day means 86,400 TDB seconds or 3,072 steps. Playback speed changes the number of steps requested per second. Rewind restores a daily checkpoint and integrates forward to the chosen step.
- [The close-up](../../app/lunar.mm) centers on $\mathbf R$. For each past sample we subtract the center at that sample's time. A cubic Hermite curve joins the daily positions using their relative velocities. Only the bright trail is smoothed. The markers use the current whole step.
- The thin guide is an instantaneous two-body ellipse. Given $\mathbf h=\mathbf q\times\dot{\mathbf q}$ and $\mu=\mu_E+\mu_M$, compute $\mathbf e=(\dot{\mathbf q}\times\mathbf h)/\mu-\hat{\mathbf q}$. The radial distance along direction $\hat{\mathbf u}$ in the orbital plane is $|\mathbf h|^2/[\mu(1+\mathbf e\cdot\hat{\mathbf u})]$. The Moon's guide about $\mathbf R$ uses the factor $1-f$. The line can change as the other bodies perturb the orbit.
- **I** and **0** show Earth with a heliocentric guide for the pair. The Moon is hidden at these scales. The marker radii in both views are enlarged. The procedural colors are illustrative. Light direction follows the Sun. The model omits spin, eclipses, terrain, oblateness, relativity and additional small bodies. The scale bar applies in the plane through the pair center parallel to the screen.

## Numerical checks before comparison with JPL

The [independent evaluator](analysis/solar.py) runs the nine-body control and ten-body experiment separately. Each uses the same step schedule. At days 1, 7, 30, 90, 180 and 365 it evaluates all ten bodies, their reconstructed Earth–Moon center and the Moon relative to Earth. These last two quantities add no masses.

| Step (s) | Largest position change from preceding grid (m) |
| ---: | ---: |
| 3600 | First grid |
| 1800 | 3,112,790 |
| 900 | 778,204 |
| 450 | 194,551 |
| 225 | 48,637.9 |
| 112.5 | 12,159.5 |
| 56.25 | 3,039.73 |
| 28.125 | 760.433 |

The 56.25 s grid missed the 1 km refinement target. The last grid passed. Halving the step reduced errors by about four, as expected from a second-order method. The 29 changes above 1 m gave orders from 1.993 to 2.011. Smaller changes were excluded from the order test because subtracting large nearly equal coordinates can expose rounding noise.

An independent directed sum in Python with SciPy DOP853 used relative tolerances $2\times10^{-12}$ and $5\times10^{-14}$, position tolerances 0.001 and 0.00001 m and velocity tolerances $10^{-9}$ and $10^{-11}$ m/s. Tightening changed positions by at most **78.14 m** (Moon relative to Earth), within the 100 m budget. The maximum differences between the finest Verlet and tighter DOP853 solutions were **252.81 m** (Mercury) and **0.0001553 m/s**. For the Moon relative to Earth at day 365 the two solvers differed by **56.21 m**.

The fine run needed 1,121,281 force evaluations including initialization. At daily samples the peak relative energy and angular momentum changes were $2.93\times10^{-13}$ and $4.22\times10^{-14}$. Momentum change divided by the initial sum of individual momentum magnitudes peaked at $4.06\times10^{-14}$. Center-of-mass drift from uniform motion peaked at 0.072 mm.

## What changed after a year

The Moon's location **relative to Earth** differed by **19.45 km** from the difference of the two JPL positions. Comparing the Moon alone in the original frame gives **71.41 km**. The first comparison removes any shared displacement of Earth and the Moon. It is the more useful test of the motion in the close-up.

At day 180, the reconstructed center differed by 29.47 km, down from 36.09 km in the control. At day 365, the discrepancy **increased** from 56.23 km to 60.77 km. The combined empirical numerical scale for the two center positions on day 365 is about 20.4 m. The 4.54 km increase is large compared with that scale. Resolving both bodies gives us a lunar orbit. It does not consistently improve the predicted center. These comparisons alone cannot identify which missing forces explain the residuals. The same six dates are reused for the control. Reserve fresh dates for testing future changes.

### All 72 comparisons

Each entry is the norm of the simulated vector minus the [archived](reference/year-v1) [Horizons reference](reference/lunar-year-v1). Earth–Moon means the reconstructed center compared with ID 3. Moon from Earth uses 301 minus 399. All other rows are relative to the Solar System barycenter. The largest position discrepancy was Venus at day 365. The largest velocity discrepancy was Mercury at day 365.

A dagger marks a difference within three times the largest of the observed DOP853 tightening change, solver disagreement or one third of the last refinement change. This is an empirical warning, with no rigorous uncertainty bound. The simulator never reads future states.

| Position (km) | 1 d | 7 d | 30 d | 90 d | 180 d | 365 d |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Sun | 2.33041e-06 | 0.000114323 | 0.00210839 | 0.0190649 | 0.0756848 | 0.290423 |
| Mercury | 0.00690337 | 0.346226 | 9.18881 | 9.05988 | 18.7622 | 56.9049 |
| Venus | 0.00175607 | 0.0863972 | 1.70966 | 19.0311 | 54.4954 | 98.5424 |
| Earth | 0.000660763 | 0.0319877 | 0.650612 | 6.80053 | 29.3917 | 60.666 |
| Mars | 0.00023568 | 0.011554 | 0.213011 | 2.02405 | 8.97444 | 39.6516 |
| Jupiter | 5.2523e-06 | 0.000211381 | 0.00393338 | 0.0356658 | 0.144186 | 0.615591 |
| Saturn | 8.63167e-07 † | 2.69132e-05 | 0.000504013 | 0.00457023 | 0.0186 | 0.0792235 |
| Uranus | 1.09863e-06 † | 1.77674e-05 † | 0.000241537 | 0.00207808 | 0.00819027 | 0.0335349 |
| Neptune | 6.55553e-06 † | 2.70192e-05 † | 0.000406563 | 0.00364699 | 0.014423 | 0.0596178 |
| Moon | 0.00360598 | 0.195851 | 1.24155 | 8.27688 | 36.5401 | 71.4086 |
| Earth-Moon | 0.000686085 | 0.0336997 | 0.640138 | 6.80047 | 29.4691 | 60.7705 |
| Moon from Earth | 0.00314407 | 0.168596 | 1.50273 | 4.75466 | 9.86585 | 19.4506 |

| Velocity (m/s) | 1 d | 7 d | 30 d | 90 d | 180 d | 365 d |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Sun | 5.39456e-08 | 3.78302e-07 | 1.63133e-06 | 4.92309e-06 | 9.62575e-06 | 1.73278e-05 |
| Mercury | 0.000159712 | 0.00117625 | 0.0104305 | 0.0117129 | 0.0236555 | 0.0567266 |
| Venus | 4.0635e-05 | 0.000287183 | 0.0014318 | 0.00690509 | 0.0163508 | 0.0309144 |
| Earth | 1.53129e-05 | 0.000104523 | 0.000480522 | 0.00199974 | 0.00548991 | 0.0120119 |
| Mars | 5.46327e-06 | 3.81937e-05 | 0.000165718 | 0.000559742 | 0.00137889 | 0.00387114 |
| Jupiter | 1.01539e-07 | 7.10868e-07 | 3.052e-06 | 9.21341e-06 | 1.88153e-05 | 4.11026e-05 |
| Saturn | 1.29641e-08 | 9.0795e-08 | 3.91217e-07 | 1.18884e-06 | 2.43149e-06 | 5.21404e-06 |
| Uranus | 5.89869e-09 | 4.12349e-08 | 1.76767e-07 | 5.29567e-07 | 1.05563e-06 | 2.12794e-06 |
| Neptune | 1.04084e-08 | 7.30296e-08 | 3.12094e-07 | 9.35023e-07 | 1.86888e-06 | 3.78968e-06 |
| Moon | 8.31094e-05 | 0.000734268 | 0.00426863 | 0.0140119 | 0.0338971 | 0.0536443 |
| Earth-Moon | 1.5884e-05 | 0.000111699 | 0.00051286 | 0.00212629 | 0.00581998 | 0.0122573 |
| Moon from Earth | 7.2598e-05 | 0.000636745 | 0.00394147 | 0.0122962 | 0.028664 | 0.0476538 |

## Rendering cost on the M1 Pro

The [optional timing run](../../app/tests/render.mm) renders 3,600 frames to a 1920 × 1080 bitmap. It requests 60 frames per second for 60 seconds, rotates through one turn and varies elevation and camera distance. Each sample includes stepping the ten-body model at 2 d/s, drawing both views, shading and the interface. The timer excludes deliberate sleeps. This measures offscreen work at 1×. It does not include macOS window compositing, event delays or Retina presentation.

| Measurement | First pass | After caching and shading changes |
| --- | ---: | ---: |
| Median frame | 27.11 ms | 10.26 ms |
| 95th percentile | 29.14 ms | 11.28 ms |
| Longest frame | 112.30 ms | 71.75 ms |
| Elapsed wall time | 98.32 s | 60.00 s |
| Achieved rate | 1.22 d/s | 2.00 d/s |
| Peak process memory | 41.95 MiB | 59.33 MiB |

A short diagnostic isolated about 10.5 ms per frame in the static sky gradient and 0.034 ms in stepping at this rate. [The renderer](../../app/display.mm) now caches that gradient and the toolbar symbols and adjusts sphere sampling to the screen scale. The 95th percentile met the 16.7 ms goal in this run. Some frames still took longer, and peak memory rose by about 17 MiB. The physics step and equations stayed fixed.

## Repeat on macOS

From the repository root with the [environment configured](README.md#run-on-this-mac), run the following commands. The app itself runs offline without Python.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure
Perihelion/build/epoch01
Perihelion/build/epoch01 --baseline
cmake --build Perihelion/build --target solar_report
Perihelion/build/render_tests lunar-benchmark
```

The report writes `outputs/lunar/comparison.csv` and `outputs/solar/comparison.csv` inside this study, with daily histories for each grid. Run `Perihelion/build/solar01 3072` for ten bodies or append `--baseline` for nine. [The rendering tests](../../app/tests/render.mm) write `lunar-start.png`, `lunar.png` and compact, rotated and vector views into the build folder under CTest.

To record **separate** archives for inspection, use `python Perihelion/worlds/solar-system/sources.py NEW_EPOCH_DIRECTORY --lunar` and `python Perihelion/experiments/01-solar-system/analysis/checkpoints.py NEW_REFERENCE_DIRECTORY --lunar`. The build always reads the checked local archives.
