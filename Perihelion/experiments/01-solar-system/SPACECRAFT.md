# A first spacecraft in Earth orbit · Perihelion 0.10

[Map controls](../../app/README.md) · [Solar System model](LUNAR.md) · [Snapshots](../../app/TIMELINE.md) · [Source tour](../../../STRUCTURE.md)

**Historical model.** The measurements below use spherical Earth gravity through 0.35.1. The [0.36 experiment](PHYSICS36.md) adds J₂ and ground rotation. The current one-day test still computes the former point-mass control in DOP853. Its production and step-refinement columns now include J₂. The live map draws the integrated coast.

## Two experiments to try

Press **C** on the Solar System map. Time holds while you choose a circular starting orbit. The mint curve is the orbit. The thin blue curve shows a circle in the reference plane when the two planes differ. Drag the camera to see the tilt. Earth and the orbit share a physical scale in this view. The spacecraft icon is enlarged and aligned with projected velocity. A dashed arc and a ring marked **far** let you track it behind Earth.

1. Select **Low**. Change just the inclination with **← / →**. Speed and period stay fixed. The same sideways speed now points in a different direction. Past 90° the new orbit is retrograde relative to the reference plane.
2. Select **High**. Predict the change in speed before reading the panel. Press **Return** to fly. Press **F** to accelerate time. Change back with **N**, **1**, **Return**. Watch one low orbit at the starting rate in about 33 seconds.

| Preset | Altitude | Inclination | Circular speed | Two-body period |
| --- | ---: | ---: | ---: | ---: |
| 1 · Low | 400 km | 51.6° | 7.669 km/s | 92.56 min |
| 2 · Polar | 800 km | 90° | 7.452 km/s | 100.87 min |
| 3 · High | 35,786 km | 0° | 3.075 km/s | 1,436.07 min |

The High period is close to a sidereal day. The globe has illustrative terrain and no modeled spin. The app cannot demonstrate station keeping above a particular longitude. These are synthetic initial conditions for one unpowered spacecraft. It starts at orbital speed. There is no ascent, fuel consumption or burn.

## Why the spacecraft keeps missing Earth

Gravity continually changes the direction of the velocity. For a circle of radius $r$, the required acceleration is $v^2/r$. Equating it to Earth's gravitational acceleration gives

$$
\frac{v^2}{r}=\frac{\mu_E}{r^2},\qquad
v=\sqrt{\frac{\mu_E}{r}},\qquad
T=\frac{2\pi r}{v}=2\pi\sqrt{\frac{r^3}{\mu_E}}.
$$

Use the distance **from Earth's center**. We approximate Earth by a sphere with the [WGS 84 equatorial radius](https://earth-info.nga.mil/?action=wgs84&dir=wgs84) of 6,378,137 m. At 400 km, $r=6{,}778{,}137$ m. We use $GM$ for Earth (catalogue ID 399) alone. The Moon is already a separate source of gravity. The default prediction is 7,668.558115 m/s and 5,553.624315 s. Increasing radius by a factor of two multiplies speed by $1/\sqrt{2}$ and period by $2\sqrt{2}$.

The origin follows Earth. The axes stay parallel to the International Celestial Reference Frame (ICRF). We measure inclination $i$ from the ICRF $xy$ plane, with positive rotation about $+x$. The starting vectors are

$$
\mathbf r_0=(r,0,0),\qquad
\mathbf v_0=(0,v\cos i,v\sin i).
$$

Their dot product vanishes, so the initial radial speed is zero. Add Earth's instantaneous position and velocity to get the corresponding barycentric state. Leaving out Earth's velocity in that conversion would put the spacecraft on a very different trajectory.

## Why the Sun does not pull the probe straight out of orbit

Earth and the spacecraft both accelerate toward the Sun. In the Earth-centered frame, we need the **difference** between their accelerations. Write $\mathbf d_j=\mathbf R_j-\mathbf R_E$ for the position of another body relative to Earth. Subtract Earth's equation of motion from the spacecraft's to obtain

$$
\ddot{\mathbf r}=-\mu_E\frac{\mathbf r}{|\mathbf r|^3}
+\sum_{j\ne E}\mu_j\left(
\frac{\mathbf d_j-\mathbf r}{|\mathbf d_j-\mathbf r|^3}
-\frac{\mathbf d_j}{|\mathbf d_j|^3}
\right).
$$

The second term measures the variation of each external field across the orbit. It includes the Sun, Moon and seven other planetary systems. The spacecraft is a test particle. It feels all ten sources and exerts no force on them. The 0.10 test found identical positions, velocities and cached accelerations for the ten massive bodies with and without the probe at step 93,261.

The green guide during flight shows the ellipse implied by the instantaneous relative position and velocity if only Earth acted from then on. This is the **osculating orbit**. The app recomputes its period using $1/a=2/r-v^2/\mu_E$ and $T=2\pi\sqrt{a^3/\mu_E}$. It can change as the other bodies perturb the orbit. Hide the guide with **T** and the probe continues along its integrated trajectory.

## How one clock handles two orbital scales

- [The solar session](../../simulation/solar.cpp) advances the ten massive bodies with velocity Verlet every 28.125 s. All use SI units. The catalogue begins at JD 2451545.0 TDB, with positions and velocities relative to the Solar System barycenter. Placement uses the last completed step at the chosen date.
- [The local integrator](../../engine/src/tracer.cpp) takes four classical fourth-order Runge–Kutta (RK4) steps of 7.03125 s each per solar step. Each RK4 step samples acceleration at the start, twice near the midpoint and at the end. During one solar step the external displacements are approximated by $\mathbf d_j(t)+\tau(\mathbf V_j-\mathbf V_E)$, then refreshed from the world. The one-day comparison below includes this approximation.
- [The viewer](../../app/spacecraft.mm) takes a temporary partial step to draw between whole states. The flight clock and live telemetry follow that sample. Only the complete states enter the next integration step. This keeps smooth playback independent of how often macOS redraws the window.
- [Replay](../../app/TIMELINE.md) uses insertion and daily checkpoints. Rewind past insertion and the craft disappears. It returns when you cross that instant again. Replacing the probe starts a new flight from the selected step and discards later history. Save first to compare both outcomes.

## Evidence and limits

**Analytic test.** With Earth alone, advance through exactly one predicted period in $N$ equal steps. Measure the Euclidean distance back to the starting point. This test chooses steps that divide the period exactly.

| Default orbit | 200 steps | 400 steps | 800 steps |
| --- | ---: | ---: | ---: |
| Position miss | 1.121182 m | 0.064748 m | 0.003880 m |
| Observed order $\log_2(e_N/e_{2N})$ from previous run | — | 4.114 | 4.061 |

The isolated solution approaches fourth-order convergence. The same check covers 200 km at 180°, 800 km at 90° and 35,786 km at 0°.

**Full model.** Start the default probe at the catalogue epoch. [SciPy DOP853](analysis/spacecraft.py) evolves all ten massive bodies and the relative probe together at its own integration stages. It computes the total acceleration of each and subtracts Earth's acceleration independently. Compare Earth-relative vectors at 25 hourly samples through 86,400 s. Tightening relative tolerance from $2\times10^{-12}$ to $4\times10^{-14}$ changed sampled positions by at most 0.000452 m. Absolute tolerances were $10^{-7}$ m and $10^{-10}$ m/s. No random initial conditions enter either test.

| World steps per day | RK4 step | Max position difference | Max velocity difference |
| ---: | ---: | ---: | ---: |
| 1,536 | 14.0625 s | 2.35261 m | 0.00265914 m/s |
| **3,072 · app** | **7.03125 s** | **0.10408 m** | **0.00011759 m/s** |
| 6,144 | 3.515625 s | 0.005173 m | 0.00000584 m/s |

The last refinement changed positions by at most 0.09891 m. These results measure numerical agreement for a one-day case. They cannot establish accuracy against a tracked satellite or over months. The model omits Earth's oblateness, atmospheric drag, radiation pressure, thrust and attitude dynamics. If a probe reaches the spherical surface, propagation stops at the first sampled point inside it. Impact time and landing dynamics remain unresolved.

### What changes if we keep only Earth?

A second control in [the one-day experiment](analysis/spacecraft.py) keeps the initial position and velocity fixed and removes all the other gravitating bodies. For a spherical Earth the exact answer is a circle. With radius $r = 6{,}778{,}137$ m, initial inclination $i=51.6°$ to the ICRF reference plane and angular rate $n=\sqrt{\mu_E/r^3}$, its Cartesian position is

$$
\mathbf r_2(t) = r(\cos nt,\;\sin nt\cos i,\;\sin nt\sin i).
$$

For each run, subtract this vector from the position in the full model **at the same instant**. A small change in orbital period can accumulate a large separation along the path. This measure is a three-dimensional distance, so it need not be a change of altitude.

| Full-model calculation | Distance from Earth-only orbit at 24 h | Largest distance at hourly samples |
| --- | ---: | ---: |
| App, 7.03125 s RK4 | 48.064 m | 49.310 m |
| Refined, 3.515625 s RK4 | 48.152 m | 49.384 m |
| Independent DOP853 | 48.156 m | 49.388 m |

The change from refining the time step is small compared with the separation caused by the other bodies. That gives us evidence for a resolved gravitational perturbation in this model. Real orbital predictions would also need Earth's nonspherical gravity, drag and other forces. The [stock KSP comparison](../../design/KSP-STUDY.md#comparing-the-flight-models-in-0351) explains why this control is relevant.

Run `ctest --test-dir Perihelion/build -R '^spacecraft_day$' -V` from the repository root after building.

**Rendering.** A warm, fixed-camera test at 1920 × 1080 advances the clock by 1/60 s per frame for 240 offscreen frames. Caching the sky and globe reduced measured 95th-percentile time from 33.91 ms to 3.44 ms. A lighting refresh still took up to 38.76 ms. The background uses sunlight direction rounded to 0.0005 per component. Only shading reads that rounded value. Live window performance during sustained camera motion has yet to be measured.

## Reproduce on macOS

From the repository root, use the [configured environment](README.md#run-on-this-mac). Each test uses local input data.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build -R spacecraft -V
Perihelion/build/render_tests craft-benchmark
open -a "$PWD/Perihelion/build/Perihelion.app" "$PWD/Perihelion/build/First-orbit.perihelion"
```

[The C++ tests](tests/spacecraft.cpp) cover the starting vectors, convergence, third-body subtraction, replay, replacement and file validation. [The Mac tests](../../app/tests/render.mm) exercise the controls and produce the sample file, `orbit-preview.png`, `spacecraft.png` and other views inside `Perihelion/build/`. Save personal flights elsewhere because the tests regenerate these files.
