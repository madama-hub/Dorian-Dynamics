# Perihelion 0.6 · One instant in the Solar System

[Mac controls](../../app/README.md) · [Archived inputs](../../worlds/solar-system/jd2451545-v1) · [Importer](../../worlds/solar-system/import_epoch.py) · [Tests](tests/epoch.py)

**For 0.8** see [the Earth–Moon study](LUNAR.md). Run `Perihelion/build/epoch01 --baseline` to inspect the historical combined entry.

**For 0.7** open the [moving Solar System](SOLAR.md), click **Start**, select **4** and press **G** to see this exact epoch. The instructions below describe the historical 0.6 map.

## An experiment in version 0.6

Open Perihelion, press **P**, then select **Earth–Moon**. The map uses the same fixed instant for all nine markers. Drag to rotate and scroll to zoom. The left column always shows distance from the Sun in astronomical units. One AU is exactly 149,597,870,700 m in [JPL's parameter table](https://ssd.jpl.nasa.gov/astro_par.html).

Try changing the origin in the lower panel from **SSB** to **Sun**. You should see the X component of the Earth–Moon position change from about −27.57 million km to −26.50 million km. The map stays in place. You just asked two different questions about the same point in space.

- **SSB** measures from the solar system barycenter, the origin used by the archived states.
- **Sun** subtracts the Sun's position and velocity at that same instant. Select the Sun itself and all six Sun-relative components become zero. Switch back to SSB and the Sun has a nonzero position and velocity.

If $\mathbf r_i$ and $\mathbf v_i$ use the SSB origin, the instantaneous Sun-relative quantities are

$$
\mathbf r_{i/\odot}=\mathbf r_i-\mathbf r_\odot,\qquad
\mathbf v_{i/\odot}=\mathbf v_i-\mathbf v_\odot.
$$

Velocity has signed components. Speed is the norm of the velocity vector. At this epoch the Earth–Moon system is about **147,101,079 km from the Sun** and has a **Sun-relative speed of 30.286 km/s**. This subtraction is for inspection. Integrating in a frame following the accelerating Sun would require accounting for that acceleration.

Press **0** for the full system, **I** for the inner planets and **R** to reset the camera. The Sun-centered grid has 0.5 AU or 10 AU increments, in the plane spanned by the Earth–Moon system's Sun-relative position and velocity. Those circles encode distances only. The enlarged colored markers can overlap in the full view. Use the list to select a crowded system. Press **Escape** to resume the previous simulation with its original camera and playback direction.

## What exactly did we import?

The archive contains a single initial condition for the next study. A position and a velocity for each mass are enough to initialize Newtonian gravity. The context determines the meaning of the numbers.

| Field | Decision |
| --- | --- |
| Epoch | JD 2451545.0 TDB, 1 January 2000 at 12:00 on the barycentric dynamical time scale |
| Origin | Solar system barycenter, NAIF ID 0, Horizons center `500@0` |
| Axes | International Celestial Reference Frame (ICRF), `REF_PLANE=FRAME`. No ecliptic rotation |
| Vectors | Geometric positions and velocities, with no light-time or stellar-aberration correction |
| Position and velocity source | [JPL Horizons](https://ssd-api.jpl.nasa.gov/doc/horizons.html), responses labeled DE441 |
| Gravity source | [JPL NAIF gm_de440.tpc](https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/gm_de440.tpc), the DE440 parameters for the selected IDs |
| Units | km and km/s from Horizons, km³/s² from the kernel. Convert to m, m/s and m³/s² once at input |
| Solver, step and seed | None for this fixed reference. No trajectory has been propagated from these data |

The position and gravity sources carry **different release labels**. We preserve both. The mass parameter $\mu=GM$ comes directly from a versioned table, avoiding the uncertainty of separately recovering a mass in kilograms. Converting a kilometer to a meter contributes a factor of $10^3$. A cubic kilometer contributes $10^9$ because $(10^3)^3=10^9$. The importer scales the original decimal strings before the final round to binary64.

The SSB is a coordinate origin, with no extra mass. A selection of nine bodies excludes smaller contributors to the original ephemeris. Its computed center of mass can differ from the SSB. Applying the synthetic editor's recentering step would silently change these input vectors.

### Which body is which?

The [NAIF ID catalogue](https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/FORTRAN/req/naif_ids.html) and the [Horizons manual](https://ssd.jpl.nasa.gov/horizons/manual.html) explain the distinction between a planet and the center of mass of its planetary system. The first column is a keyboard shortcut. The second selects the gravitational parameter.

| Key | Model ID | Horizons returned ID | Object |
| ---: | ---: | ---: | --- |
| 1 | 10 | 10 | Sun |
| 2 | 1 | 199 | Mercury system |
| 3 | 2 | 299 | Venus system |
| 4 | 3 | 3 | Earth–Moon barycenter |
| 5 | 4 | 4 | Mars system |
| 6 | 5 | 5 | Jupiter system |
| 7 | 6 | 6 | Saturn system |
| 8 | 7 | 7 | Uranus system |
| 9 | 8 | 8 | Neptune system |

The two special responses name the Mercury and Venus barycenters and report center numbers 199 and 299. Those systems have no natural satellites. The loader requires their exact returned names and numbers, and checks that the two corresponding pairs of GM values match. ID 3 already includes Earth and Moon. Its GM agrees with the sum for IDs 399 and 301 to within $10^{-9}$ km³/s². Adding either body again would double-count mass. A later Earth–Moon study must replace the combined entry.

## How to reproduce it offline

From Dorian Dynamics after [setting up the project](README.md#run-on-this-mac), run

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
Perihelion/build/epoch01 --baseline
ctest --test-dir Perihelion/build -R 'solar_' -V
```

[`sources.py`](../../worlds/solar-system/sources.py) records the request URL, UTC retrieval time, SHA-256 digest and response lines with original terminators. The files were captured on 22 December 2026 UTC. Concatenate each JSON `lines` array and encode as ASCII to recover the response bytes. No live query is made during build, tests or app use.

[`import_epoch.py`](../../worlds/solar-system/import_epoch.py) checks the source, header and single data row for every target. It enforces a closed roster and matches the archived gravity kernel. It writes `build/jd2451545.inc`. [`catalogue.cpp`](../../worlds/solar-system/catalogue.cpp) compiles the table into a read-only array. Each call to `solar::initialState()` returns an independent copy. The Mac [map](../../app/atlas.mm) and [`epoch01`](epoch.cpp) share the table. The program prints a CSV with the exact input state in SI and both sets of IDs.

To collect a separate comparison archive intentionally, choose a **new directory** and run `python3 Perihelion/worlds/solar-system/sources.py Perihelion/build/fresh-jpl`. This optional network command uses serial requests. It refuses to overwrite an existing directory. Inspect the returned metadata and preserve any new version separately. The Sun-relative control response belongs in the experiment's reference directory only.

## What passed, and how to interpret it

The [independent round-trip test](tests/epoch.py) reads the original decimal source values separately from the compiled CSV. It recovers the binary64 values, converts them back with high-precision decimal arithmetic and evaluates $\|\mathbf q_{\rm back}-\mathbf q_{\rm source}\|/\|\mathbf q_{\rm source}\|$ for each vector. The threshold is $10^{-14}$. GM uses the analogous scalar ratio.

| Maximum over nine entries | Measured relative difference |
| --- | ---: |
| Position | 7.00545 × 10⁻¹⁷ |
| Velocity | 6.41523 × 10⁻¹⁷ |
| GM | 8.62879 × 10⁻¹⁷ |

A [separate query](reference/check-3-from-sun.json) asked Horizons directly for system 3 relative to the Sun at the same epoch. Subtracting the two SSB states differed from that query by **4.37708 × 10⁻⁵ m** and **1.50212 × 10⁻¹² m/s**. This checks the coordinate arithmetic against a second query using the same ephemeris. It cannot measure the uncertainty in JPL's estimate of the actual Solar System.

The [rejection test](tests/reject_epoch.py) rejected 20 invalid inputs, including wrong units, time, origin, reference plane, IDs, an altered kernel, repeated bodies, missing masses and a second epoch. Most altered responses have freshly computed checksums so semantic errors reach the parser. The [map test](../../app/tests/render.mm) exercises selection, camera movement, both coordinate origins and isolation from a rewinding three-body run.

**Next study.** Integrate the nine masses from this one instant. Compare smaller time steps at identical dates, cross-check with a separate solver, then evaluate held-out Horizons states. Stage 5 measures conversion and metadata consistency. No later epochs have entered this catalogue.
