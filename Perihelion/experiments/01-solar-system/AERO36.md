# Perihelion 0.36 · Checking wing drag against recorded flights

How quickly should a glider lose altitude at a specified airspeed? In a steady glide, the component of weight along the flight path balances drag. This makes a glider a useful test case because the force balance does not require estimating engine thrust.

The [wing model](../../simulation/polar.hpp) in the app now uses the curvature measured in this experiment, adjusted for each panel's aspect ratio. The [aircraft solver](../../simulation/aircraft.cpp) calls it in both flight and the stability lab. The comparison below covers a clean glider's steady glide. The fictional jets have different profiles, fuselages, controls and flight envelopes. Their stall, high-speed behaviour and handling still require separate evidence.

## Source and split

Richard H. Johnson recorded four flights of a Grob 103 Twin II in November 1982. [His report in *Soaring*, February 1983, page 37, figures 1 and 2](https://thesoaringpage.com/docs/G103%20Johnson%20Report.pdf#page=2) gives the span, test weight, wing loading and measured sink rates. These are flights of a single sailplane, N427BG, with two people aboard. The second test day had a different second crew member.

The [39 readings](reference/aero36/twin-II.csv) are manual estimates from individual symbols on the printed graph. Neither the fitted curve in the publication nor any published performance target enters the fit. Some symbols overlap or are hidden under the line. I omitted ambiguous points, so this is a subset with possible selection bias.

| Flights | Date | Points | Role |
| --- | --- | ---: | --- |
| 1 and 2 | 6 November 1982 | 16 | Fit the two coefficients |
| 3 and 4 | 13 November 1982 | 23 | Predict sink speed from airspeed alone |

The data are approximate. For example, a 4-pixel vertical reading error is about 0.009 m/s. This is a scale estimate, without a confidence interval. Flight scatter, plot distortion and airspeed uncertainty also matter.

## From speed and sink to drag

Take positive sink speed $w$ downward, airspeed $V$ along the trajectory, and glide angle $\gamma$ positive below the local horizontal. Assume a straight, steady glide in still air. Treat the plotted calibrated airspeeds and sink rates as sea-level equivalents. The chart lacks a raw altitude and density history for each point.

- The test weight is 1,234 lb, equivalent to 559.73 kg of mass. Use $g = 9.80665$ m/s² and $\rho = 1.225$ kg/m³ in the reference experiment.
- The reported loading of 6.58 lb/ft² implies $S = 17.423$ m². With $b=17.5$ m the aspect ratio $A=b^2/S$ is 17.58.
- Convert knots to m/s with $1852/3600$, feet per minute with $0.3048/60$, and pounds of mass to kg with $0.45359237$.

The vertical and horizontal components of the velocity triangle give $\sin\gamma=w/V$. Balance forces along and perpendicular to the trajectory. With weight $W=mg$ and dynamic pressure $q=\rho V^2/2$,

$$
C_L = \frac{W}{qS}\sqrt{1-(w/V)^2}, \qquad C_D = \frac{W}{qS}\frac{w}{V}.
$$

An ordinary least-squares fit of $C_D=C_{D0}+k C_L^2$ to the first day's measurements gives $C_{D0}=0.0103958$, $k=0.0252518$. This weights drag-coefficient errors equally. The predicted quantity we score separately is sink speed in m/s.

[NASA's induced drag relation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/induced-drag-coefficient/) gives the ideal elliptic contribution $1/(\pi A)$ to $k$. Subtracting it leaves $\Delta k=0.0071429$. The remainder includes all lift-dependent losses left in the observed whole-aircraft polar as well as model and measurement error. This experiment cannot isolate those causes.

## How the app applies the result

For a panel of area $S_p$, let $f = |\hat{\mathbf b} \times \hat{\mathbf v}|^2$, where the hats denote its unit span direction and the aircraft's unit velocity relative to air. Only the velocity component perpendicular to the span supplies dynamic pressure for lift. The drag law uses the same fraction.

$$
D_p = q S_p \left[C_{D0,p} + f \left(\left(\frac{1}{\pi A_p}+\Delta k\right) C_L^2 + C_{D,\mathrm{extra}}\right)\right].
$$

For the glider reference, $f=1$, the profile is 0.010396 and the additional control term is zero. In the jet model the original panel profile remains 0.018, with separate body, gear and tail terms. Flaps and post-stall flow add the existing empirical drag penalties. The main wing uses its own span and area. Each additional tapered panel uses the aspect ratio of a mirrored pair, approximating the fuselage as a reflection plane. A side-on flow loses the lift-dependent term while retaining profile drag.

**Transfer assumption.** The app reuses $\Delta k=0.007143$ across different geometries. This is an estimate, especially for short swept wings. The measurements alone cannot establish that this quantity is universal. The best next check would be a low-aspect-ratio aircraft with independent glide data. Blade interference, propulsive effects and compressibility are outside this comparison.

## What held up on the second day

The [C++ test](../../simulation/tests/aero_polar.cpp) receives only the speeds. At each speed it solves $qS C_D-W\sin\gamma=0$ by bisection. The [independent Python calculation](analysis/aero_polar.py) sets $r=W/(qS)$ and solves $k r s^2+s-(k r + C_{D0}/r)=0$ for the positive root $s=\sin\gamma$. The sink prediction is $V s$.

| Case | RMS error (m/s) | Maximum absolute error (m/s) | Mean prediction minus data (m/s) |
| --- | ---: | ---: | ---: |
| 6 Nov, calibration | 0.125 | 0.257 | +0.008 |
| 13 Nov, flight 3 | 0.093 | 0.200 | −0.012 |
| 13 Nov, flight 4 | 0.153 | 0.300 | −0.053 |
| 13 Nov, both flights | **0.126** | **0.300** | **−0.032** |
| 13 Nov, fixed efficiency control | 0.136 | 0.350 | +0.067 |

The control uses 0.35.1's fixed efficiency of 0.8 with its own whole-aircraft profile refitted on 6 November. Its larger RMS error in this small sample supports further testing. The measured scatter and single airframe limit the conclusion. The highest held-out airspeed also lies beyond the fitted range.

The maximum numerical discrepancy against the analytic root fell from 0.00507 m/s at 12 bisections to 0.00000125 m/s at 24 and below $10^{-12}$ m/s at 48. Refining this root further will not fix the flight residuals. The app integration check separately compares the first 120 Hz force evaluation with analytic panel loads for three main wings, three sideslip conditions and layouts with and without paired panels. All 18 cases agreed within $10^{-8}$ N. These checks cover an algebraic force law and its wiring. They do not measure convergence of an entire piloted trajectory. The RMS and maximum limits in the script are regression guards set after measuring the errors.

## Reproduce on macOS

From the repository root, with the [existing environment](README.md#run-on-this-mac) installed, run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel --target aero_polar_tests
ctest --test-dir build -R '^aero_flight_data$' -V
mkdir -p outputs
python3 experiments/01-solar-system/analysis/aero_polar.py build/aero_polar_tests outputs/Glide-0.36.png
```

The test is offline and deterministic. The plot is optional. For a transcription audit, the cited PDF had SHA-256 `e0e33626d72fc48a89eed8df139a0ca4f8e477c48ac8f2b5071cb18d807a89b3`. With Poppler, the crop used for pixel coordinates was

```sh
pdftoppm -f 2 -l 2 -r 440 -x 1740 -y 2480 -W 1450 -H 2025 -png -singlefile report.pdf polar
```

The origin is the upper left. The horizontal grid maps x = 478.5 and 1,147 to 40 and 100 kt. The vertical grid maps y = 1,833.5 and 721.5 to 100 and 600 ft/min. Interpolate each axis linearly. This makes the digitization inspectable without bundling the source article.
