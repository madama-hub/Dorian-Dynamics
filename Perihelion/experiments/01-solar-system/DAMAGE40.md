# Perihelion 0.40 · Heat, damage and aircraft stall

## Try a flight

Open the stock rocket with `open -n Perihelion/Perihelion.app --args --flight` from the repository root. Press **Return** to fly, **Tab** to switch after separation and **/** for data. Inspect the booster’s remaining fins. Switch back to the upper stage, enter orbit and start a capsule return. The data panel reports shield temperature in kelvin and remaining ablator in kg/m². The nominal flight is expected to survive. The headless tests deliberately damage a fin and fly a nearly bare shield.

For an aircraft, launch from the plane hangar, wait for the guided climb and use direct control to hold a large incidence. With stabilization on, the controller reduces the commanded pitch rate as the wing approaches stall. During development the old full 35°/s pitch command caused deep stall and lost the powered loop. With a taper beginning at 70% of the linear stall estimate, the stock aircraft completed the loop in 15.675 s in the motion test. Direct elevator input bypasses that limiter.

## Heat across separation

[The attached stack](PARTS36.md) retains its per-part thermal graph until staging. [The recovery model](../../simulation/damage.hpp) starts the four folded grid fins at the outgoing top tank’s skin temperature. They then exchange heat independently with a 12 m² support patch. Each fin has an effective 1 m² skin, 4,800 J/K heat capacity and a 190 W/K conductive link to the support. The two sides of each link carry opposite heat flows. Radiation, density-dependent convection and midpoint integration use the same assumptions as the ascent model.

The incident fraction of the stagnation heating proxy is $0.35+0.38s+0.30\max(0,\hat v\cdot\hat r_i)$, where $s$ is the transverse fraction of airspeed and $\hat r_i$ points toward fin $i$. The fin fails at 955 K or when the incident dynamic pressure proxy $q(0.25+\max(0,\hat v\cdot\hat r_i))$ exceeds its hot allowable. This allowable starts at 400 kPa and falls linearly from 60% of the temperature limit to a quarter of its cold strength at the limit. These values are illustrative design choices.

[The booster](../../simulation/booster.cpp) removes the failed panel’s aerodynamic force and its moment about the center. A missing panel leaves an unbalanced partner. The visual panel also disappears. Fin mass remains included in the equivalent cylinder. Detached fin fragments and their individual inertia are unresolved. The support patch represents the outgoing first stage. Other separated tanks and engine skins do not continue their full conduction graph.

In the test a deliberately imposed lateral heat pulse at 270 kW/m² for 1/16 s on four 954 K fins broke only the windward panel. In an unpowered 180 m/s descent starting at 3,500 m, the damaged and intact stages’ angular velocity vectors differed by 0.126676 rad/s after half a second under identical control input. The restored damaged stage reproduced the trajectory and angular rate exactly.

## Shield and ablation

The payload module’s skin temperature initializes the shield at orbital insertion. During active orbital flight it radiates to a constant 240 K effective bath at the 8 Hz hardware cadence. [The capsule](../../simulation/entry.cpp) uses the rotating atmosphere and the existing convective heating proxy. Let $q_{net}$ denote incident power less convection and radiation per unit area. During each 1/16 s trajectory interval, midpoint skin temperature estimates the loss terms. The model first spends net heat on the skin with areal capacity 12,000 J/(m² K). At 1,050 K excess energy consumes ablator with assumed effective latent heat 8 MJ/kg. Once exhausted, remaining energy heats the substrate. Reaching 1,480 K permanently disables parachute deployment.

The reference coating is 18 kg/m². For unit capsule drag coefficient and equal shield and projected area the bare-body ballistic coefficient is $300-(18-m_{remaining})$ kg/m². The chute area schedule remains fixed. Each RK4 interval uses its initial mass and then updates the coating. The synthetic shield neglects internal heat transport, shape recession, eclipse and explicit solar loading.

- In an exact radiative cooling check, a 900 K skin cools into a zero-kelvin bath for 120 s. Using $T^{-3}=T_0^{-3}+3\epsilon\sigma t/C$, absolute temperature errors at 8, 16 and 32 Hz were 0.00002190, 0.00000547 and 0.00000137 K. Halving the step reduced the error by about four.
- At the phase change temperature with no heat losses, 40 kJ/m² consumes 0.005 kg/m². With just 0.002 kg/m² left, the remaining 24 kJ/m² raises the substrate by exactly 2 K. Both energy checks passed.
- A synthetic 400 km, 51.6° Earth orbit at the simulation epoch starts the return with a 340 K skin. The intact capsule consumed 12.561 kg/m² and landed at 6.997 m/s on the reference sphere. Reopening while ablating gave identical final state. A second flight starting with 0.1 kg/m² breached the shield and impacted at 67.865 m/s. These are engineering scenarios without a tracked entry reference.

## Wing measurements

[Section coefficients](../../simulation/polar.hpp) now determine the load on each [main and additional panel](../../simulation/aircraft.cpp). The [Grob glide fit](AERO36.md) still gives the lift-dependent drag at low incidence. The new data concern the symmetric NACA 0012 section. Transferring a normalized stall curve and profile drag increments to a fictional finite wing is an approximation.

**Incidence.** We transcribed calibration values from [Ladson, NASA TM 4074, Table I, free transition, Mach 0.15 and Reynolds number 5.97 million](https://ntrs.nasa.gov/api/citations/19880019495/downloads/19880019495.pdf#page=8). A panel's linear lift demand includes slope, camber and flap terms. For an absolute demand $L$ and panel peak $L_{max}$, evaluate the reference section at $1.66 L/(0.107 L_{max})$ degrees. Rescale its lift to the panel peak and restore sign. The curve remains linear below 10 equivalent degrees to preserve the earlier glide calibration. The last tabulated drag point is missing after stall, so the extension uses an assumed pressure drag increment, then blends toward flat-plate lift and drag. The static model has no dynamic stall hysteresis.

**Independent check.** The [test](../../simulation/tests/damage.cpp) reserves 15 rows from [Table II, Mach 0.20 and Reynolds number 5.95 million](https://ntrs.nasa.gov/api/citations/19880019495/downloads/19880019495.pdf#page=10). For this section comparison only, use the reference slope 0.107 per degree, peak 1.66 and zero-lift drag 0.0065. RMS errors were 0.0810 in lift coefficient and 0.0388 in drag coefficient. Maximum errors of 0.3041 and 0.1463 occurred at 18° where lift breaks away more abruptly than predicted. The model is weak in that region. Numerical regression limits in the test were set after measuring the errors.

**Transonic onset.** We read approximate near-zero-normal-force drag at Reynolds number 6 million from the square markers in [Ladson and Hill, NASA TM 100527, figures 43–47](https://ntrs.nasa.gov/api/citations/19880009187/downloads/19880009187.pdf#page=142). Linear interpolation between the 0.004-wide drag grid ticks gives about 0.0080 at Mach 0.74, 0.0091 at 0.78 and 0.0179 at 0.82. The pressure drag increment uses a cubic rise between the endpoints. At the two held-out Mach numbers, 0.76 and 0.80, predicted minus estimated measured drag was +0.000055 and +0.000177. The plotted symbol width limits precision to roughly a few ten-thousandths. Above Mach 0.82 the continuation through Mach 1 is an illustrative drag bump. No measured shock location, transonic lift or supersonic validation is claimed.

## Reproduce the checks

These deterministic tests use SI units. The aircraft flies in a flat +X forward, +Y up, +Z right frame at 120 Hz. The booster uses rotating launch coordinates and the capsule uses Earth-relative ICRF axes. No random seed is needed.

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 5
ctest --test-dir build -R '^(damage|part_health|aircraft_.*|aero_flight_data|stability|lab|space_center)$' -V
```
