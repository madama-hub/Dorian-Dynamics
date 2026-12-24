# 0.45 · How long can a joint carry an overload?

Try a brief pull on the stick, then release it. A wing can unload before a modest overload breaks it. Hold the pull at higher speed and it can still fail. The same principle applies to radial rocket parts. Interstages also bend farther under the same torque.

## What we learned from the installed game

The [local KSP study](../../design/KSP-STUDY.md) identifies the stock Steam build as 1.12.5. Its `Physics.cfg` lines 87–90 separate force and torque settings for ordinary and rigid joints. Line 99 exposes a rigid attachment option in the editor. In a scan of 359 configuration files below `GameData/Squad/Parts`, 126 files gave explicit numeric values for both breaking force and breaking torque. Four of those files gave different numbers for the two. A separate impact tolerance appeared in 357 files. This is a count of files, some of which contain multiple definitions.

That evidence suggests separate checks for transmitted force, moment and impacts. The files leave the effective stiffness, solver, failure timing and unit conversions undetermined. All numerical ratings and time constants below are Perihelion design choices. We have no measured KSP response curve or real hardware calibration.

## What changed in flight

**Interstages.** The [ascent solver](../../simulation/ascent.cpp) advances pitch and yaw hinges at 64 Hz. A single hinge obeys

$$I\ddot\theta+2\zeta\sqrt{kI}\,\dot\theta+k\theta=M.$$

Several hinges share inertia and use implicit midpoint integration. We reduced $k$ from 300 to 240 MN·m/rad and raised the damping ratio from 0.16 to 0.22. At rest $\theta=M/k$, so a given moment produces 25% more bend. The extra damping reduces ringing. The resultant spring and damper moment still has a 30 MN·m limit.

**Attachments.** The [rocket](../../simulation/rocket.cpp) and [plane](../../simulation/aircraft.cpp) compare the larger of two dimensionless demands, $d=\max(\lVert F\rVert/F_{\max},\lVert M\rVert/M_{\max})$. A short bracket carrying a large force can fail even with little bending. The mount calculation subtracts the part's mass times the common translational acceleration from its external loads. A longer bracket increases the moment arm.

| Attachment | Nominal force | Nominal moment |
|---|---:|---:|
| Rocket fin | 250 kN | 420 kN·m |
| Side booster or tank | 2,400 kN | 5,500 kN·m |
| Added aircraft part | 55 kN | 35 kN·m |

**Transient loads.** Each symmetry copy has its own response. The two main wing roots, tail and airframe also have independent responses to their existing bending or acceleration criteria. [Part health](../../simulation/part_health.cpp) applies temperature-dependent strength to rocket demand. For a held demand, [the response function](../../simulation/controls.hpp) solves $\tau\dot r=d-r$ exactly over one step,

$$r_{n+1}=r_n+(d-r_n)(1-e^{-\Delta t/\tau}).$$

A member breaks at $r\ge1$. Unloading lets $r$ decay. Demand of 1.6 or higher ruptures the member on the first sample. Aircraft use $\tau=55$ ms at 120 Hz and radial rocket parts use 180 ms at 8 Hz. Static lab probes report the steady demand. They leave live flight history untouched. The interstage model already has its own dynamics. Engine, shell, direct thermal, collision and wheel limits remain immediate.

Aircraft flight record v7 saves all response values. Earlier plane records initialize those values to zero. Rocket records reuse each part's stored load ratio. Surviving mounts retain it during staging. A released rocket part follows its debris trajectory. Aircraft structural failure still ends the flight. The model omits permanent deformation, fatigue, detailed wing flex and the subsequent flight of a damaged plane.

## Measurements

These are deterministic local headless runs. Time starts at the beginning of each test and all times are simulated seconds. The stock plane started 250 m above the runway in horizontal flow with a 7° nose-up attitude, throttle closed, attitude hold on. It was free to change speed and incidence. At 120 m/s the earlier model failed on the first tick. The independent *steady sea-level* calculation at the same speed and angle gives 216.682 kN·m at each main root, or 1.05699 times nominal.

| Initial speed | Observed 0.45 flight |
|---|---|
| 120 m/s | Peak response 0.764694, falling to 0.237747 at 1 s |
| 145 m/s | Wing failure after 10 ticks, 0.08333 s. A save at 0.050 s reopened and gave identical final bytes. |
| 160 m/s | Immediate failure at the first tick, 0.00833 s |

In the three-stage rocket test, a 45° command at 5 s broke the interstage at 12.750 s with 4.249° of bend. The 0.44.1 run broke at 12.375 s with 3.634°. The long fin test commanded 34° at 46 s. Separation moved from 47.250 to 47.375 s. Rocket times are reported on the 8 Hz translation clock.

The following comparisons check the implementation against analytical predictions.

- A held 12 MN·m torque predicts 0.05 rad at equilibrium. The measured absolute error after 24 s was $9.91\times10^{-15}$ rad. For a 1 MN·m sinusoid at 4 rad/s with inertia $8\times10^6$ kg·m², the angle errors after one second were $1.69\times10^{-6}$, $4.20\times10^{-7}$ and $1.05\times10^{-7}$ rad at 32, 64 and 128 Hz.
- A booster fitted at 1 m and 3 m offsets gave the predicted force-limited and moment-limited ratios respectively. Both absolute errors were zero at machine precision.
- For $d=1.25$ from rest, $\tau=0.18$ s gives a crossing at $-\tau\ln(1-1/d)=0.289698824$ s. The first failing samples were 0.375, 0.3125, 0.3125 and 0.296875 s at 8, 16, 32 and 64 Hz. Peak response error at sample times was $2.23\times10^{-16}$ or less. Event timing still has up to one tick of uncertainty.

## Reproduce on macOS

From the repository root with the existing environment, run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build-structure45 -DCMAKE_BUILD_TYPE=Release
cmake --build build-structure45 --parallel 3 --target flex_tests stack_tests \
  part_health_tests aircraft_controls_tests rocket_controls_tests rocket_forces_tests debris_tests
ctest --test-dir build-structure45 -V -R '^(flex|stack|part_health|aircraft_controls|rocket_controls|rocket_forces|debris)$'
```
