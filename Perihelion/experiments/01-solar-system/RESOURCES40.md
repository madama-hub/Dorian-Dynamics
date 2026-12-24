# Perihelion 0.40 · Where the fuel and electricity go

## Fly a feed interruption

From the repository root on macOS, run `open -n Perihelion/Perihelion.app --args --flight`.

1. Press **U** on the launchpad. Leave the main valve open. Click **Crossfeed** to isolate the aft tank, then switch the generator off. Use the arrows in the panel to inspect each tank.
2. Launch with **Return**. At 50 simulated seconds the engines stop. The aft tank is dry. The two remaining first-stage tanks still carry 200,000 kg between them. The available reading falls to zero.
3. Reopen crossfeed while the rocket is climbing. The engine can draw from the other tanks immediately. Close the main valve to cut off the whole cluster and reopen it to resume. Switch the generator back on before draining the battery.
4. Save with **⌘S** or rewind to just before cutoff. A different valve command creates a new future. The original guided pitch program is time-based, so a long cutoff can spoil the mission.

## Fuel connections

[Resources](../../simulation/resources.hpp) routes each active stage's tanks to its common engine inlet. Each stage has separate valve settings. Firing engines share the same synthetic propellant, including the side boosters. The nose module has its own supply of reaction-control propellant.

```text
forward core tanks ─┐
                    ├─ crossfeed valve ─┐
radial tanks ───────┘                   ├─ main valve ─ engine cluster
aft core tank ──────────────────────────┘
```

With both valves open the core and radial tanks supply propellant in proportion to installed capacity. The forward core tanks drain first and the radial tanks share a common fill fraction. If a branch empties within a step the other branch supplies the remaining demand. Tanks above an unbroken interstage are isolated. A protected first-stage recovery reserve remains attached to the spent booster. Valve isolation can leave usable propellant stranded. That condition alone cannot trigger automatic separation.

For a requested thrust $F$, effective exhaust speed $v_e$ and physical step $h$, the maximum delivery is

$$
m_{\rm used}=\min\left(\frac{Fh}{v_e},m_{\rm reachable}\right).
$$

[Ascent](../../simulation/ascent.cpp) limits thrust to $m_{\rm used}v_e/h$. This preserves impulse on a partly fueled tick under constant exhaust speed. The trajectory uses the average thrust over that tick. A cutoff inside a tick therefore has a small position error. The [mass model](../../simulation/rocket.cpp) recomputes liquid centers, inertia, slosh and attachment loads from the actual bank distribution. Opening a valve does not redistribute the stored liquid. At separation the outgoing fuel leaves once along with the physical stage. The attached vehicle retains its charge and starts with the new stage's valves open.

## Battery and generation

The capsule holds 120,000 J, about 33 Wh. The generator switch controls both a 750 W auxiliary source and an alternator rated at 1,200 W per unit of sea-level thrust fraction. Avionics demand 320 W. Enabled wheels add 280 W, enabled RCS adds 100 W, and a firing engine adds 150 W for its controls. These are illustrative subsystem budgets. They omit generator fuel, conversion losses, battery voltage and torque-dependent motor efficiency.

For generation $P_g$, requested load $P_d$, current energy $E$ and interval $h$, served energy is $S=\min(P_d h,E+P_g h)$. Stored energy becomes $\min(E_{\max}, E+P_g h-S)$. Extra supply is curtailed. An actuator receives only the powered fraction $S/(P_d h)$ of its requested interval. Reaction wheels still carry their angular momentum after power loss. An empty battery with the generator off prevents steering, RCS firing and orbital insertion. Main thrust is mechanically sustained and the last nozzle angle is held. Restarting generation restores control. The capsule carries the battery into orbit, where a linked service module can also supply charge and RCS propellant.

## Reference checks

[The resource test](../../simulation/tests/resources.cpp) starts the stock rocket at rest in the rotating launch frame, at time zero with no random input. The [ascent model](PHYSICS36.md) uses SI units, midpoint translation at 8 Hz and attitude and electrical updates at 64 Hz. The screen refresh rate has no role in the balances.

- **Prediction.** A 6 MN cluster with 3,000 m/s effective exhaust speed consumes 2,000 kg/s. The pressure correction multiplies thrust and exhaust speed together. One 100,000 kg tank lasts 50 s. With the generator off and RCS disabled, electrical demand is 750 W during thrust and 600 W afterwards. After 64 s the expected energy is $120000-750(50)-600(14)=74100$ J.
- **Measured.** One wall second at 64× matched 64 seconds of 1× playback. The engine stopped at 50 s. At 64 s there were 200,000 kg isolated, 74,100 J in the battery and a 29.7348 m center-of-mass station above the vehicle base. The test reopens the feed, closes and reopens the main valve and stages at 79 s with 180,000 kg still on the departing stage. At 84 s the observed residuals were 0 kg and 0 J in double precision. The restored flight serialized identically to the uninterrupted one.
- **Independent event timing.** An isolated 5 kg source delivering 3 kg/s empties after $5/3$ s. A separate 50 J battery supplying 47 W while receiving 17 W reaches zero at the same instant. Over 4 s the load receives 118 J and lacks 70 J. With steps of 4, 0.5 and 0.0625 s, the absolute errors in equivalent burn duration and delivered energy were 0 s and 0 J in the run. This checks exact resource integrals for piecewise constant inputs. It does not establish zero trajectory error.
- **Additional checks.** A symmetric pair of radial tanks stayed balanced as the active core drained. A power-limited, saturated wheel delivered half its full impulse with half an interval funded. An unpowered rocket retained main thrust while the gimbal, wheels and RCS lost authority. Generation restored control.

The fuel balance counts main propellant burned, transferred to detached stages at separation and still attached. The electrical balance counts initial plus generated energy against charge, supplied energy and curtailed surplus. Docking introduces transfers across vehicle boundaries. Both vehicles must then be included in the balance.

## Reproduce

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 3 --target resources_tests stack_tests
ctest --test-dir build -R '^(resources|stack)$' -V
```

This model uses ideal valves and negligible line volume. There are no pressure transients, separate fuel and oxidizer species, pump cavitation, individual engine inlet failures or user-routed plumbing. The detached booster's fuel model takes over its remaining propellant as a single supply.
