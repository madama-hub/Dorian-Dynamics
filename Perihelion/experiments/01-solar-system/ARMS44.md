# Perihelion 0.44 · Station arms, visitors and shared resources

## Where does the next vehicle dock?

The core has four arms. Each can hold three modules, or up to two modules and a spacecraft at the tip. Filling the third slot caps that arm. Four parked spacecraft are possible when every arm has a free tip. Removal works from the tip inward. Undock the visitor on that arm before removing its outer module.

[Assembly](../../simulation/assembly.hpp) numbers Fore, Aft, Zenith and Nadir from 0 to 3. The second layer adds 4 and the third adds 8 to the same arm number. This preserves first-layer positions from version 0.43. Flight saves record the fitted modules. Reopening derives each parked visitor's mass properties from its own fleet record so its fuel counts once.

In core axes the four outward unit vectors are $+X,-X,+Z,-Z$. The mounting point on an arm of direction $n$ sits at

$$
p_k = n \left(3\,\mathrm{m} + \sum_{j<k}L_j\right).
$$

A fore lab 5.8 m long followed by a depot 7.2 m long leaves the third ring at $3 + 5.8 + 7.2 = 16$ m from the geometric center. The port's lever for guidance is $p_k-c$, where $c$ is the **current** center of mass. Fuel transfers change that vector even when every ring remains fixed to its hull.

## How a parked vehicle changes rotation

The ship's modeled nose ring lies 0.24 m beyond the nominal length. Let $s$ be its local mass center, $h$ its length, and $Q$ the rotation mapping the ship's body axes into the core frame, with its nose pointing inward. Its fitted center and contribution to inertia about the joint mass center are

$$
r=p_k+Q\left(s-(h+0.24\,\mathrm{m})e_x\right),\qquad
u=r-c,\qquad
I_{ship}=Q I_s Q^T + m\big[(u\cdot u)\mathbf{1}-uu^T\big].
$$

The [rigid-body solver](../../simulation/docking.hpp) retains the full tensor, including the products of inertia of an asymmetric upper stage. The closed-form [cylinder calculation and time-step study](INERTIA43.md) still apply to the fitted modules. The new visitor test uses an independent coordinate transform. A ship pointing inward at Zenith maps $(x,y,z)$ to $(-z,-y,-x)$. For unit spin about each core axis, the test sums both bodies' spin and translational angular momenta directly. The largest disagreement with the assembled tensor was $4.67\times10^{-10}$ kg m²/s against a $10^{-7}$ kg m²/s tolerance.

During capture, the solver uses the measured relative pose. Parking seats the ship at the nominal ring orientation and holds its internal hardware state. This is a rigid docking model. It omits compliant latches, hull contact away from the rings and independently spinning components on parked ships.

## Who turns to meet whom?

A compact station with at most one module on each arm and no parked ship turns its own port toward the vehicle. With a longer arm or a parked visitor, the station damps its rotation and the incoming ship aligns to the selected port using its regular attitude controller, wheels and reaction jets. This avoids swinging an entire occupied arm across the approach. The station can still rotate if the pilot commands it manually.

Each measured case below uses eight fitted modules, two on each arm. The other three tips carry upper stages. A fourth stock upper stage with 32% main fuel starts 24 m from the selected contact plane with an initial attitude error vector of $(1.8,-1.7,1.3)$ rad. The near-field test holds the gravity reference at 400 km altitude, samples guidance every 0.125 s and takes four rotation substeps per interval. No random input is used.

| Arrival at layer 3 | Capture time, s | Ring gap, m | Ship RCS spent, kg | Core RCS spent, kg |
| --- | ---: | ---: | ---: | ---: |
| Fore | 80.250 | 0.08045 | 19.310 | 0 |
| Aft | 80.250 | 0.07940 | 19.263 | 0 |
| Zenith | 80.125 | 0.07362 | 19.163 | 0 |
| Nadir | 80.125 | 0.07338 | 19.149 | 0 |

All four cases met the existing 0.19 m capture limit. These measurements cover the controlled final approach. A full flight also spends propellant on orbital insertion and rendezvous.

## Fuel and electrical accounting

[Manifold](../../simulation/manifold.hpp) provides a one-time balancing operation for connected, docked craft. The core and each linked vessel share RCS propellant and electrical energy. Since each has a 120 kg RCS tank and 120,000 J battery, the balanced levels equal the arithmetic means. Generation and load counters retain their existing readings.

The main propellant calculation has a separate path. Both main valve and crossfeed must be open. The active stage has capacity $C_i$ and usable stock $m_i$ after excluding all higher stages. A balance gives all eligible stages the same fill fraction

$$
f=\frac{\sum_i m_i}{\sum_i C_i},\qquad m'_i=f C_i.
$$

Two active stages with 80,000 kg and 40,000 kg capacity and 72,000 kg total stock therefore receive 48,000 kg and 24,000 kg. A priority transfer sends only main propellant to the chosen ship, limited by available supply and tank space. Each donor contributes in proportion to its usable stock. The ledger records signed mass transfers separately from burns and discarded fuel.

The operation models completed pumping at the current simulation time. It assumes compatible propellants and lossless electrical transfer. A changed main stage settles its liquid distribution. The operation has no pump-rate simulation, transfer heat or fluid transients. The core's active RCS tank and battery participate directly. Residual propellant sealed in fitted modules stays with those modules.

In 1,000 cycles of equalizing four visitors with different tank capacities, followed by topping up a different ship each cycle, the largest changes in total inventory were $1.46\times10^{-11}$ kg main propellant, zero kg RCS and zero joules. The largest imbalance of signed main transfers was $1.82\times10^{-11}$ kg. The test tolerances are $10^{-7}$ kg main propellant, $10^{-9}$ kg RCS and $10^{-7}$ J. Separate checks cover disabled links, isolated tanks, higher-stage reserves and reopening a fuel ledger after consuming imported propellant.

## Reproduce the checks on macOS

From the repository root, run the [assembly](../../simulation/tests/assembly.cpp), [docking](../../simulation/tests/docking.cpp) and [manifold](../../simulation/tests/manifold.cpp) tests.

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build-arms44 -DCMAKE_BUILD_TYPE=Release
cmake --build build-arms44 --parallel 3 --target assembly_tests docking_tests manifold_tests
ctest --test-dir build-arms44 -V -R '^(assembly|docking|manifold)$'
```
