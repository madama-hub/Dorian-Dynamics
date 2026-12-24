# 0.36 · Heat and structural loads during ascent

An engine can stay below its temperature limit and still fail. Its mount has to carry the requested thrust with whatever strength remains at that temperature. A high heat flux also has a different effect on a thin fin and a thick tank. The model tracks both effects on the attached launch vehicle.

## What the simulation stores

[PartHealth](../../simulation/part_health.hpp) creates one thermal node per engine, tank, joint, payload module and physical copy of a radial part. The stock two-stage rocket has 11 nodes. A four-way symmetry group contributes four more. A name such as **S1 Fin 1.4** identifies stage 1, mounting group 1 and copy 4, using the original design even after staging.

The [ascent loop](../../simulation/ascent.cpp) advances the state every 0.125 simulated seconds. Acceleration and attitude are in launch and body coordinates. The body +X axis points to the nose. Each node starts at 288.15 K. The equations use SI units and have no random input. Each save or history sample stores the temperatures and mechanical load ratios, 16 bytes per part plus a 16-byte header. Earlier saves lack thermal history and start with cold skins. A stage release discards the departing nodes and reconnects the upper stage without resetting its temperatures.

## Heat balance

The [thermal solver](../../simulation/part_health.cpp) assigns each part an exposed area $A_i$ and a total skin heat capacity $C_i$. A skin temperature represents the exterior material. The fuel inventory has its own mass and slosh dynamics.

$$
C_i\,\dot T_i = A_i\left[q_i+h(T_a-T_i)+\epsilon\sigma(T_a^4-T_i^4)\right]
                   +\sum_j G_{ij}(T_j-T_i).
$$

- $q_i$ is incident power per area in W/m². Each part sees a share of the [reference heating flux](../../simulation/atmosphere.hpp). The model varies exposure with airspeed direction. A windward radial tank receives more than its opposite copy. Firing engines have an additional wall heat source proportional to throttle.
- The ambient temperature $T_a$ comes from the atmosphere model. The cooling coefficient $h=17\sqrt{\rho/1.225}$ W/(m² K) decays with density. The model uses the same temperature for an approximate radiative bath, with emissivity 0.79 and the [CODATA Stefan–Boltzmann constant](https://physics.nist.gov/cuu/pdf/wallet_2022.pdf).
- Each conductive edge transfers $G_{ij}=190$ W/K times the temperature difference. The exact same watts leave one node and enter its neighbour. Engine skins connect to the first tank, stack skins to adjacent members and radial parts to the closest tank at their mounting station.

The solver uses explicit midpoint integration, holding the mean flow and heating conditions fixed during each tick. On the first tick that reaches the declared temperature limit, the material fails. Temperature saturates at that limit.

## Structural cuts

Imagine cutting the first tank at its base. On the pad under axial thrust the wall must accelerate the mass above that cut. The force equals the specific acceleration times that mass. During a turn each component has a different acceleration. For a point at displacement $\mathbf r$ from the current mass centre, the translational acceleration gets two extra terms,

$$
\mathbf a_{\rm point} = \mathbf a_{\rm CM}
 + \boldsymbol\alpha\times\mathbf r
 + \boldsymbol\omega\times(\boldsymbol\omega\times\mathbf r).
$$

The [force pass](../../simulation/rocket.cpp) supplies the aerodynamic force on each mount and its root load. A nose-to-tail sweep adds external forces, inertial loads and their moments above each tank or interface. The sweep includes each cylinder's rotational inertia and the current fuel centres. The mount masses are treated as points for this sweep. Gravity common to the stack cancels from the internal loads.

For an equivalent thin circular section of radius $R$, thickness $t$, axial force $F_x$ and bending moment magnitude $M_b$, the model checks

$$
\sigma_{\max}=\frac{|F_x|}{2\pi R t}+\frac{M_b}{\pi R^2 t}.
$$

We use a 2.2 m radius and 250 MPa cold allowable stress. An initial 8 mm equivalent shell failed in the long-stack pitch experiment before the intended flexible joint broke. The selected 19 mm equivalent skin and stringers give about 1.5 times the section needed to carry 16.32 MN core thrust together with a 30 MN m joint moment. This is an assumed structural rating. It changes no catalog mass. The flexible joint also checks its own spring and damper moment. Fins, side mounts, engines and the payload retain separate component limits.

Cold strength holds until 60% of the part's thermal limit. A linear ramp then reduces allowable load to 25% at the limit. The largest load divided by hot allowable load identifies the critical member. A ratio of one or a thermal limit crossing triggers [breakup](../../simulation/debris.cpp). A radial failure ejects that copy. Engine failure releases the active cluster. Stack failures use the interface above the affected stage, with the payload separating for a top-stage break.

## Reproduce the checks

From the repository root on macOS, with the existing Python environment installed,

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target part_health_tests flex_tests stack_tests
ctest --test-dir Perihelion/build -R '^(part_health|flex|stack)$' -V
```

[The test](../../simulation/tests/part_health.cpp) isolates a 1,100 K engine skin with no incident heating, convection or neighbours. In a zero-kelvin radiation bath the exact solution satisfies $T(t)^{-3}=T(0)^{-3}+3\epsilon\sigma A t/C$. After 60 s the measured absolute errors were

| Thermal step | Temperature error |
| --- | ---: |
| 0.250 s | 0.00015980 K |
| 0.125 s | 0.00003990 K |
| 0.0625 s | 0.00000997 K |

Halving the step reduced error by about four, consistent with a second-order method. This isolates integration error. The material choices still need experimental calibration.

The cold first tank carried 0.090081575 of its assigned strength, within $1.4\times10^{-17}$ of an independent axial calculation. A deliberately preheated engine failed at 1,222.35 K with a load ratio of 1.313, below its 1,390 K thermal limit. A separate high-speed case brought one preheated fin to 955 K and released only that copy. Saving 100 seconds into a launch, reopening and continuing another 55 seconds through separation reproduced the state and all surviving node readings exactly.

## Scope

These are illustrative exterior skins and equivalent structural sections on attached ascent rockets. This pass does not model ablation, local buckling, plasticity, accumulated fatigue, a continuum temperature field or thermal evolution after a stage detaches. The separated booster, aircraft and return capsule keep their own flight models. Material strength and flux multipliers need independent test data before comparing real failure temperatures or times.
