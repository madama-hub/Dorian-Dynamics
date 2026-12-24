# How a lab changes a station's handling

A 2,500 kg lab on the fore port increases the mass of a full 4,320 kg core by 58%. It increases the moment of inertia about the transverse Y axis by **358%**. The lab sits several metres from the new center of mass. A thruster must now move that lab through a wide arc to rotate the station.

## Predict a response

[Assembly](../../simulation/assembly.hpp) places the four port centers 3 m from the geometric center of the core along +X, −X, +Z and −Z. The array spars follow Y. Adding a module of length $L$ places its center another $L/2$ outward along its port axis. The sum includes the core, its active propellant and each installed payload once. Each uses the homogeneous cylinder approximation in [the rocket mass model](../../simulation/rocket.cpp) with effective radius $R=2.2$ m.

The fixed port position is $p$. The mass center in core coordinates is $c=\sum_i m_i r_i/\sum_i m_i$. The vector that carries the docking ring around the mass center is $p-c$. At angular velocity $\omega$ in the same frame, its velocity relative to that center is $\omega\times(p-c)$. [Docking](../../simulation/docking.hpp) transforms both quantities to the nonrotating Earth-relative axes to compute the closing gap and speed.

A uniform cylinder has axial inertia $mR^2/2$ and transverse inertia $m(3R^2+L^2)/12$. For a 6 m core and a 5.8 m lab, the centers are $d=3+2.9=5.9$ m apart. The parallel-axis theorem gives

$$
c_x=\frac{m_l d}{m_c+m_l},\qquad
I_{yy}=I_{yy,c}+I_{yy,l}+\frac{m_cm_l}{m_c+m_l}d^2.
$$

From rest, a constant applied torque of 1,000 N m around Y produces an initial angular acceleration of $1000/I_{yy}$. These are controlled synthetic loads with a full core and no fuel spent on approach.

| Quantity | Bare core, calculated | Fore lab, calculated | Fore lab, measured in code |
|---|---:|---:|---:|
| Mass, kg | 4,320 | 6,820 | 6,820 |
| Center X, m | 0 | 2.16276 | 2.16276 |
| Y inertia, kg m² | 18,187.2 | 83,344.87 | 83,344.87 |
| Initial angular acceleration, rad/s² | 0.05498 | 0.01200 | 0.01200 |

For several modules the solver shifts each local inertia tensor $I_i$ into the common frame about the overall mass center. Let $u_i=r_i-c$, and let $Q_i$ rotate its local axes into the common axes.

$$
I=\sum_i\left[Q_i I_i Q_i^T+m_i\left((u_i\cdot u_i)\,\mathbf{1}-u_i u_i^T\right)\right].
$$

Adding a 3,500 kg depot at +Z to the fore lab gives $I_{xz}=33{,}015.99$ kg m². From rest, applying 1,000 N m around X then produced a Z acceleration of −0.00255323 rad/s². A single scalar inertia would miss that coupling. Matching modules on both opposite ports restored a centered, diagonal tensor in the test.

## Capture and fuel

The contact solver rotates the station tensor into the arriving ship's axes using their actual relative attitude. At an inelastic latch, the two spin momenta and the relative orbital term $\mu\,d\times u$ determine the common spin. Here $d$ and $u$ are the station center's position and velocity relative to the ship and $\mu$ is their reduced mass. The solver shifts the orbit reference to the common center. It recomputes the center separation during propellant transfer so the attached docking rings remain fixed on their respective hulls.

The offset side-port test measured residuals of $1.14\times10^{-13}$ kg m/s in linear momentum and $2.91\times10^{-12}$ kg m²/s in angular momentum. Summing the two components after capture agreed with the combined tensor to $4.55\times10^{-13}$ kg m²/s. The same test pumps 20 kg across the joint, checks gap and relative speed below $10^{-10}$ in SI units and checks momentum on release.

Installation is a separate handoff. The simulation removes the launch carrier and fits the retained payload at its nominal port position. The core reserve and any sealed fuel in the module contribute at their respective cylinders. The latch check covers capture and release. It does not validate the carrier retirement model.

## Check the time step independently

A fore lab makes the idealized station an axisymmetric rigid body. In torque-free motion $\omega_x$ stays constant while $(\omega_y,\omega_z)$ rotates in body axes at the signed rate $(I_{xx}-I_{yy})\omega_x/I_{yy}$. The test starts at $(0.10,0.07,-0.04)$ rad/s and compares the numerical result to this exact solution after 30 s. The initial single midpoint update per control interval missed the $10^{-5}$ rad/s test limit at 0.25 s with a $6.11\times10^{-5}$ rad/s error. The station now takes four midpoint substeps per control interval, matching the ship.

| Control interval, s | Rotation substep, s | Rate error, rad/s | Inertial momentum error, kg m²/s |
|---:|---:|---:|---:|
| 0.2500 | 0.062500 | 3.6784 × 10⁻⁶ | 2.24 × 10⁻¹¹ |
| 0.1250 | 0.031250 | 9.1370 × 10⁻⁷ | 2.40 × 10⁻¹¹ |
| 0.0625 | 0.015625 | 2.2769 × 10⁻⁷ | 5.45 × 10⁻¹¹ |

Halving the step reduced the rate error roughly fourfold, consistent with second-order convergence. In free flight between visits the stored station attitude is held. These results concern the active encounter solver.

## Repeat on macOS

From the repository root, run the [headless tests](../../simulation/tests/assembly.cpp).

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4 --target assembly_tests docking_tests
ctest --test-dir build -V -R '^(assembly|docking)$'
```

The last four cases leave one port free on a three-module station. They start 24 m from the intended contact plane with an initial station rotation error vector of $(1.8,-1.7,1.3)$ rad. A stock upper stage at 32% fill uses its jets to close while the station turns. The local gravity gradient uses a fixed Earth-relative anchor at 400 km altitude. Results at the 0.125 s control interval follow.

| Open port | Capture, s | Ring gap, m | Station propellant spent, kg |
|---|---:|---:|---:|
| Fore | 86.250 | 0.0731 | 22.74 |
| Aft | 86.375 | 0.0841 | 22.32 |
| Zenith | 79.000 | 0.0843 | 22.43 |
| Nadir | 80.125 | 0.0810 | 24.85 |

Each row is an independent fixture with an initially full reserve. These tests exercise port targeting, angular response and the capture envelope. They omit flexible joints, separate panel mass, plume interaction, collision detection between hulls and the full orbital transfer.
