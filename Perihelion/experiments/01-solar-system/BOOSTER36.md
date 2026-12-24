# Perihelion 0.36 · Recover a rigid first stage

From the repository root on macOS, run `open -n Perihelion/Perihelion.app --args --flight`. Leave recovery enabled at zero inclination, press **Return**, then switch to the released booster with **Tab**. Watch one guided landing. Rewind, take control and try the same approach with **G** to toggle guidance and **V** to deploy the legs. The [flight guide](RECOVERY.md) covers the controls and the earlier 0.34 model.

## Why steering changes the landing point

The [stage](../../simulation/booster.hpp) inherits the mass center position, velocity, orientation quaternion and three body rates of the released fragment. Its body axes are +X toward the interstage, +Y east and +Z north at liftoff for an equatorial launch. The integration frame rotates with Earth. Launch inclination is a fixed rotation about the pad radius. The initial pad longitude is zero in this frame, and the time variable is seconds since separation. The model uses SI units and no random seed.

The [solver](../../simulation/booster.cpp) takes midpoint steps of at most 1/32 s. The three translational components use the [rotating acceleration](../../simulation/earth.hpp) including Earth's central gravity, J₂, centrifugal and Coriolis terms. Forces from drag, the grid fins and thrust add acceleration **F**/m. At each step the rocket model supplies the propellant budget and updates the center as the tanks drain.

The rotational state is a quaternion and a three-component angular velocity. A nozzle producing sideways force **F** at lever arm **r** also supplies torque **r** × **F**. For a force toward body +Y applied aft along −X, the torque points toward −Z. That force both accelerates the center and turns the nose. The controller requests torque through limited actuators. The actual attitude follows Euler's rigid-body equation.

$$
I\dot{\boldsymbol\omega}_I =
\boldsymbol\tau-\boldsymbol\omega_I\times(I\boldsymbol\omega_I).
$$

Here $I$ is the diagonal inertia of an equivalent 2.2 m radius cylinder, held fixed over a substep. The body components $\boldsymbol\omega_I$ include Earth's spin. If $Q$ rotates body vectors to launch coordinates, the spin in body components is $Q^{-1}\boldsymbol\Omega$. The solver adds that spin to the recorded relative rates before evaluating the equation. It subtracts the derivative of that spin in the turning vehicle to recover the relative angular acceleration. The quaternion update uses the midpoint relative rate and a finite rotation. Tilt, yaw and roll are readouts of that quaternion.

- Engine steering is limited to 6° of gimbal and 24°/s of travel.
- Four grid fins are represented by equivalent pairs. Airflow at each pair includes the local rotational velocity. Their forces vary with dynamic pressure and their opposite deflections supply roll torque. An empty booster can still steer in dense air.
- Opposing jets handle residual torque. A couple with arm length $b$ on each side consumes $|\tau|\Delta t/(b v_e)$ kg of the same propellant, with assumed exhaust speed 2,200 m/s. An empty stage has no powered steering in vacuum.

## Returning to the fixed pad

The equatorial target is still 621.700 km east of Sage Flats. Near apogee, an automatic, properly oriented equatorial booster can try a finite horizontal burn to shorten its ballistic range. It propagates up to four independent copies of the same flight for up to 360 s each. A zero-burn run and an upper fuel limit bracket the signed range error. Two interpolated trials can refine the cutoff mass. The real stage then flies a powered maneuver against that budget. There is no position correction. A single planning tick costs more than an ordinary dynamics step.

The entry burn protects a landing reserve. On final approach the controller uses vertical speed and clearance to request braking, then biases the horizontal velocity toward the pad if the miss falls below 450 m. It limits the requested lateral acceleration to 24% of vertical thrust acceleration. An unreachable pad, a different design or a nonzero launch inclination can result in a landing elsewhere.

The four foot centers are 4.5 m from the stage axis at 45° to the transverse axes. At first contact the speed at the lowest foot includes $\boldsymbol\omega\times\mathbf r$ relative to the center. A stage spinning at 0.75 rad/s can skid a foot at 3.375 m/s even with zero lateral speed at its center. That exceeds the 2 m/s horizontal limit. The simultaneous conditions for success are deployed legs, vertical speed at most 3 m/s in magnitude, lateral speed at most 2 m/s and tilt at most 7°. The model stops at first contact. Leg flex, subsequent bouncing, tipping, detailed fin polars and post-separation liquid slosh remain unmodelled.

## Verification

Run the [headless tests](../../simulation/tests/booster.cpp) from the repository root.

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --target booster_tests --parallel
ctest --test-dir Perihelion/build -R '^booster$' -V
```

| Check | 32 Hz | 64 Hz | 128 Hz |
| --- | ---: | ---: | ---: |
| 300 s equatorial vacuum orbit, position error | 0.414 mm | 0.103 mm | — |
| 20 s free tumble, relative inertial angular momentum error | 2.671 × 10⁻⁵ | 6.650 × 10⁻⁶ | 1.661 × 10⁻⁶ |

The equatorial orbit uses $n=\sqrt{\mu[1+1.5J_2(R/r)^2]/r^3}-\Omega$ in rotating coordinates. The second test uses an empty stage 300 km above Earth, a 38° launch plane, an off-axis initial orientation and body rates (0.45, 0.16, −0.23) rad/s. Both errors decrease approximately fourfold when the step halves, consistent with a second-order integrator.

A 350 m flat shelf isolates the guidance from the app's terrain. The separation momentum residual was 1.49 × 10⁻⁸ kg·m/s. Touchdown at T+523.625 s was 0.479 m short of the target, with vertical foot velocity −1.102 m/s, horizontal speed 0.0446 m/s and 2,602.76 kg remaining. The tests also check save and resume, manual control, aerodynamic control with an empty tank, a spinning-foot crash and independent flight after the upper vehicle aborts. These are numerical and gameplay checks. The fictitious stage has no measured flight data from which to establish real-world recovery accuracy.
