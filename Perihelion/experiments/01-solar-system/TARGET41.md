# Perihelion 0.41 · Targeting a moving station

The first launch puts a station in an orbit. While the second rocket climbs, the station keeps moving. In the stock regression the two spacecraft are already **6,714 km apart** at the second insertion. Matching the station's altitude and orbital plane would still leave the pilot with a large phase error, the angular separation along their orbits.

[The planner](../../simulation/rendezvous.cpp) chooses how long to coast and what two velocity changes to make. Both inputs are live flights at the same tick. The planner works on copies, discarding future commands on those copies for a fresh branch. Positions are Earth-relative metres in nonrotating ICRF axes. Velocities and impulses use m/s. The solar catalogue begins at JD 2451545.0 TDB. The calculations use no random samples.

## Finding a transfer

1. **Predict where the station will be.** Coast its timeline for up to 18 hours. Sample every 28.125 s and consider arrival every eight samples. Each 225 s interval maps to an exact number of ticks even if planning begins midway through a world step.
2. **Estimate flight paths.** For each arrival, the goal is the future station position plus a requested inertial offset. Each initial estimate is a Kepler ellipse through the current chaser position and that goal. The search tries zero to twelve extra turns. A longer route can save fuel because a small difference in period can accumulate a large change in phase.
3. **Rank the estimates.** The score adds 45 m/s per hour to the two estimated impulse magnitudes. A likely crossing of the station during the final step adds a 500 m/s penalty. These weights are design choices for ordering the search. Only the two actual impulses enter the fuel calculation.
4. **Fly a candidate on a copy.** Apply the proposed departure with `Timeline::pulse` and advance through the same gravity and replay code as the live ship. For a new flight this includes Earth's J₂ and differential accelerations from the other bodies. A world step uses four RK4 tracer substeps of 7.03125 s. Fractional impulses split their step.
5. **Correct the departure.** Perturb its three inertial components by 0.0001 m/s one at a time and fly again. These trials estimate a 3 × 3 Jacobian mapping small velocity changes to changes in arrival error. Newton iteration adjusts the burn using radius, transverse and plane errors. Separating radius from transverse error keeps a large timing error from appearing to be an altitude error.
6. **Match velocity.** Accept a solution when the Euclidean position error is below 1 mm and the clearance checks pass. The second impulse equals the station velocity minus the incoming velocity. Neither impulse changes position. The local docking model still has to close the stand-off, align the ports and latch.

### Why two points give an ellipse estimate

Let the two radii have lengths $r$ and $s$ and oriented separation $θ$. Write $l=p/r$, where $p$ is the semilatus rectum. The conic equation gives $e\cos ν_0=l-1$ and $e\sin ν_0=A+B l$, with $A=(1-\cos θ)/\sin θ$ and $B=(\cos θ-r/s)/\sin θ$. For elapsed time $T$ and a trial change in mean anomaly $ΔM$, the semimajor axis is $a=[μ(T/ΔM)^2]^{1/3}$. Substituting these into $e^2=1-p/a$ gives a quadratic in $l$. The larger root is tried, then the true-to-mean anomaly correction updates $ΔM$. This initial estimate makes the more expensive numerical shooting practical.

## Reproducing the measurements on macOS

From the repository root with the project's existing virtual environment, run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build-target41 -DCMAKE_BUILD_TYPE=Release
cmake --build build-target41 --target rendezvous_tests -j 4
ctest --test-dir build-target41 -V -R '^rendezvous$'
```

[The headless test](../../simulation/tests/rendezvous.cpp) launches the station module with recovery enabled, then launches the stock crew vehicle with recovery enabled from the same world clock. Insertion altitudes were 275.881 km and 338.454 km. The immediate case asks for an arrival 40 m along inertial −Z from the station centre. The delayed cases use other 40 m offsets.

| Station coast before second launch | Pilot delay after insertion | Transfer time | Two impulses combined |
|---:|---:|---:|---:|
| 0 s | 0 s | 47,025 s | 578.512 m/s |
| 28.125 s | 11.25 s | 47,025 s | 571.257 m/s |
| 225 s | 137.25 s | 46,800 s | 556.812 m/s |
| 478.125 s | 499.5 s | 41,175 s | 593.005 m/s |

In the immediate case, the two impulses were 330.157 and 248.354 m/s. A release run took 32 ms to plan. Live-clock replay reproduced the requested stand-off within 0.0046 mm and matched velocity to within 10⁻¹⁰ m/s. That measures consistency with the same numerical propagator. Repeating those commands with fixed solar source steps and 8 then 16 tracer substeps gave about **20.2 mm and 21.3 mm** of relative position error, with velocity mismatches of 0.020 and 0.021 mm/s. The refined result estimates how sensitive this flight is to numerical integration. It excludes uncertainties in thrust, tracking and atmospheric forces.

As an independent check, the test isolates the departure state in an Earth point-mass field. Vis-viva gives $a=1/(2/r-v^2/μ)$. Kepler's third law then predicts exact return to the departure position after $2π\sqrt{a^3/μ}$, about 5,960.26 s. RK4 missed closure by 3.95 mm at 800 steps and 0.242 mm at 1,600 steps. The roughly sixteenfold reduction agrees with fourth-order convergence. A separate inclined case checks a fractional departure from rewound timelines with future maneuvers still present.

## Limits

This bounded search tries up to six guesses with seven Newton iterations each. It skips nearly collinear endpoints, eccentricities of 0.5 or greater and estimated perigees below 155 km. The propagated trajectories must stay above 140 km at samples. For ordinary stand-offs the chaser also has to stay at least 20 m from the station centre along linear segments of relative motion between samples. These tests approximate clearance. They do not model hull geometry or guarantee continuous collision avoidance.

The planner assumes a coasting target and instantaneous burns, including a potentially large braking impulse at close range. It matches inertial velocity at one instant. Differential gravity will subsequently cause drift. There is no global optimality guarantee and a failed search can become feasible after coasting. Propellant accounting, player controls and port capture belong to the flight application.
