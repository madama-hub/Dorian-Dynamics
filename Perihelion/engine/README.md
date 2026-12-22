# Perihelion · Gravitational dynamics

The [Mac app](../app/README.md) and command-line experiment use the same C++20 library introduced in 0.1. It integrates two positive Newtonian point masses. [The header](include/perihelion/binary.hpp) defines the binary64 Cartesian vectors, body state, gravitational parameters in m³/s² and the independent simulation clock. [The implementation](src/binary.cpp) evaluates paired gravity and advances one fixed velocity Verlet step. Positions are in meters and velocities in m/s in a shared inertial frame.

Each instance owns its state. Read the const views after a successful step and copy them if a snapshot needs to survive a later step. Invalid inputs, coincident masses and nonfinite updates raise exceptions. The caller chooses output cadence, initial data and stopping time.

[Tests](tests/binary_tests.cpp) cover forces, invalid states, a 3D step, a singular endpoint and isolated clocks. The library has no plotting, Python or file dependencies. The full project uses Python for independent acceptance tests. See [experiment 01](../experiments/01-solar-system/README.md) for verified commands and [the walkthrough](../experiments/01-solar-system/WALKTHROUGH.md) for the equations.
