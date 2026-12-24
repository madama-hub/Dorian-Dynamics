# Perihelion 0.43 · Build a station over several launches

## Try a delivery

From the repository root on macOS, run

```sh
open -n Perihelion/Perihelion.app --args --assembly
```

A lab occupies Fore and a depot occupies Zenith. The fourth launch has just matched velocity with the station. Drag to orbit the camera and scroll to zoom. Press **Space** to resume. The station turns the Nadir port toward you, then your reaction control system (RCS) closes the gap. This approach takes about 79 seconds at 1×. Use **+** and **−** to adjust speed.

When the status changes to **Docked**, choose **Install Habitat**. Mission Control opens on the updated station. Aft is still free. Choose **Rocket hangar** to launch a visitor or delivery. Save before installing with **⌘S** if you'd like to compare configurations later.

## Build your own from the ground

1. **Launch the core.** Start with `open -n Perihelion/Perihelion.app --args --station`. From a regular start, use **W** for the rocket hangar, then **S** for Station. Leave the stock stages, guidance and launch plane in place for the first flight. Press **Return** to roll out and again to launch. In a stable orbit above 140 km, press **O** to deploy the core and return to Sage Flats.
2. **Select the next port.** Open Mission Control with **J**, select the station and use the arrows or **[** and **]**. The preview turns the highlighted port toward you. Fore and Aft lie on the core's long axis. Zenith and Nadir are the two transverse ports. These names stay fixed on the vehicle as it turns.
3. **Choose a payload.** Click **Rocket hangar**, select a payload in the table below and launch again. Match the launch plane to limit the cost of the transfer. In orbit, **Shift+J** opens Mission Control. The cockpit and **M** map also let you change ports until departure.
4. **Approach.** Press **O** for the two-burn rendezvous. The transfer automatically accelerates time and pauses after velocity matching. Press **Space** for the assisted final approach. The readout shows the selected port, ring separation, closing speed and alignment. The [rendezvous guide](STATION41.md) covers manual control.
5. **Choose what stays.** Select **Install** to attach the module permanently. To take the payload away again, press **O** to undock, resume if paused, and choose **End encounter** once clear.

| Hangar payload | What stays on the station | Stock mass at launch |
| --- | --- | ---: |
| Survey | Lab | 2,500 kg |
| Cargo | Depot | 3,500 kg |
| Station after the first launch | Habitat | 4,320 kg |
| Crew | Temporary visitor | 2,000 kg |

The stock values include a full 120 kg RCS tank. Survey and Cargo use the payload mass you actually select in the hangar plus their catalogue hardware. The flown mass can be lower after thruster use.

## Read the physics

The station card always measures the **permanent station** in its core axes. X points toward Fore, Y along the arrays and Z toward Zenith. Center is the displacement from the geometric center in metres. Inertia gives the moments about X, Y and Z through the new mass center. The XZ entry measures coupling. For example, a small roll torque can also cause yaw when the loads on both axes are unequal. The cockpit chart shows the **combined stack** in the visiting vehicle's axes after capture.

The [inertia study](INERTIA43.md) derives the parallel-axis calculation and checks angular momentum and time-step error. Orbital motion remains a test-particle calculation in Earth-relative, nonrotating axes. Adding mass changes rotation and thruster response. It does not directly change gravitational acceleration.

In the stock practice flight the station started final approach at **10,300.56 kg**. Its center was 1.428 m toward Fore and 2.235 m toward Zenith. Turning toward the new arrival spent 14.01 kg of station propellant. The arriving habitat delivered 4,311.33 kg. Installation left **14,597.88 kg**, with its center 1.007 m toward Fore and 0.189 m toward Nadir. These are measurements from this simulated flight. Different port choices, launch times and RCS use change the result.

## What installation commits

A temporary visitor and station rotate as one rigid body. Installation removes the carrier and its main-stage fuel from the simulation. The payload tops up the core RCS tank to capacity where possible. Any excess stays sealed in the fitted module. The station's new center is displaced by the change in the mass-weighted centroid. Its velocity includes the rotational contribution to that displacement. The clock moves forward to the next grid boundary for the next launch. Other parked ships stay in the fleet.

The core has four fixed ports and accepts one visiting spacecraft at a time alongside installed modules. Undock or install a parked visitor before starting another approach. Leave one port open for future crew visits. Filling the fourth port completes the station. This version has no module removal or port extensions. Labs, depots and habitats have distinct shapes and physical mass properties. Science tasks, cargo operations and life support remain future work.

Installation fits the module at its nominal port pose, retires the launch stage and begins a new history. Between encounters the stored station attitude is held while its orbit advances. The model omits carrier disposal dynamics and collisions between neighboring hulls. Mission version 20 saves the layout, selected port, active capture or transfer, fleet and flight history. Prior station saves open with the original forward port selected and no permanently fitted modules.

## Reproduce the checks and movie

From the repository root, use the [Mac environment](README.md#run-on-this-mac) and run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 7 --target all flight_film
ctest --test-dir build -V -R '^(assembly|construction|station|fleet|docking|space_center)$'
mkdir -p build/043
cd build/043
../construction_tests pictures
../flight_film assembly.mp4 --assembly
```

The [construction test](../../app/tests/construction.mm) uses normal launches, transfers and captures. It checks saved flight history, cockpit and map buttons, a crew visit, a parked ship, all four attachments and refusal of an extra transfer before fuel is spent. The position and speed residuals at installation were zero at the precision of the three checked handoffs. These checks validate the change of reference point within the model.

The optional pictures run creates local practice files including `Assembly.perihelion` and `Three modules.perihelion`. The silent 20 s movie shows the approach at 6×, then four seconds of Mission Control. Choose a fresh movie filename for each export.
