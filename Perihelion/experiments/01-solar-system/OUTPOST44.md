# Perihelion 0.44 · Run a station

## Start with two docked spacecraft

From the repository root on macOS, run

```sh
open -n Perihelion/Perihelion.app --args --outpost
```

The example flies seven guided launches. Mission Control opens with two labs on Fore, a depot on Zenith and a habitat on Nadir. Crew 01 occupies Aft. Cargo 02 is still a flyable vehicle docked to the end of the depot. Save with **⌘S** before experimenting and reopen with **⌘O**.

| Try this | What to do |
| --- | --- |
| See the entire station | Select **Station → Track station**. Once the camera settles, double-click the station to inspect it. Drag to turn around it. |
| Share supplies | Choose **Balance supplies**. The station and linked ships share electrical energy and reaction control system (RCS) propellant. Linked ships also equalize active-stage main tank fill fractions when their valves and crossfeed are open. |
| Fill one ship first | Select the ship, then **Refuel selected**. Other linked ships donate main propellant. This can leave donors empty. Check the fuel column before flying away. |
| Remove a lab | From Sage Flats, open **J**, select **Station** and click **Fore** in the station card. Choose **Remove Lab**, then **Confirm removal**. The inner lab stays. The outer one is retired. |
| Fly a visitor | Select **Crew 01 → Fly spacecraft**. Press **O** to undock, **Space** if paused, then **End encounter** once clear. The other ship stays docked. |
| Change pilots | Use **Shift+J** in orbit. Pick another ship and click **Fly spacecraft**. Choose **Space center** to leave the current ship in the world and return to Sage Flats. |

Station operations require the latest point in the flight record. Finish the approach or departure before switching pilots. In a docked cockpit, press **U** to open Systems and click **Sharing power + RCS** or **Connect services** to toggle the link. A transfer through Mission Control parks the pilot and commits the new inventory at the current time. Save first to keep a copy of the preceding history.

## Add a third ship or extend an arm

1. In Mission Control select **Station → Fore**. Choose **Rocket hangar**. Leave the stock rocket and guided ascent in place. Use **Crew** for a visitor or **Survey** to deliver a third lab.
2. Press **Return** to roll out and again to launch. In orbit, **[** and **]** cycle through open ports. Press **O** to rendezvous. After velocity matching, press **Space** to fly the final approach.
3. To keep the vehicle, leave it docked and use **Shift+J → Space center**. Open **J**. Repeat on Nadir to have four visiting ships at once. Each can depart independently.
4. To keep a delivered module instead, choose **Install** after capture. Survey installs a lab, Cargo a depot and a subsequent Station payload a habitat. This retires the carrier. Start from an empty world with `--station` and follow the [first launch](ASSEMBLY43.md#build-your-own-from-the-ground) to deploy your own core.

Each of the four arms holds three positions. A ship occupies the next open tip. A third permanent module closes its arm. That gives a maximum of 12 modules, or eight modules with four visiting ships if each arm has two modules. To remove an inner module, undock any visitor there and remove the outer modules first. Removal retires hardware from the simulation. There is no independent drifting module.

## Explore Sage Flats

A regular launch opens the space center. Drag to orbit, Shift-drag or right-drag to pan, scroll or pinch to zoom around the pointer and press **R** to reset. Click any facility or press **W** for rockets, **A** for planes, **M** for tracking and **J** for Mission Control. The shuttle and sculpture run on the display clock. Looking around does not advance the mission.

The [two orbital map views](MAPS44.md) share the same target, camera framing, Earth rotation and vehicle models. Press **M** in flight to switch between the cockpit and orbital map. The cockpit keeps its own chase camera and close atmospheric detail.

## Why the center moves

A docked group has one orbit. Each vehicle keeps its own fuel and hardware. Moving propellant from one end to the other shifts the center of mass measured **from the hub**. With no external impulse, the assembly's center of mass in space must stay on the same trajectory. Perihelion moves the hub relative to that trajectory and recalculates the inertia tensor, including the off-axis terms. Removing a module changes which mass is being tracked. In that case the hub stays in place and the remaining group's center changes.

The [Mac integration test](../../app/tests/outpost.mm) starts with 52,635.33407 kg including the two visitors. The test deliberately sets one battery to 12,000 J and disables its generator. Sharing 252,000 J across three equal batteries leaves 84,000 J each. With 10,091.44898 kg main propellant and 335.972974 kg RCS propellant, the balance moved the center 0.32755 m relative to the hub. Measured total mass change was 0 kg. The inertial center position passed a 0.00001 m continuity check.

A separate branch added two more Crew flights and reached 88,795.2 kg with four docked spacecraft. A third branch delivered a lab to Fore while both original visitors stayed put. The [arm and resource study](ARMS44.md) gives the equations, controlled four-ship approaches and transfer errors.

The model assumes rigid docking, compatible propellants and instantaneous, lossless transfers for the Mission Control actions. Installed modules retain any sealed residuals. The core supplies the shared RCS reservoir and battery. Parked assemblies hold attitude between encounters. Mission file version 21 saves the installed layout once and reconstructs attached hardware from the fleet records. A ship is counted once even when selected as the pilot.

## Reproduce the local examples

From the repository root, use a fresh output directory for the film. The exporter keeps existing movies intact.

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 7 --target all flight_film
ctest --test-dir build -j 4 --output-on-failure
cmake --install build --prefix "$PWD"
codesign --verify --strict Perihelion.app
mkdir -p build/044
cd build/044
../outpost_tests pictures
../tracking_tests
../center_tests pictures
../flight_film Perihelion-0.44.mp4 --outpost
```

Open `Outpost.perihelion` for the two-ship example, `Four ships.perihelion` for a full station in Mission Control or `Docked fleet.perihelion` to take the controls immediately after the fourth capture. The movie runs 20 seconds at 24 frames per second.
