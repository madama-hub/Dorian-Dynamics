# Two hangars and a flight map · 0.27

In 0.28 the [placement editor](WORKSHOP.md) extends these original slots and the tracking station uses a continuous camera.

From the repository root run `open -n Perihelion/Perihelion.app`. Click the building itself or the corresponding card at Sage Flats. For a direct start, append `--args --aircraft`, `--args --builder`, `--args --flight` or `--args --map`.

## First flight · What does a bigger wing buy you?

1. Press **A**. With the default wing, note the takeoff mass and stall speed. Change only the main wing from Gull to Soarer. Watch the span and the two readouts.
2. **⌘S** saves a reusable `.periplane`. **Return** takes the design to the runway. Press **Return** again to take off. Guidance pitches up as the aircraft passes 110% of its estimated stall speed and aims for 250 m altitude.
3. **W/S** adjust pitch by 1°, **A/D** adjust bank by 5°, **↑/↓** change power by 5 percentage points. **X** cuts power. Manual inputs disconnect guidance. **G** restores it. **Space** pauses. **−/+** change time acceleration.
4. **M** gives you the Earth view. Press **M** again to return to the aircraft. **⌘S** saves the flight as a `.perihelion` checkpoint. Reopen with **⌘O** and continue with **Space**. **R** resets on the runway. **Esc** leaves the flight and discards its unsaved progress.

The first estimate assumes level flight at sea level, full tanks and maximum lift. Set the lift $L = \rho v^2 S C_L / 2$ equal to the weight $mg$ and solve for speed.

$$v_\mathrm{stall} = \sqrt{\frac{2mg}{\rho S C_{L,\max}}}$$

| Wing | Aircraft mass | Area | Maximum lift coefficient | Estimated stall speed |
| --- | ---: | ---: | ---: | ---: |
| Gull | 3,260 kg | 24 m² | 1.45 | 38.73 m/s |
| Soarer | 3,410 kg | 32 m² | 1.60 | 32.66 m/s |

The new wing adds 150 kg, but area and maximum lift coefficient grow enough to reduce the required speed. Banking changes the calculation. At 60° of bank only half the lift points up, so holding altitude would raise the estimated stall speed by a factor of $\sqrt{2}$.

[Aircraft parts](../../simulation/aircraft.hpp) are fictional. The fuselage changes mass, length and drag. The wing sets span, area and lift curve. The jet determines thrust and fuel flow. The gear sets rolling resistance, drag, height and sink-speed limit. The tank sets fuel capacity and mass. The tail changes pitch response and drag. The six slots each have three choices. Each slot fixes where its part attaches.

[The solver](../../simulation/aircraft.cpp) advances a point mass at 120 Hz in a local windless frame. At takeoff +X points down the runway, +Y up, +Z right. Position uses metres and velocity uses m/s. Each step computes thrust, dynamic pressure, lift, drag and runway reaction, then integrates with constant acceleration over that step. Gravity is 9.81 m/s². Density starts at 1.225 kg/m³ and falls exponentially with a 7,800 m scale height. Bank tilts lift and turns the track. Pitch and bank follow rate-limited commands. The runway is 2,200 m by 60 m. A touchdown must be on the runway and within limits for sink speed, lateral speed, total speed, bank and pitch. The buildings are scenery. This local model has no rigid-body moments, world-scale aircraft travel, steering on the ground or aircraft-to-orbit transition.

## Second flight · When does a launch become an orbit?

Press **W** at the space center. The rocket hangar supports one to four stages. Select a stage, one of four engines and one of four tank types, then set the quantities. The three top modules change geometry and the carried mass. Crew preserves the original stack, Survey adds 500 kg and Cargo adds 1,500 kg. The payload control adds a separate adjustable mass. The same capsule return model applies to all three. Scientific instruments, crews and cargo deployment remain future work.

Try switching from Crew to Cargo without changing the engine. Lift-off thrust divided by weight falls. The module travels with each stage, so that extra mass also lowers every stage's ideal velocity change. [The calculations](../../simulation/rocket.cpp) use $\Delta v = v_e\ln(m_\mathrm{wet}/m_\mathrm{burnout})$. The dry stage is still attached at burnout. Its dry mass drops out when the next stage begins.

Press **Return** for the pad and again for ignition. Use **M** during powered ascent. The blue curve shows the ascent already flown. The gold curve answers a narrower question. Where would the current velocity carry the vehicle if only Earth's gravity acted from this instant onward?

[The map](../../app/flight_map.mm) takes the live position and velocity relative to Earth. It draws the corresponding Kepler orbit, stopping at a sphere if the vehicle would hit Earth. A negative perigee means that the mathematical curve passes below the surface. The rocket can still achieve orbit by continuing to accelerate. The guide excludes future thrust, lift, drag, terrain and other bodies. For local aircraft and hops, the position and velocity are projected onto the sphere. The live flight continues with its own forces while you look at the map.

Once the default rocket reaches orbit, check that perigee is above the surface. Press **M** to return to the vehicle. **K** accepts the flight on the solar timeline, where **J** rewinds. **B** accepts it and opens maneuver planning. **Esc** in the external view discards a provisional launch. Keep a named checkpoint before replacing a flight.

## Reproduce the checks

After [building](../../README.md#build-and-test-on-this-mac), run from `Perihelion/` on the Mac.

```sh
source .venv/bin/activate
cmake --build build --parallel --target aircraft_tests center_tests
ctest --test-dir build -R '^(aircraft_dynamics|space_center)$' -V
```

[Aircraft checks](../../simulation/tests/aircraft.cpp) compare the first runway step against thrust minus rolling resistance. The velocity difference was $6.94 \times 10^{-18}$ m/s. They also cover bank direction, touchdown on and off the runway and resuming with different timing between frames. [Interface checks](../../app/tests/center.mm) exercise the building and card targets, both designs, aircraft takeoff, saving and continuing, ignition from the map, saving in ascent, crossing insertion while watching the map and accepting the result. PNGs go into the test working directory.

To check step sensitivity, this temporary build changes only the aircraft tick frequency. Run in `Perihelion/`. The app and its checkpoint format stay unchanged.

```sh
mkdir -p build/plane-step
cp simulation/aircraft.cpp build/plane-step/
cat >build/plane-step/sample.cpp <<'CPP'
#include "aircraft.hpp"
#include <iostream>
#include <iomanip>
int main() {
    solar::PlaneFlight f;
    f.launch();
    f.advance(std::chrono::seconds(30));
    std::cout << std::setprecision(11) << f.hz << " Hz: " << f.x << " m forward, "
              << f.y << " m high, " << f.speed() << " m/s\n";
}
CPP
for hz in 120 240 480; do
    sed "s/int hz=120/int hz=$hz/" simulation/aircraft.hpp > build/plane-step/aircraft.hpp
    clang++ -std=c++20 -O2 -Isimulation -Iengine/include build/plane-step/{aircraft,sample}.cpp -o build/plane-step/sample && build/plane-step/sample
done
```

| Frequency | Distance down runway axis at 30 s | Altitude | Speed |
| ---: | ---: | ---: | ---: |
| 120 Hz | 1,428.2445 m | 145.6301 m | 72.5378 m/s |
| 240 Hz | 1,428.1543 m | 145.6313 m | 72.5356 m/s |
| 480 Hz | 1,428.1093 m | 145.6319 m | 72.5346 m/s |

The differences in forward distance fell from 9.02 cm to 4.50 cm as the step halved. This checks sensitivity for one guided takeoff. It says nothing about agreement with a real aircraft.
