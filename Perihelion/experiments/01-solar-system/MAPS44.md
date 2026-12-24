# One orbital map in Perihelion 0.44.1

## From the Solar System to Sage Flats

From the repository root on macOS, run

```sh
open -n Perihelion/Perihelion.app --args --sage-flats
```

For manual navigation, open Tracking Station with **M** at the space center. Choose **Sage Flats** at the top of the map. You can also double-click Earth until it fills the view, then scroll or pinch in over the green **Sage Flats** pin. The pin disappears on the far side of the globe. The toolbar button always works and brings the camera around to the launch site.

Drag to orbit the campus, Shift-drag to pan and scroll to zoom. Select a hangar or Mission Control directly from Tracking Station. Choose **Earth orbit** or scroll back out through the clouds. During a rocket flight, **M → Sage Flats** follows the same location and keeps the flight controls available. While on the pad, select **Vehicle** twice to inspect the live launcher. The rocket by the hangar is a static display. The operational launch pad is 460 m east of the central roundabout.

## Where the map meets the terrain

[Sage Flats](../../app/spaceport.mm) is fixed on the simulated equator. The rocket pad sits on the Earth-fixed +X axis. The launch plane can change without moving the base. In the simplified spin model, the campus look-at point is

$$
\mathbf x_\mathrm{site}(t)=\mathbf x_\mathrm{Earth}(t)+
R_z(\omega t)\,(R_\mathrm{Earth}+11,\,-460,\,0)^T.
$$

Lengths are metres. The 11 m offset keeps the buildings in frame. The [rotation](../../simulation/earth.hpp) uses $\omega=7.292115\times10^{-5}$ rad/s and seconds from JD 2451545.0 TDB. The camera tracks this point even in reverse. The inertial eye and its basis are converted to local east, up and south before passing coordinates to the [terrain renderer](../../app/landscape.mm). The globe and terrain overlap between 100 and 40 km of camera altitude with the same projection. The rocket view and tracking map share a [graded surface](../../simulation/ground.cpp), runway, buildings and launch pad. The map uses the simulated Sun. The home selector keeps its own presentation lighting. Geography and buildings are procedural. The separate aircraft flight model still uses its local runway.

## How large should a planet look?

For an on-axis sphere of radius $R$ at distance $d$, the tangent ray sets the angular radius $\alpha=\arcsin(R/d)$. With map focal length $f$ in screen points, the projected **radius** is

$$
r=f\tan\alpha=\frac{fR}{\sqrt{d^2-R^2}}.
$$

At 1,280 × 800, the test projects a Jupiter-sized body 600 million km away to a diameter of 0.288965 screen points. The radius calculation agreed with the independent trigonometric expression to $2.78\times10^{-17}$ points. This is a geometric test at a chosen distance. With **Labels** on, unresolved worlds get a locator with a one-point minimum radius. Turn **Labels** off to remove that minimum. The pick area stays generous either way. The model omits telescope optics and stellar brightness.

The [navigation test](../../app/tests/tracking.mm) compared 40 ms and 20 ms display steps. It measured zero difference in final camera position. The largest projected center error during the Earth-fixed descent was 0.00001884 screen points. The camera drifted 0.00000295 m in Earth-fixed coordinates across one simulation step, below a 0.001 m tolerance. The test also checks rewind, reopening a panned camera, facility selection, both zoom directions and the live flight map.

To export a 20-second tour, from `Perihelion` with the virtual environment active and a configured Release build, run

```sh
cmake --build build --parallel 7 --target tracking_tests flight_film
mkdir -p build/0441
cd build/0441
../tracking_tests
../flight_film Sage-Flats.mp4 --surface
```

The exporter preserves existing files. Use a fresh name when repeating the movie command.

## Inspect a ship or station

From the repository root on macOS, launch the fleet example with a current build.

```sh
open -n Perihelion/Perihelion.app --args --fleet
```

In Mission Control, fly **Crew 01** and press **M**. Use **Vehicle** to follow the ship. Once the camera settles, choose **Inspect** to see its hull and the Earth below. Press **Shift-J** to return to Mission Control, return to the space center and open Tracking Station. The map follows the same ship. A double-click on a different ship follows it. A second double-click after the camera settles brings it into close view.

To see an approaching vehicle beside the station, run the same command with `--assembly`. Press **M** and double-click the station, then repeat after the camera settles. Drag to rotate and scroll to zoom. The close view leaves room for the incoming ship during final approach. A docked group has a single marker. Mission Control still lists its independently flyable visitors.

## Why the camera stays put

[The map clock](../../app/flight_map.mm) samples the solar integrator at the displayed time, including the fraction of a world step. For a spacecraft with Earth-relative position $\mathbf r$, the position on the solar map is

$$
\mathbf x_{\text{ship}}(t) = \mathbf x_{\text{Earth}}(t) + \mathbf r(t).
$$

[Tracking](../../app/tracking.mm) carries the camera's angles, distance and pan relative to its selected object. Each map can store that offset relative to its own origin. When ownership changes, the camera resolves the flight number again, so a change in fleet order cannot point it at another ship. Camera easing uses wall time and works while physics is paused.

[The close view](../../app/map_models.mm) subtracts Earth's position in double precision before projecting meshes in metres. The station marker sits at the center of mass. If its body-frame center is $\mathbf c$ and the attitude rotates vectors by $Q$, the geometric hub is at $\mathbf r_{\text{CM}}-Q\mathbf c$. This offset keeps a long arm from sliding through the hub when the mass distribution changes.

Both maps use the same call signs, projection, planetary lighting, close meshes and camera presets. The cockpit has its own chase camera and atmosphere renderer. The globe filters the same broad cloud field for orbital distances. Fine clouds, cockpit effects and the controls for flying or scrubbing time differ. Orbit guides fade when the vehicles fill the view. Their long prediction segments are unsuitable as metre-scale docking cues.

## Reproduce the comparison

From the repository root on macOS, run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build-continuum44 -DCMAKE_BUILD_TYPE=Release
cmake --build build-continuum44 --parallel 3 --target tracking_tests render_tests
ctest --test-dir build-continuum44 -R '^(continuous_tracking|lunar_map|solar_map|spacecraft_map|continuous_flight)$' --output-on-failure
```

The [tracking test](../../app/tests/tracking.mm) writes `flight-orbit.png`, `tracking-orbit.png`, `tracking-vehicle.png`, `flight-vehicle.png`, `cockpit-docking.png` and `flight-docking.png` under the build directory. The first pair compares **Keep orbit** at a fractional world tick. The second compares a parked vehicle with the resumed flight. The last two show the encounter from different cameras.

All five checks passed on the development Mac using the software renderer. The integrated tracking check also passed when run with Metal available. The first two pairs each matched exactly across the middle 1,280 × 500 pixels, including labels. The test excludes 150 rows at each edge for the different controls. The camera position check passed with a tolerance of 0.001 m. These are display consistency checks. They do not measure orbital prediction accuracy.
