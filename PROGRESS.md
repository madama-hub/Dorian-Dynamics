# Where we left off

**Active** · Perihelion 0.34.0 · Experiment 01 · Local source and installed Mac bundle

**Published** · `git push origin main` published [0.33](https://github.com/madama-hub/Dorian-Dynamics/commit/b6296ae) and its [C++20 recorder build fix](https://github.com/madama-hub/Dorian-Dynamics/commit/0e8ec64) under the configured author without coauthor trailers. 0.34 remains local.

**Try it** · From the repository root run `open -n Perihelion/Perihelion.app --args --recovery`. Space starts the stock landing from T+490 s. Use `--flight` and Return for launch. Tab switches stages, G toggles guidance, V controls legs and M opens the full-window solar map. Double-click to focus, pinch to zoom, Shift-drag to pan. [Recovery guide](Perihelion/experiments/01-solar-system/RECOVERY.md) · [Flight rewind](Perihelion/experiments/01-solar-system/REWIND.md) · [Code map](STRUCTURE.md).

**0.34** · Recoverable stages reserve 5% of first-stage fuel. Both vehicles advance on a shared clock and survive staging, orbital insertion, save and replay in mission format 15. The shared solar map samples the flight epoch and scales zoom by distance above the surface. Streamlined controls across the space center, hangars, flight and tracking views hide secondary data until requested.

**Evidence** · Built the Release Mac app. From `Perihelion` with `.venv` active, `ctest --test-dir build -j 3 -R '^(aircraft_motion|aircraft_dynamics|space_center|continuous_tracking|lunar_map|solar_map|flight_controls|spacecraft_map|recovery|booster|stack|orbit_control|resume_write|resume_reopen|continuous_flight|snapshot_file|lab|articulation)$' --output-on-failure` passed 18/18 targeted tests. `cmake --install build --prefix "$PWD"` and `codesign --verify --strict Perihelion.app` succeeded. The [reproduction commands](Perihelion/experiments/01-solar-system/RECOVERY.md#reproduce-the-measurements) include the offscreen renders and the 32/64 Hz vacuum coast, whose errors were 0.499/0.125 mm. The integrated stock flight touched down 1.79 m from pad center at 1.109 m/s downward with 2,642 kg left. The upper stage reached a 242.48 km orbit.

**Limits and next work** · Pad 02 is calibrated to the stock equatorial trajectory. The booster uses planar translation and rate-limited attitude. Guidance brakes and cancels drift without solving for a target location. Add predicted impact and boostback targeting, then vary trajectory and reserve. Rendering ran on the CPU. Verify Metal and trackpad gestures interactively. Keep private notes, saves and generated media out of commits.
