# Where we left off

**Active** · Perihelion 0.10 · Experiment 01 · 22 December 2026

**On this Mac** · Open `Perihelion/Perihelion.app`. **C** opens the Earth orbit preview or tracks the existing probe. Pick **1 / 2 / 3** for Low, Polar or High. Adjust altitude and inclination and press **Return** to fly. In flight, **Return** pauses at placement. **N** previews a replacement. Confirming replaces the flight and clears later history. **⌘S / ⌘O** save and reopen paused. **J** rewinds, **Space** plays, **F / S** change speed. **M** returns to the Earth–Moon view. **P** switches to the independent sandbox.

[Flight walkthrough](Perihelion/experiments/01-solar-system/SPACECRAFT.md) · [Controls](Perihelion/app/README.md) · [Replay](Perihelion/app/TIMELINE.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap) · [Architecture](Perihelion/engine/ARCHITECTURE.md)

**Version control** · [0.9](https://github.com/madama-hub/Dorian-Dynamics/commit/c72b4c1ec0f96b8a0dd48dcac3fd72b3d01deaf5) passed 32 tests and was pushed to main and verified under madama-hub with no coauthor trailer. 0.10 is local. Preserve the JPL archives and control data. Keep private notes, snapshots, builds and generated output out of Git.

## Repeat on the configured Mac

Start in Dorian Dynamics. Quit the running copy before installing. For another checkout use the [environment setup](Perihelion/experiments/01-solar-system/README.md#run-on-this-mac).

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel
ctest --test-dir Perihelion/build --output-on-failure -j3
ctest --test-dir Perihelion/build -R spacecraft -V
Perihelion/build/render_tests craft-benchmark
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict --verbose=2 Perihelion/Perihelion.app
open -n -a "$PWD/Perihelion/Perihelion.app" "$PWD/Perihelion/build/First-orbit.perihelion"
```

## Evidence and limits

- All 35 tests passed in both Release builds (`build` and `build/check-10`). All 37 test images and seven snapshot files matched byte for byte. The format 4 control matched 0.9 exactly. The installed 0.10.0 executable matched the build and passed signature verification.
- The installed app opened the sample flight paused at step 6,177. The live editor changed the polar preset to 810 km and 91°. Cancel restored the 400 km, 51.6° flight. Return reached insertion at 6,144, J reached Pending at 6,142 and Latest recovered 6,177. The format 5 test matched uninterrupted flight through step 93,261. Adding the probe preserved all massive states and cached accelerations exactly.
- The ten-body world retains the [0.8 inputs and limits](Perihelion/experiments/01-solar-system/LUNAR.md) with 28.125 s velocity Verlet steps. One Earth-relative test particle takes four RK4 substeps per world step. The isolated 400 km orbit closed within 3.88 mm at 800 steps per period. From JD 2451545.0 TDB, the maximum difference from a simultaneous DOP853 solution at 25 hourly samples was 0.10408 m. This checks one simulated day. No tracking data, drag, oblateness, thrust or spin model.
- At 1920 × 1080 the 240-frame offscreen test with a fixed camera gave a 3.44 ms 95th percentile and a 38.76 ms maximum. Camera motion and lighting changes require fresh shading. Sustained live window performance remains unmeasured.

## Next useful step

Try one idealized prograde velocity change. Predict the new apogee with orbital energy, compare it with the propagated state and verify replay across the burn before adding propulsion hardware.
