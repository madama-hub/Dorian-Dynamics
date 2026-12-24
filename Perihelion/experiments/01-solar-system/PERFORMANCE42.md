# Perihelion 0.42 · Measuring 1× motion

At 1× the original launch camera moved **eight times in 60 scheduled frames**. The rocket solver integrates one state every 0.125 s. Rendering this same state repeatedly held the camera still for seven or eight consecutive frames, then moved it in one jump. Increasing time compression made the effect less obvious.

In the same test, 0.42 produced **60 distinct camera movements in 60 scheduled frames**. Both versions advanced the same eight physics steps. The [motion study](MOTION42.md) explains how the display estimates a position and orientation between steps and how those estimates were checked.

## What changed

[The 3D view](../../app/landscape.mm) samples the rocket, booster, debris, entry capsule and plume at the display time. During a free docking approach it advances the target offset by relative velocity times the unconsumed fraction of the hardware step and continues rotation using the last body rate. After capture, both meshes share a rigid transform. The renderer never writes these samples back to the vehicle.

A moving camera also changes the local east, up and south axes. Rewriting thousands of [terrain vertices](../../app/world.cpp) every frame used about 0.75 ms of CPU time on this route. The renderer now keeps the mesh in the coordinate system of its current terrain patch. It subtracts planet-scale origins in double precision and applies a single translation and rotation when drawing. [Metal](../../app/gpuShaders.hpp) includes the translated origin when sampling ground textures. The same transform works in software. The geometry test compares this approach against per-vertex projection to within 0.1 micrometres for four small displacements. The existing level of detail, cloud sampling, terrain heights and resolution are unchanged.

## Measurements on the M1 Pro

The [camera test](../../app/tests/graphics.mm) runs the stock guided ascent at 1× from T+8 s to T+9 s. It uses 60 simulated callbacks spaced by 1/60 s rounded down at each absolute nanosecond boundary. A change of more than one micrometre in the local camera eye counts as motion. The ordinary regression also checks that pausing and replaying at a fractional tick return the identical camera position.

For timing, the test draws three warm-up frames and then measures each of the 60 callbacks, including simulation, scene, GPU completion and instruments drawn into an offscreen bitmap. The camera comparison runs outside the timing interval. The scene uses 1700 × 1062 pixels at both output sizes. The table gives the median of each statistic across three paired Release runs, using the same measurement routine with the 0.41 and 0.42 libraries.

| Metal output | 0.41 median | 0.42 median | 0.41 p95 | 0.42 p95 |
| --- | ---: | ---: | ---: | ---: |
| 1280 × 800 | 5.36 ms | 5.38 ms | 9.82 ms | 9.58 ms |
| 2560 × 1600 | 11.45 ms | 11.31 ms | 15.58 ms | 16.41 ms |

A 60 Hz display gives each frame 16.67 ms. The 0.42 Retina p95 varied from 15.25 to 17.49 ms. One software-only 1280 × 800 run measured 21.67 ms median and 26.05 ms p95, compared with 19.39 and 26.54 ms in 0.41. CPU fallback has more work as the scene changes every frame. In a separate Retina run during concurrent builds, the 0.42 p95 reached 28.81 ms. The main improvement is the number of distinct poses. These measurements exclude the live window compositor, scheduling delays and initial shader compilation. They cannot establish sustained on-screen FPS.

## Repeat on macOS

From the repository root, use a Terminal session with access to Metal. Confirm which backend the test reports. The timing command is optional and has no performance pass threshold.

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 5 --target graphics_tests
build/graphics_tests
for run in 1 2 3
do
  PERIHELION_PROFILE=1 build/graphics_tests cadence 2>"build/motion-$run.log"
  PERIHELION_PROFILE=1 PERIHELION_RETINA=1 build/graphics_tests cadence 2>"build/retina-$run.log"
done
PERIHELION_CPU=1 build/graphics_tests cadence
```

For a visual check, open `open -n Perihelion.app --args --flight`, set the pad to 1× and press **Return**. Watch the tower slide past the vehicle during ascent. Pause with **Space**, then resume. The smoke and rocket should freeze together.

## Live window check

From the repository root, run the installed application directly in Terminal. Keep the test window visible. This separate session flies a guided launch at 1×, skips the first six simulated seconds, warms up for two seconds and measures five seconds of completed AppKit draws. It exits automatically without updating flight recovery.

```sh
Perihelion/Perihelion.app/Contents/MacOS/Perihelion --profile-1x
```

On this Mac the live window had 2640 × 1598 backing pixels. The installed 0.42.0 build produced 301 draw intervals over 5.014 s, or **60.04 draws/s**, with a changed vehicle position on every draw. An earlier run of the development build gave 60.03 draws/s. These counts measure the application completing draws during a short launch. Physical screen presentation, longer flights and heavier scenes can differ.
