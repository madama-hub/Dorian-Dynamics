# 0.35.1 · Light, terrain and time per frame

## Fly the same mission

From the repository root on a Mac with the application installed, run

```sh
open -n Perihelion/Perihelion.app --args --flight
```

Press **Return** to ignite. Use the backtick key to hide the instruments. Drag around the vehicle, then use **M** to see it on the solar map. At T+142.5 s in the stock ascent, the first stage separates. Use **Tab** to change vehicles. The [landing guide](RECOVERY.md) explains the reserve and how to fly both stages.

The horizon in the Spaceflight Simulator 2 Graphics Demo was a visual reference. The geometry, shading, lighting, clouds, landscape and markings here are original. The renderer runs offline. No demo files, game engine installation or external textures are needed.

## How a frame is drawn

**1. Keep metre-scale details close to the origin.** [landscape.mm](../../app/landscape.mm) subtracts the observer's origin from planet-scale positions in double precision. It then projects differences on the local east, up and south axes. Metal receives the camera-relative result as floats. A leg or a panel can move by centimetres even when Earth is millions of metres from the coordinate origin. Near the pad, the camera samples the terrain between the engine and the eye. A ridge protruding by `D` metres at fraction `t` along the line calls for raising the eye by `D/t`.

**2. Spend geometry where it changes the picture.** [world.cpp](../../app/world.cpp) subdivides cube faces near the observer. Above Earth, distant ridges seen through long paths in haze receive fewer triangles. Nearby views can reuse the subdivision. The renderer transforms the original vertices into the current frame at each move so a cached mesh stays attached to the planet. A test moving the observer back and forth inside one cache cell measured a maximum displacement of `9.31 × 10⁻¹⁰ m` for one reconstructed vertex. This tests the coordinate transform only. It cannot establish the accuracy of the terrain model. The campus grades its ground before adding trees. A 64 × 64 grid indexes visible triangles in 12 m cells near the observer. Barycentric interpolation of the triangle under each root keeps plants and rocks on the displayed surface. Flight contact still uses the original height function.

Broadleaf trees, tiered conifers, scrub, stones and bark have distinct material tags. A leaf shader opens gaps at the silhouette, with mip filtering to remove subpixel holes. Separating this pass lets the GPU reject opaque surfaces hidden behind other geometry early. The terrain shader projects rock and soil detail from three directions. It removes the component of the texture gradient parallel to the surface normal, so the resulting change in lighting follows the slope. The normal perturbation has no influence on forces.

**3. Light the geometry.** [gpu.mm](../../app/gpu.mm) submits the opaque geometry once and reuses the triangle buffers for a depth pass from the Sun and a color pass from the observer. A 1536 × 1536 depth image covers a local region around the subject. [gpuShaders.hpp](../../app/gpuShaders.hpp) compares each visible surface with nearby samples of that depth to soften the shadow boundary. A finish tag in the spare byte of each opaque part color selects paint, brushed or polished metal, tinted glazing, matte material or a lamp. RGB alone cannot distinguish gray metal from gray paint. The [finish helpers](../../app/finishes.hpp) keep the choice explicit. The exhaust and dust batches still use their high byte for opacity.

Direct lighting uses a GGX microfacet distribution, Smith masking and Schlick Fresnel reflectance. Roughness spreads a highlight over more viewing angles. Bare metal tints the reflection and has no diffuse term. The indirect sky, ground bounce and hangar lights are approximations. The shader approximates linear light by squaring display RGB, compresses bright highlights, then takes a square root before output. The material parameters are artistic choices. A second light near a live nozzle illuminates nearby panels and ground. [effects.cpp](../../app/effects.cpp) evaluates plume expansion and particle ages from simulated seconds, so pausing also freezes the plume.

**4. Fly through the cloud layer.** In [skyShaders.hpp](../../app/skyShaders.hpp) the base is 3,900 m and the top is 7,500 m above the spherical datum. With eye vector `e` measured from Earth's center and unit ray `d`, solve `|e + t d|² = (R + H)²` for both heights. For camera altitude `h`, the quadratic's constant term factors as `(h − H)(2R + h + H)`. This avoids subtracting two almost equal squared radii near a boundary. The first visible interval begins at the eye when the observer is inside the layer.

A 128³ single-channel volume contains four scales of cellular noise. Metal builds it once per renderer, about 2 MiB of texels. The larger weather field comes from [weather.cpp](../../app/weather.cpp). Both fields use planet-fixed coordinates. For a step of length `ds` in metres with dimensionless density `ρ`, the shader uses the Beer–Lambert law

```text
α = 1 − exp(−0.0021 ρ ds)
added light = T α L
remaining transmission = T (1 − α)
```

Here `T` starts at one, and `L` is the sky and sunlight estimated at that point. A second density sample toward the Sun gives the illuminated side of a billow. A ground ray toward the Sun estimates broad shadows. The fixed sample offsets and spatial filtering reduce bands and avoid dependence on old frames during rewind.

The pass uses half the scene width and height. It takes 11 samples on a typical ray, 20 at grazing angles and 6 for distant views. Marching stops once opacity exceeds 98.5%. The visible segment is capped at 31.5 km, and the extinction length per step at 1.6 km. These rendering approximations limit cost and suppress aliasing on long chords. The [software path](../../app/weather.cpp) uses one shell at 5,700 m, simpler shading and planar shadows. The [orbital chart](../../app/spheres.cpp) uses its own filtered cloud patterns, so individual clouds can differ from the chase view.

**5. Hand the frame to macOS.** The GPU extracts highlights at one sixteenth of the scene pixel count. It then combines the glow, contrast curve and instrument gradients while resolving to the output size. The instrument graphics stay sharp because AppKit draws those last. A pool of three buffers handles normal reuse. A queued image keeps its buffer alive. If all three are in use, the next frame gets its own buffer. [graphics.mm](../../app/tests/graphics.mm) retains four images of different sizes and checks that the first one's bytes remain unchanged.

## 0.35.1 measurements on the M1 Pro

These runs paired the two local Release builds on the same Mac. Each pair used the same route, camera, scene resolution, instrument overlay and bitmap sizes as the 0.35 test below. The table gives the median of three runs of 32 moving frames after two warm-ups. Each row uses a 1700 × 1062 scene. The 2× result resolves that scene to a larger bitmap and draws instruments at the output resolution.

| Output | 0.35 median | 0.35.1 median | 0.35 p95 | 0.35.1 p95 |
| --- | ---: | ---: | ---: | ---: |
| 1280 × 800 | 8.62 ms | 10.12 ms | 11.64 ms | 14.98 ms |
| 2560 × 1600 | 15.69 ms | 15.78 ms | 17.78 ms | 19.55 ms |

The 1× median rose by 1.50 ms. The two sets of 2× medians overlap across the individual runs. The 2× 95th percentile still exceeds 16.67 ms. Repeating a short benchmark gives different values, as the earlier 0.35 measurements illustrate. These are offscreen timings. Interactive window presentation and input latency remain unmeasured.

**Movie profile.** The 29-second film has 696 frames. With the first frame excluded for setup, the sum of preparation, draw and bitmap presentation took 7.96 ms median and 10.75 ms p95. The GPU interval within the draw took 1.67 ms median. This is a separate, instrument-free route with a retimed clock. These intervals exclude movie encoding, simulation advance outside the renderer and window compositing. The log records camera height for each frame.

**Checks.** The Metal test renders the same cylinder with identical RGB and different finishes, then compares the output. It tests a seeded patch from below, inside and above the cloud layer, and checks for clear views outward at both boundaries. The inside shot is identical byte for byte after moving the camera away and returning. The test samples a cloudy sightline at 4,375 m. The zenith above the same location at the layer midpoint can be clear.

## Earlier 0.35 measurements on the M1 Pro

These are Release builds of [0.34](https://github.com/madama-hub/Dorian-Dynamics/commit/370cfa1) and the local 0.35 source. Each run of [continuousFlight](../../app/tests/render.mm) advances a guided ascent by 250 ms of input time per frame at 4×. The test discards two warm-up frames and records 32 moving frames. The table gives the median of three runs for each statistic. Each pair used the same 1280 × 800 point viewport, camera resolution budget, stock vehicle and instrument overlay. The 2× baseline used the 0.34 rendering library with the higher-density bitmap test harness.

| Bitmap output | 0.34 median | 0.35 median | Less time per frame | 0.34 p95 | 0.35 p95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1280 × 800 | 23.40 ms | 8.79 ms | 62.4% | 26.83 ms | 12.53 ms |
| 2560 × 1600 | 51.78 ms | 15.12 ms | 70.8% | 56.17 ms | 18.11 ms |

The 3D scene target was 1700 × 1062 in both cases. The 2× run measures resolving to a Retina-sized image plus native-resolution instruments. The timings include simulation, geometry, GPU completion and drawing into an offscreen AppKit bitmap. A 60 Hz display has about 16.67 ms per frame. The 2× median fits that budget, while the 95th percentile exceeds it. Window compositing, input lag, shader compilation at startup and sustained performance during long flights have separate costs. A single software-only 1280 × 800 run measured 25.51 ms median and 35.35 ms p95.

The full suite passed 61 checks after five stale fixtures were corrected. The map tests now click the visible controls. The aircraft tests isolate external torque from fuel angular momentum and account for the difference between compressed and extended struts. Legacy reader tests now use the historical record lengths. The 0.34 physics solver and save schemas are unchanged.

## Reproduce the results

Use the [Mac environment](README.md#run-on-this-mac) from the root of the repository.

```sh
source Perihelion/.venv/bin/activate
cd Perihelion
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build -j 4 --output-on-failure
cmake --build build --target flight_film
cmake --install build --prefix "$PWD"
codesign --verify --strict Perihelion.app
mkdir -p build/graphics
cd build/graphics
../graphics_tests pictures
../center_tests
../recovery_tests pictures
for run in 1 2 3
do
  ../render_tests continuous
  PERIHELION_RETINA=1 ../render_tests continuous
done
PERIHELION_PROFILE=1 ../render_tests continuous
PERIHELION_CPU=1 ../render_tests continuous
PERIHELION_PROFILE=1 ../flight_film Perihelion-0.35.1.mp4 2>movie-profile.log
```

Use a Metal-capable session. The benchmark prints its backend. The profiling option reports preparation, draw time including GPU completion, the GPU interval within that draw and bitmap presentation. These exclude the later instrument drawing. The CPU run writes over the continuous-flight stills in the current directory. The film command requires a fresh filename and records a silent, 696-frame flight at 24 fps with a retimed mission clock.

## What remains approximate

Earth's geography and cloud density are illustrative. Fixed sampling can leave grain at shallow angles. Single-probe illumination misses multiple scattering. The view past the ground is composited in layers, so distant peaks or structures intersecting clouds can have incorrect occlusion. Trees fade by 370 m and low scrub by 167 m. The shadows cover nearby hardware and foliage. No measured reflectance data are used. The improved plume is a rendering effect. It contributes no extra thrust, heating or force to the stage. A useful next experiment is a sustained interactive capture through cloud crossing, staging and landing with frame-time percentiles by flight phase.
