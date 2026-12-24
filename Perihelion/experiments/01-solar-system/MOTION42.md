# Perihelion 0.42 · Why 1× launch looked like eight frames per second

The ascent solver commits a new vehicle state every 125 ms of simulation time. At 1× that gives exactly eight new positions per wall second. Even when the Mac draws 60 images in that second, drawing only the last committed position repeats it for seven or eight consecutive frames. At 4× the same solver produces 32 positions per wall second, which explains why this problem was especially visible at 1×. Rendering time is a separate limit.

## Two clocks, one trajectory

[Ascent](../../simulation/ascent.cpp) already carries the unconsumed portion of the current physics step across callbacks and saves. The renderer uses that remainder $h$ in seconds, with $0\leq h<0.125$, to sample the launch from its last committed position $r$, velocity $v$ and acceleration $a$.

$$
r_{\rm image} = r+h(v+\tfrac12 h a), \qquad v_{\rm image}=v+ha.
$$

These coordinates are Earth-fixed launch axes in metres and m/s. Acceleration includes gravity, rotation, thrust, aerodynamic loads and the latest active thruster force. The model holds the current body angular rate constant over $h$ and applies the resulting rotation to the vehicle quaternion. The liquid, fuel, stage joints and guidance loop continue to advance only on simulation steps. The camera, rocket and plume use the same fractional playhead.

[Booster](../../simulation/booster.cpp), debris and [entry](../../simulation/entry.cpp) samples advance a temporary copy through the fractional interval. The detached booster skips the expensive landing-range search on its rendering copy until physics has actually chosen a trim burn. Entry uses its existing RK4 dynamics with a shortened final interval. A pause preserves the displayed pose, including when a saved flight reopens between steps. Aircraft and the local hop vehicle already integrate at 120 Hz.

## Measurements

[The headless test](../../simulation/tests/smooth.cpp) requested 60 samples over one second of stock ascent beginning 20 s after launch. It counted eight distinct committed positions and 60 distinct rendered positions. The entry test also returned 60 distinct positions. The serialized vehicle states matched an uninterrupted one-second advance byte for byte. This counts available motion samples. Actual frame delivery depends on the renderer and window system.

A second test uses an equatorial circular coast 300 km above the reference sphere, including Earth's $J_2$ term. With $r$ the orbital radius, $R$ Earth's reference radius, $\mu$ its gravitational parameter and $\Omega$ its spin, the angular speed seen in these axes is

$$
n = \sqrt{\frac{\mu}{r^3}\left(1+\frac{3J_2 R^2}{2r^2}\right)} - \Omega.
$$

The reference position is $r(\cos nt,\sin nt,0)$. For the local quadratic position approximation the leading omitted term scales as $h^3$. Halving the display interval should therefore reduce this error about eightfold. The test uses no random input and measures elapsed time from the initial state.

| Display interval | Position error against the circular solution |
| --- | ---: |
| 124.999999 ms | 2.775 µm |
| 62.5 ms | 0.347 µm |
| 31.25 ms | 0.0434 µm |

For the guided stock launch with recovery enabled, comparing each sample 1 ns before a physics boundary with the subsequently committed state gave a maximum difference of 7.16 µm in position and 0.000298 rad in orientation. This comparison excludes the change of tracked body during staging. Sampling the primary pose took about 0.4 µs on average in a local Release run, excluding the camera, detached bodies and drawing. The boundary difference measures continuity. Establishing absolute flight accuracy needs an independent trajectory reference. Rapid manual commands can cause larger corrections as the next physics step updates angular rates and loads.

## Reproduce on macOS

From the repository root, run

```sh
cd Perihelion
source .venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4 --target smooth_tests
ctest --test-dir build -R '^smooth$' -V
```

For a visual check run `open -n Perihelion.app --args --flight`, select 1× with the minus button and launch with **Return**. Watch the tower move relative to the engine bells and press **Space** to freeze the camera playhead.
