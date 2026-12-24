# Where we left off

**Active** · Perihelion 0.35.1 · Experiment 01 · Graphics release following [0.34 at 370cfa1](https://github.com/madama-hub/Dorian-Dynamics/commit/370cfa1).

**Fly** · From the repository root run `open -n Perihelion/Perihelion.app --args --flight`. Return ignites, backtick toggles instruments, Tab changes vehicles and M opens the solar map. Use `--recovery` to practice landing. [Graphics](Perihelion/experiments/01-solar-system/GRAPHICS.md) · [Flight and landing](Perihelion/experiments/01-solar-system/RECOVERY.md) · [Code map](STRUCTURE.md).

**Graphics** · The 0.35 Metal renderer, terrain cache and filtered orbital map now include a 0.35.1 chase-view pass with volumetric clouds at 3.9–7.5 km, explicit material finishes, ground texture gradients and locally shadowed vegetation. Trees and rocks follow the visible triangles. Contact heights, dynamics and save formats are unchanged. The CPU path uses a single cloud shell. Plant meshes and cloud density are illustrative.

**Verification** · Under `Perihelion` with `.venv` active, `cmake --build build --parallel 7` and `ctest --test-dir build -j 4 --output-on-failure` passed 61/61. `cmake --install build --prefix "$PWD"` and `codesign --verify --strict Perihelion.app` passed. GPU-enabled `graphics_tests pictures`, `center_tests`, `recovery_tests pictures`, `render_tests continuous` and `flight_film` succeeded. Material response, layer boundaries and deterministic replay passed. Stock landing offset 1.79 m, upper orbit 242.48 km. Local 29 s movie, stills and logs are in `Perihelion/build/0351-after`.

**Cost** · Three paired 32-frame M1 Pro Metal runs comparing 0.35 and 0.35.1 gave 8.62 → 10.12 ms median at 1280 × 800 and 15.69 → 15.78 ms at 2560 × 1600. The scene was 1700 × 1062. Retina p95 rose to 19.55 ms. Next measure sustained window performance through launch and recovery, especially at grazing cloud angles where some grain remains.

**Physics** · [Stock KSP comparison](Perihelion/design/KSP-STUDY.md#comparing-the-flight-models-in-0351). With `ctest --test-dir build -R '^spacecraft_day$' -V`, the 400 km test probe finished 48.064 m from an exact Earth-only circle after 24 h. Halving the step gave 48.152 m and independent DOP853 gave 48.156 m. These are model differences, not KSP or real satellite errors. The flight map still predicts a two-body arc. A useful next physics step is to run the preview through the live coast solver and measure its error against replay. Keep private notes, saves and generated media out of commits.
