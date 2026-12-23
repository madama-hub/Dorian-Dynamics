# Where we left off

**Active** · Perihelion 0.25.0 · Experiment 01 · Local Mac build

**On this Mac** · `open -n Perihelion/Perihelion.app --args --flight` opens the 3D pad. **W** builds a rocket. **Return** takes a design to the pad or ignites from the pad. Follow through automatic insertion. **S/F** adjust speed, **Space** pauses, **H** hides the instruments. **D** then **Return** deorbits in 3D. **M** or **B** accepts the launch into the map or planner instead. **Z** resumes external flight from the map. **Esc** backs out of the current provisional exercise.

[Flight, physics and reproducible results](Perihelion/experiments/01-solar-system/CONTINUOUS-FLIGHT.md) · [Controls](Perihelion/app/README.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.11–0.15](https://github.com/madama-hub/Dorian-Dynamics/commit/8838b4a9800adfe337d791f754bb0149cee0fa08) is on GitHub main under madama-hub. Versions 0.16–0.25 are local changes. Keep generated output and private notes outside Git.

## Repeat from Dorian Dynamics

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target PerihelionApp render_tests spacecraft_tests flight_film
Perihelion/build/spacecraft_tests launch
ctest --test-dir Perihelion/build -R '^(continuous_flight|flight_controls)$' --output-on-failure
cmake --install Perihelion/build --prefix "$PWD/Perihelion"
codesign --verify --strict Perihelion/Perihelion.app
```

## Evidence and limits

- Verified the signed 0.16 checkpoint at `Perihelion/build/Checkpoint-0.16.app`. Installed 0.25.0, verified the signature and executable, opened the pad. Previous 0.15 copy preserved in `build/Previous-0.15.app`.
- Shared H = 7,800 m exponential atmosphere, manually or automatically staged rockets, 6DOF powered ascent, adaptive terrain and native Metal with CPU fallback. Free-top angular-rate errors fell by ~4× per step halving. Nominal booster separation at 150 s. Insertion at 956.25 s, 284.263 km, 7,734.88 m/s. Uninterrupted coast and reentry reached 1,428.15 m terrain at 7.84 m/s. A separate polar launch, transfer, circularization and recovery ended at 7.33 m/s.
- Both focused flight checks passed on Metal and CPU. An offscreen 32-frame moving sample at 1280 × 800 measured 17.87 ms median Metal and 19.35 ms CPU. The 29 s silent H.264 movie at `Perihelion/build/Perihelion-0.25.mp4` used 696 simulator frames. Decoded and inspected five frames on the Mac.
- Terrain, atmosphere and thermal exposure are illustrative. No Earth spin, structural damage or independent end-to-end validation. Only ascent integrates rigid-body torques. Post-insertion burns remain idealized. Rocket designs and provisional flights live in memory. Desktop app targets macOS. No full regression or file snapshot run.

## Next useful step

Run the deferred snapshot session with a saved ascent handoff, two impulses, a rewound playhead, a same-step and day-boundary burn, and a branch. Reopen after quitting. Compare the restored and uninterrupted flights, then check compatibility with older files. Preserve the staged vehicle definition in a future versioned save format.
