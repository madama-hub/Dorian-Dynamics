# Where we left off

**Active** · Perihelion 0.15 · Experiment 01 · Local Mac build

**On this Mac** · Open `Perihelion/Perihelion.app`. **V** opens the landing range. **O** opens orbital launch. Press **Return** to fly and again at orbit to accept the actual state. **B** in spacecraft view opens the maneuver planner. **Return** executes, **Space** plays, **J** rewinds. **B** then **A / P** plans circularization at apogee or perigee. **D** opens capsule return. **Escape** exits a provisional exercise without changing the prior solar timeline. Accepting a new flight replaces the old one. Finishing a return removes the flight.

[Flight walkthrough](Perihelion/experiments/01-solar-system/FLIGHT.md) · [Controls](Perihelion/app/README.md) · [Replay](Perihelion/app/TIMELINE.md) · [Structure](STRUCTURE.md) · [Roadmap](Perihelion/DESIGN.md#roadmap)

**Version control** · [0.10](https://github.com/madama-hub/Dorian-Dynamics/commit/5dd3e3d950fc5b0ed996a2b716f8b8a982ea7f7f) is verified on GitHub main under madama-hub with no coauthor trailer. Milestones 0.11–0.15 are combined in the local working tree. Keep the original discussion private and generated outputs outside Git.

## Repeat the short check

From Dorian Dynamics with the [existing environment](Perihelion/experiments/01-solar-system/README.md#run-on-this-mac), run

```sh
source Perihelion/.venv/bin/activate
cmake -S Perihelion -B Perihelion/build -DCMAKE_BUILD_TYPE=Release
cmake --build Perihelion/build --parallel --target PerihelionApp render_tests
ctest --test-dir Perihelion/build -R '^flight_controls$' -V
open -n Perihelion/Perihelion.app --args --launch-site
```

## Evidence and limits

- 0.11 adds the impulsive maneuver editor with full gravity prediction and in-memory replay. 0.12 adds the powered hop, 0.13 staged ascent, 0.14 capsule return, and 0.15 circularization at the next apsis. The installed 0.15.0 Release bundle passed `codesign --verify --strict`. The previous window was preserved with its bundle at `Perihelion/build/Previous-0.10.app`.
- Only the focused integrated check ran. Guided hop peak changed from 144.245 m to 120.425 m after earlier braking. Landing was at 90 m with vertical speed −0.784 m/s. Staged launch reached 284.271 km at 7,734.87 m/s. After a delayed +100 m/s burn, a 98.7074 m/s correction 2,812.5 s later circularized at 640.3 km. The return reached 7.156 m/s at contact, peak load 8.24 g.
- The [0.10 orbital model](Perihelion/experiments/01-solar-system/SPACECRAFT.md) continues to use the ten-body clock. Local vehicles use idealized nonrotating Earth models and unvalidated drag parameters. Orbital impulses have no fuel budget. No atmospheric heating, attitude dynamics, terrain targeting on capsule return, independent numerical validation of the new phases or full regression run.
- In-memory rewind across ignition passed. Snapshot checks are deliberately deferred. No file snapshots of the range, ascent or descent. Formats 6 and 7 cover orbital impulses and the accepted ascent state.

## Next useful step

Run the requested snapshot session with a saved ascent handoff, two impulses, a rewound playhead, a same-step and day-boundary burn, and a branch. Reopen after quitting. Compare the restored and uninterrupted flights, then check compatibility with older files.
