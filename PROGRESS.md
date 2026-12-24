# Where we left off

**Active** · Perihelion 0.42.0, experiment 01. Installed locally on the Mac. This release builds on [0.41 on GitHub](https://github.com/madama-hub/Dorian-Dynamics/commit/97a16142528f8868b6448c13e1976d3a2c810083). [Fleet guide](Perihelion/experiments/01-solar-system/FLEET42.md) · [Code map](STRUCTURE.md).

**Fly** · From the repository root run `open -n Perihelion/Perihelion.app --args --fleet`. Select Crew, Survey or Cargo, press Return then Space. Shift+J opens Mission Control in orbit. Choose Space center to park and launch another rocket. J opens Mission Control from Sage Flats. Mission version 19 stores the fleet. [Station flight](Perihelion/experiments/01-solar-system/STATION41.md) remains available.

**Results** · Six vehicles exercised. The RCS and handoff test matched an uninterrupted trajectory exactly after switching, saving and reopening. The [1× camera test](Perihelion/experiments/01-solar-system/MOTION42.md) advanced on 60/60 callbacks, up from 8/60 at unchanged solver cadence. `Perihelion/Perihelion.app/Contents/MacOS/Perihelion --profile-1x` measured 301 intervals in 5.014 s with 60.04 changed poses per second in the live window. [Metal timings and limits](Perihelion/experiments/01-solar-system/PERFORMANCE42.md).

**Verification** · Under Perihelion with .venv active, `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`, `cmake --build build --parallel 7 --target all flight_film`, `ctest --test-dir build -j 4 --output-on-failure` passed 72/72. Reopened 34 previous files plus the new fleet save. In build/042, `../fleet_tests pictures` and `../graphics_tests cadence` passed. `cmake --install build --prefix "$PWD"` and `codesign --verify --strict Perihelion.app` passed. Keep local practice saves, media and private material out of commits.

**Scope** · Control transfers between orbital craft, with one occupiable station port. Standby uses unpowered gravity coasts and deferred battery accounting, with held attitude and hardware. Switching starts a new pilot history. The next proposed study is modular station construction with multiple ports and assembly mass properties.
