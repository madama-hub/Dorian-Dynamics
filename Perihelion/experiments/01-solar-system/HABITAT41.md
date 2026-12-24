# Station payload · 0.41

Open the **Rocket hangar**. **Reset** gives you the stock two-stage Crew launcher.
Click **Station** above the vehicle or press **S**. The launcher keeps its engines,
tanks, attachments and staging. **Crew** removes the station and restores the
payload controls. If you had set a custom payload mass, set it again after
switching back.

The hangar and ascent show two folded solar packs. At orbital insertion the
packs open into four blue blankets. This is a visual change while the station
is still on the upper stage. Station separation is a separate flight command.
You can recognize the station at rendezvous by the **01** marking, the two
wingtip lights and the amber docking ring.

## What the simulation sees

The module catalogue in `simulation/rocket.hpp` adds hardware to a base payload.
Station fixes the base at 2,000 kg and adds 2,320 kg. Its 4,320 kg launch mass
includes 4,200 kg of dry hardware and 120 kg of reaction-control propellant.
`Rocket::valid()` enforces the same rule for loaded designs. The hangar reports
the whole station mass. That same mass enters liftoff weight, stage delta-v and
the centre of mass.

The renderer in `app/models.cpp` uses one mesh generator for the payload and
the rendezvous target. Its local +Y follows the vehicle nose. The physics
solver uses body +X for that direction. `Frame::rigid` in `app/landscape.mm`
maps one to the other, so the ring at local (0, 3, 0) m coincides with the
solver's port at body (3, 0, 0) m relative to the station centre. Contact at
the ports still leaves several metres between vehicle centres.

The 6 m cylinder is the launch model. The deployed mesh spans 22.12 m from
light to light. Wing deployment is an instantaneous rendering change with no
hinge dynamics or wing collision checks.

## Reproduce the hangar checks on macOS

From `Perihelion/` run

```sh
.venv/bin/cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
.venv/bin/cmake --build build --target center_tests --parallel 4
.venv/bin/ctest --test-dir build -R '^space_center$' -V
```

`app/tests/center.mm` checks both button layouts, the fixed mass, stage
preservation, a saved design round trip and the mesh envelope. Inspect
`build/station-hangar.png` and `build/station-hangar-compact.png` for the
regular and compact layouts.

For the stock launcher the model gives 424,320 kg at liftoff, 56 m length,
a thrust-to-weight ratio of 1.441 and an ideal delta-v of 10,375 m/s. The
ideal budget excludes drag and gravity losses. It cannot predict insertion
on its own. The measured folded mesh radius is 2.187 m, inside the 2.2 m
launch envelope. The folded and deployed meshes contain 1,904 and 2,384
triangles respectively.
