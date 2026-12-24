# What a spacecraft file can teach us

**Design review after Perihelion 0.6** · [Our architecture](../engine/ARCHITECTURE.md) · [Reproduce the counts](#repeat-the-study)

Can a ship editor hand a list of parts straight to the gravity solver? Try cutting a booster loose. We have to know which tank goes with it, which pipes break, which engine can still fire and where each piece will move. Those are four different questions. This study looks for evidence about how to separate them.

## Evidence and limits

I read the English Steam distribution of Kerbal Space Program 1.12.5, build 03190 (`readme.txt` line 15 and `buildID64.txt` lines 1–6). All file references below are relative to that installation. **S** abbreviates `GameData/Squad/`. Line numbers refer to this build.

- **Measured** means a count or a graph check on the installed text files. The sample covers `S/Parts`, `S/Resources/ResourcesGeneric.cfg` and the examples immediately under `Ships/VAB` and `Ships/SPH`. It excludes the separate deprecated and expansion directories, mods, player designs and saves. Files in `Parts` can include prebuilt objects or hidden entries. These counts describe the files, not a count of purchasable parts.
- **Documented** means a setting, a comment or a historical change mentioned in the shipped text. A release note can document an engineering problem without proving how the final executable handles it.
- **Proposed** means a choice for our own engine. No game code, assets or data enter the simulator. The study involved no binary analysis, game execution or timing measurements. The exact runtime equations, scheduling, defaults after patches and stability of any solver cannot be established from this evidence.

## Combined release in 0.40

[The four proposed studies below now share a single build](../experiments/01-solar-system/FLIGHT40.md). The booster can tip on compliant feet, released fragments exchange impulses, valves can strand fuel, a battery can run down, heat survives staging in a reduced model, and a nearby service module can dock, transfer RCS propellant and undock. The measured airfoil data cover a limited range. Full hull collisions, general resource plumbing, a fleet of persistent orbital vehicles and multiple docking ports remain outside this release. These limitations matter for sandbox play. A matched comparison would still need identical inputs and measured trajectories.

## After 0.36

The [0.36 flight study](../experiments/01-solar-system/PHYSICS36.md) addresses five gaps from the earlier comparison. We now have a rotating Earth with J₂, a rigid recoverable stage, one measured sailplane polar, heat and stress on attached rocket parts, and an integrated orbit forecast. These changes do not establish which simulator better predicts the flight of a real vehicle.

This was the **proposed** order before combining the release. Each step should leave a reproducible vehicle, initial conditions, input sequence and measured errors in the study folder. For comparisons between simulators use the same dimensionless conditions where possible. Record differences in planetary radius, gravity, atmosphere and vehicle geometry before interpreting results.

| Proposed study | Player-visible result | Evidence to collect |
| --- | --- | --- |
| 0.37 · Contact and collisions | A tilted booster loads one leg, compresses, rebounds, settles or tips. Detached parts can strike each other. | Begin with a single mass on a spring and damper, then replay four-foot drops, deck slopes, skids and glancing impacts. Measure penetration, rebound, dissipated energy and change with a halved step. |
| 0.38 · Resource networks | Engines share reachable tanks. Closing a valve or staging cuts a feed. Batteries and generators limit control authority. | Run a two-feed stage through starvation halfway through a time-warp interval. Balance initial, consumed, detached and remaining mass and charge. Repeat after restoring a save. |
| 0.39 · Damage and aerodynamics | A hot separated stage can lose a fin. Asymmetric damage changes drag, inertia and controllability. Aircraft stall and recovery depend on geometry. | Carry the thermal graph across separation and entry. Check heat balance and joint loads against measured material and bending cases. Test independent lift and drag data at held-out angles and Mach numbers. Treat stall and transonic flow separately from the sailplane fit. |
| 0.40 · Docking and assembly | Two independently piloted vehicles rendezvous, capture, share resources and separate again. | Exercise head-on, offset and spinning approaches. Check linear and angular momentum about a common origin, energy dissipated at capture, resource connectivity and replay before and after release. |

Start with contact because it gives recovery, debris strikes and eventual docking a common way to exchange impulse. A useful first comparison is a vertical drop with the engines off, identical initial height and known gravity. Record each foot’s contact time, sink speed, maximum compression and rebound. Match the isolated analytical case before adding uneven terrain or active guidance.

## Comparing the flight models in 0.35.1

**For a real Earth–Moon coast I would choose Perihelion. For a sandbox flight assembled from interacting parts I would choose stock KSP 1.12.5.** The two judgments use different criteria.

**Gravity.** In stock KSP a coasting vessel follows one dominant body at a time. That permits an exact Keplerian solution within each idealized arc. The [Principia project](https://github.com/mockingbirdnest/Principia) explains what its mod adds to that assumption. Perihelion advances ten point masses together, with an Earth-relative test particle for a spacecraft in orbit. [The force calculation](../engine/src/tracer.cpp) subtracts each body's acceleration of Earth from its acceleration of the probe. For example, the Moon pulls both Earth and the probe toward it. Only the difference changes their relative orbit.

The [24-hour control](../experiments/01-solar-system/SPACECRAFT.md#what-changes-if-we-keep-only-earth) isolates this difference for the same synthetic low Earth orbit in two gravity models. Its approximately 48 m separation is not a measured error in KSP. The stock game has its own planetary system. Our [one-year comparison with JPL](../experiments/01-solar-system/LUNAR.md#what-changed-after-a-year) tests a different question. The Moon's Earth-relative position missed the reference by 19.45 km. Agreement between two solvers can coexist with disagreement with a physical reference.

**Vehicle systems.** The installed part examples below include electrical limits, switchable crossfeed, ablative shields and damaged wheels. Stock KSP also supports [docking and assembly in orbit](https://store.steampowered.com/app/220200/Kerbal_Space_Program/). Perihelion has [six-axis controls, joint bending and wheel momentum](../experiments/01-solar-system/PILOT.md), but lacks a complete electrical network. Its [separated booster](../experiments/01-solar-system/RECOVERY.md#why-the-stages-move-independently) uses a planar point mass with rate-limited attitude. The fins are visual and the pad was positioned using the stock descent. This is a material gap in vehicle modelling. A longer list of features alone cannot establish the smaller error in a landing or stall.

**Next test.** Compare a measured or independently documented flight case at matched mass, geometry, atmosphere and control inputs. Record time, altitude, velocity and attitude at fixed intervals. Repeat with a smaller time step before attributing differences to drag or thrust. The orbital preview is another concrete improvement opportunity. Its instantaneous two-body curve currently omits perturbations included by the actual coast.

## 1. Parts have more than one job

Of 359 configuration files under `S/Parts`, 358 contained one named part each. The remaining file defined variant themes. I counted only direct entries under each part so that a resource requested by an engine would not masquerade as a tank.

| Measured property | Count |
| --- | ---: |
| Named module entries | 1,342 |
| Distinct module names | 104 |
| Parts with at least two module entries | 286 |
| Parts with an engine module of type `ModuleEngines` or `ModuleEnginesFX` | 39 |
| Parts with at least one directly declared resource | 116 |

The groups overlap. A module can describe appearance, a test or cargo handling. The 104 names therefore tell us little about the number of independent physics models.

**Follow one complicated part.** Under `S/Parts/Engine/rapierEngine/rapierEngine.cfg`, lines 162–266, a selector names two engine modes. One lists an air intake resource with fuel. The other lists an onboard oxidizer with fuel. Both belong to the same part. Adding the maximum thrusts of every entry would treat alternatives as simultaneous engines.

Other examples under `S/Parts` show why a single category is insufficient.

| File and lines | Documented capabilities | Question for our design |
| --- | --- | --- |
| `Aero/HeatShield/HeatShield1.cfg` 37–60, 102, 292–301 | Flow restriction, ablation, separation, stored material and lift | Does ablation reduce the mass used to convert a force into acceleration? |
| `Command/probeCoreOcto_v2/probeCoreOcto_v2.cfg` 33–96 | Command, electrical storage, wheel torques and telemetry | Can a controller request a torque that available power cannot deliver? |
| `Wheel/roverWheelM1/roverWheelM1.cfg` 32–122 | Suspension, steering, motor, brakes and damage | Which subsystem computes the contact force? |
| `Coupling/Decoupler_1.cfg` 31–48 | Separation and a crossfeed switch | Can a closed valve leave a sound mechanical connection? |

**Decision.** Define a part once with optional capabilities. Store its current fuel, enabled mode and valve state per installed instance. Resolve the active mode before asking for resources or calculating force. A simple probe can have several capabilities while moving as one body.

## 2. Trace a command from a probe to its engine

The stock `Ships/VAB/Ion-Powered Space Probe.craft` has 10 instances and 9 attachment links. Lines 13–45 connect the central unit to storage, power sources and instruments. Lines 213–262 connect the propellant tank to the engine. Lines 543–808 include two generators and two batteries. The file also records orientation, staging fields and individual stored quantities.

Follow the references into the definitions, all relative to **S**.

| Evidence | Meaning |
| --- | --- |
| `Parts/Engine/ionEngine/ionEngine.cfg` 29–57 | The engine lists both electrical charge and xenon. |
| `Parts/Electrical/RTG/RTG.cfg` 32–41 | Generation supplies charge at a specified rate. |
| `Resources/ResourcesGeneric.cfg` 82–112 | Xenon has a nonzero density entry. Charge has zero density. Both declare a flow policy. |
| `Resources/ResourcesGeneric.cfg` 1–189 | Ten resource definitions declare four policies. Three specify no flow, two use stack priority, three use stage priority and two span the vessel. |
| `readme.txt` 2621, 2764, 5565 | Historical changes discuss tank priorities, transfer rates measured in game time and switching crossfeed at docking nodes. |

**Engineering consequence.** A nearly empty battery can limit thrust even with a full propellant tank. A rate and a stored amount have different dimensions. In our model propellant is measured in kg, stored energy in J and power in W. A future electric engine must declare its thrust and mass flow as functions of available power. We cannot infer a conversion from game resource units to SI or a sustained burn time from the names alone.

## 3. What actually connects a ship?

I checked the directed `link` entries on each part. A tree requires unique instance IDs, a single root, exactly one parent for each other instance and reachability of every instance. Counting edges alone would miss a detached cycle.

| Measured in stock examples | VAB | SPH | Combined |
| --- | ---: | ---: | ---: |
| Designs passing the tree check | 23 / 23 | 22 / 22 | 45 / 45 |
| Installed part instances | 978 | 1,802 | 2,780 |
| Attachment links | 955 | 1,780 | 2,735 |
| Designs with separate `PARTDATA/tgt` fields | 12 | 10 | 22 |
| Fuel line targets | 18 | 11 | 29 |
| Strut targets | 51 | 115 | 166 |
| Targets matching one instance ID suffix | 69 / 69 | 124 / 126 | 193 / 195 |

Two strut entries in `Ships/SPH/Ravenspear Mk4.craft`, lines 882 and 1002, have target zero. Neither matches an instance suffix. The text leaves their runtime interpretation open. Our design should distinguish an explicitly unconnected optional socket from a broken reference to a required part.

### A separation experiment on paper

`Ships/VAB/Kerbal X.craft` has 73 instances, 72 attachment links and six separate fuel line targets. Lines 3165–3198 show why an attachment and a target need separate treatment. The fuel line has a surface attachment and identifies another endpoint separately.

I took each of the six radial decouplers in turn and marked its entire descendant subtree, including the decoupler itself. For each fuel line I tested whether exactly one endpoint was inside that subtree. Each test began with the full original tree.

| Hypothetical cut | Branch size | Other side | Fuel references crossing the cut |
| --- | ---: | ---: | ---: |
| Two of the six cuts | 7 | 66 | 1 each |
| Four of the six cuts | 7 | 66 | 2 each |

This is a graph experiment. It makes no claim about which side keeps the actual decoupler during play, when a stage fires or which way fluid travels. It proves that removing a branch can leave links from **either side** pointing across the split.

**Decision.** Keep an editor tree, a set of mechanical connections and directed resource routes. During separation rebuild connected components from surviving mechanical links, remove invalid routes and re-evaluate engine supply. A pipe alone cannot keep two spacecraft joined. A surviving structural brace might.

## 4. How fast may time run?

These are separate pieces of evidence. A thermal setting provides no evidence about the orbital integrator.

| Shipped text | Observation | Perihelion decision |
| --- | --- | --- |
| `readme.txt` 2912, 2672 | A historical change centralized most part forces and torques with an explicit wheel exception. Another discusses synchronization of orbit and vessel state. | Sample every force at a consistent time. Let just one integrator advance a given state. |
| `readme.txt` 6144, 5932, 5535, 1794 | The notes describe a map using patched conics, distinct warp behavior and stopping ahead of a planned burn. | Propagate the prediction on a copy of the same model. Keep the gravity sum continuous across a change of focus. Stop at commands even during fast playback. |
| `Physics.cfg` 334–385 | Seven flight situations declare separate load, unload, pack and unpack ranges. In orbit the pack and unpack thresholds differ. | Separate loading artwork from changing physical fidelity. If a future mode has a switch, use different entry and exit conditions to prevent rapid switching near the boundary. |
| `Physics.cfg` 16–22, 53, 129–205 | Thermal stepping has its own integration settings and a high-warp threshold. Aerodynamic response includes directional and Mach-dependent curves. | Validate each process on its own time scale. Show the applicable range of a coefficient. Leave unsupported effects visibly disabled. |
| `Physics.cfg` 95–97 and `readme.txt` 2670, 3006, 5953 | The files mention drift thresholds, discontinuities at transitions and moving the visual origin to reduce jitter. | Keep one inertial trajectory. Subtract the camera origin in double precision before rendering. Measure drift explicitly. |
| `readme.txt` 633–634, 2274, 2288 | Historical fixes and events refer to identity, loading, docking and separation. | Give parts stable IDs. Save the command order and reject stale references on restore. |

A faster time setting does not change gravity. The challenge is to advance enough physical time without skipping an event. Consider a tank with three seconds of fuel left when the player asks to advance a minute. Thrust can act for three seconds. The following 57 seconds require a different force evaluation. [Explore a worked example](feed-study.html).

## 5. Where does a mission belong?

`S/Contracts/Contracts.cfg` lines 618–635 specify orbit tolerances and difficulty settings. `S/Tutorials/GoForOrbit.cfg` lines 1–25 tabulate pitch against velocity. `S/Resources/ScienceDefs.cfg` lines 85–104 distinguish situations in which an observation counts.

These suggest three useful roles for original missions. Guidance recommends a control input. The world computes the consequences. A mission evaluates a recorded outcome against an explicit criterion. For example, tightening a Mars arrival tolerance should reclassify the same flight without moving the spacecraft. Changing a guidance command should create a different flight.

## Repeat the study

From Dorian Dynamics on the configured Mac, run the following. The Python 3.11 script uses the standard library and reads only the named stock directories. It prints aggregate counts and unusual references. The game can stay closed.

```sh
source Perihelion/.venv/bin/activate
steam="$HOME/Library/Application Support/CrossOver/Bottles/Steam/drive_c/Program Files (x86)/Steam/steamapps"
ksp="$steam/common/Kerbal Space Program"
python Perihelion/design/stock_audit.py "$ksp"
nl -ba "$ksp/Physics.cfg" | sed -n '334,385p'
nl -ba "$ksp/Ships/SPH/Ravenspear Mk4.craft" | sed -n '873,882p'
```

[The audit](stock_audit.py) reads braces and named fields, including repeated links and same-line braces. It preserves legacy text bytes and skips line comments. It assumes the observed stock layout, one named definition per part file and an instance name before its links. It does not interpret patch syntax, emulate the game loader or import vehicles. Its scope is this text sample. Results may change in a different installation.

[Continue to the engine design](../engine/ARCHITECTURE.md)
