# Perihelion 0.45 flight keys on macOS

The reference was the installed game's user keyboard settings. Perihelion translates those commands into its own flight, camera and timeline operations. It runs without a game installation. Open **Esc → Controls** for a short reference. Use **fn** with a function key if macOS normally gives that key to the display, volume or Mission Control.

## Start and fly

From Sage Flats use **A** to enter the aircraft hangar. **Return** takes the design to the runway. **Space** begins the roll. A guided flight can fly itself. **Option G** switches guidance. For a manual takeoff use **Z** for full power and gently pull with **S** as airspeed builds. Release to center the stick. For landing extend the gear with **G**, select flaps with **Option F**, reduce power and hold **B** after touchdown.

| Key | Flight command |
| --- | --- |
| Esc | Open the pause menu. Use Resume to continue. |
| Space | Launch a ready vehicle or separate a rocket stage. In docking controls, switch translation and rotation. Space never toggles the simulation clock. |
| Option L | Lock or unlock staging. |
| Backspace, marked Delete on Mac | Abort ascent or cut power on a plane, booster or hopper. On the runway this also applies the brakes. During an orbital encounter it requests cancellation of a transfer or approach. |
| W / S | Pitch nose down / up. |
| A / D | Yaw left / right. |
| Q / E | Roll left / right. On the rocket pad these adjust launch inclination by 5°. |
| Shift / Control | Raise / lower throttle. Tap for a step, hold to ramp. On the rocket pad each step changes power by 5 percentage points and takes over from guidance. |
| Z / X | Full power / cutoff. |
| Caps Lock | Precision steering and translation at one quarter command. |
| Option + W S A D Q E | Add 2% trim per press on the corresponding axis. Option X clears trim. |
| T / hold F | Toggle stabilization / temporarily invert it. Releasing F restores the earlier SAS mode. |
| R | Toggle reaction control thrusters on supported rockets and spacecraft. |
| H / N · I / K · J / L | Translate forward / back, down / up, left / right with RCS. |
| G / hold B / U | Toggle aircraft gear or booster legs / brake aircraft wheels / toggle lights. |
| 1 through 9, then 0 | Run action groups 1 through 10 in the current set. Assign functions from the pause menu. F6 and F7 select the previous and next set. |
| [ / ] | Switch the recoverable booster and upper stage, or select the previous / next available ship in Mission Control. Fleet handoff requires an eligible orbit. |
| Insert / forward Delete | Staging / docking controls on a rocket or spacecraft. On a compact Mac use Option Return / Option Backspace. |
| W S A D, Shift / Control in linear docking | Translate down, up, left, right, forward and back. Press Space to switch these keys back to attitude and throttle. |

Keys address the available actuators. Orbital coasting uses RCS and planned burns. The returning capsule follows its entry model. The two-axis training hopper uses W/S for tilt and A/D or Q/E for banking. A view change, timeline operation or loss of focus clears held inputs and trim to avoid steering another craft by accident.

## Camera and clock

| Key | Command |
| --- | --- |
| M | Switch between the vehicle and its live map. |
| Arrow keys / Page Up and Page Down | Orbit the camera / move the chase view vertically. |
| Keypad + and − | Zoom. A mouse wheel or trackpad works without a keypad. |
| Backtick / backslash | Reset view / toggle mouse look. |
| C / V | Toggle a closer exterior view / cycle exterior camera presets. On the flight map, refocus the spacecraft. |
| Keypad decimal / Option N | Toggle the navball. |
| Comma / period / slash | Slow down / speed up / return to 1×. These also operate on the flight map. During replay they change playback speed. |
| Home / End | First / latest recorded frame. |
| F1 / F2 / F3 / F4 | Screenshot / flight HUD / flight data / map labels. |
| F5 / F9 | Quicksave / request a quickload. |
| F10 / F11 / F12 | Temperature gauges / thermal display / force display where instrumented. |

F1 writes PNG files to `~/Pictures/Perihelion/`. F5 replaces one slot at `~/Library/Application Support/Perihelion/Quicksave.perihelion`. Use the File menu to keep several named saves.

## Other Perihelion commands

| Key | Command |
| --- | --- |
| Option G / Option F | Guidance / cycle aircraft flaps or change piloted module in an encounter. |
| L on an aircraft | With gear down, request landing guidance on a straight final near the threshold, or just after takeoff for a short hop. Press again to fly manually. On spacecraft L still commands rightward translation. |
| Option V / Option T / Y | Rocket gimbal / cycle ascent SAS modes / reaction wheels. |
| Option C | Enable or disable recovery before launch. |
| Option U / Option I | Fuel panel / flight data. |
| Option B / Option K / P | Plan a burn / keep the orbit / begin a return. |
| O / Option [ or Option ] | Docking assistance or release / previous or next port. |
| Option J | Mission Control when available. Use J at the Space Center or to dismiss Mission Control. |
| Tab / Option Tab | Switch booster and upper stage / inspect debris. |
| Option comma / Option period | Rewind / latest frame. |
| Option 0 / 9 / 8 | Full map / Earth–Moon / fit Earth while in the flight map. |

The camera presets are external. There are no cockpit interiors, scrollable staging icon stack, rovers, spacewalks, EVA construction, SpaceNavigator or gamepad bindings in this version. Home and End serve the recorder. The app does not import mods or custom device profiles.

## Escape and action groups

Escape interrupts flight, replay, the orbital map or editing without replacing that view. Escape again closes the menu with the old clock state. Resume also starts a paused saved flight. Choose Space Center to leave, or Quit Perihelion to close the application. Confirm either action with the second button. A normal quit uses the existing recovery path. Make a named save before ending a flight at the Space Center.

In Action groups, pick one of five sets and a number, then select the actions for that number. For example, assign gear and lights to 1. Pressing 1 in flight toggles both where the vehicle supports them. The selections belong to the local Mac user and apply across designs. A number with no actions opens the assignment page. F6 and F7 switch sets.

## Implementation and checks

`app/main.mm` receives AppKit key and modifier events. `app/flight_keys.hpp` combines opposing inputs, applies trim and precision, routes the commands and handles SAS restoration. Rocket translation uses a body frame with +X forward, +Y down and +Z left. Aircraft stick values are normalized pilot requests in pitch, roll, yaw order. The flight models compute motion and forces on simulation time.

Run the control logic checks from `Perihelion/` in a configured macOS build.

```sh
.venv/bin/cmake --build build --target flight_keys_tests
.venv/bin/ctest --test-dir build -R '^flight_keys$' --output-on-failure
```

The tests cover command mixing, mode switching, launch and staging guards, and handoff among three orbiters. They also send synthetic AppKit key events to a flight view to check independent key release, temporary SAS, braking, trim and live-map time warp. For a physical keyboard check, hold S and D together on the runway, release only D and watch the pitch command remain. Release S, open the live map, change warp with period and return to 1× with slash. Use Esc to pause and Resume to return. Check that Space during the roll leaves the clock running.
