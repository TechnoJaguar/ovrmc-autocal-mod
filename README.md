# OVRMC AutoCal Mod

Motion compensation for SteamVR headsets on motion rigs, with automatic pivot calibration, and a
screen-correction tool for monitor users on the same rigs. This page says what the project does, how
far it has been tested, and where to read more.

It is a rewrite and extension of
[OpenVR-MotionCompensation](https://github.com/openvrmc/OpenVR-MotionCompensation) (GPL-3.0),
published at <https://github.com/TechnoJaguar/ovrmc-autocal-mod>.

> **Safety.** This software works around a physical motion platform with a person in it. The setup
> wizard can move the rig by itself if you choose "Move the rig for me". Keep people and objects
> clear of the rig, sit belted as usual, keep your motion software's emergency stop within reach,
> and start with small moves. A wrong calibration makes the VR picture move in ways that can cause
> nausea; switch compensation off (`CTRL+INS`) if anything looks wrong.

## Who it is for

- **VR users on a motion rig.** When the rig tilts, the headset moves with it, and the game sees
  that as head movement. The driver removes the rig's motion from the headset pose, so the virtual
  cockpit stays fixed relative to the real seat.
- **Monitor users on a motion rig.** When the rig tilts and the screens stand still, the cockpit on
  screen no longer lines up with the physical rig. `ovrmc-screen` counter-moves the in-game camera
  through head-tracking interfaces (the idea known from ScreenWay).

## Features

### VR (SteamVR driver)

- Removes rig motion from the headset pose, and optionally from controllers and other trackers.
- Reference sources: rig telemetry published by SimHub, FlyPT Mover, Sim Racing Studio, Yaw VR and
  Roto VR ("virtual tracker"), or a physical tracker fixed to the moving part of the rig.
- **Automatic calibration** for telemetry sources: records the telemetry and the headset pose while
  the rig makes small roll and pitch moves, then solves the centre of rotation, heading, per-axis
  gain and sign, and the telemetry latency. No numbers to type in.
- Optional controller "probe": a controller resting on the seat does the measuring instead of the
  head.
- Reports the rig's physical pivot next to the telemetry reference point.
- Velocity correction including the lever-arm term, and timestamp alignment between reference and
  headset samples.
- Translation and rotation filters (order 1–3), a vibration filter (input stabilizer) for haptic
  effects leaking into the telemetry, pose modifier, lockable reference pose, auto-activation,
  connection-loss watchdog, keyboard shortcuts, audio cues, CSV recorder.
- Settings live in an ini file owned by the driver. The driver works with no client program
  running.

### Monitors (`ovrmc-screen`)

- Reads the same rig telemetry. Needs neither SteamVR nor opentrack.
- Physically derived head pose from the eye position relative to the pivot; import it from the VR
  calibration or set it by eye with roll and pitch tests.
- Per-axis compensation factor, mapping curves, Accela / EWMA / simple smoothing, optional
  translation-to-rotation mixing for games without positional head tracking.
- Outputs: FreeTrack 2.0, TrackIR interface (own client DLLs), vJoy, opentrack-format UDP.
- Profiles per game.

### Tools

- `ovrmc-wizard`: setup wizard, shown on the desktop and as a panel in the headset. Also runs as a
  SteamVR dashboard tab each session (status, on/off, re-centre, vibration filter, pivot marker).
- `ovrmc-panel`: desktop app with all settings and live status.
- `ovrmc-ctl`: command-line client.
- A fake-vrserver test harness and a rig simulator, so the whole flow can be tested without
  hardware.

## Status and what has been tested

Be aware of how narrow the real-world testing is.

**Tested on one real system:** a Valve lighthouse-tracked headset, SimHub driving a 6DOF platform,
telemetry taken from SimHub's motion-compensation output, with the wizard driving the rig as
DiRT Rally 2.0 through SimHub. On that system the automatic pivot
calibration matched the real pivot (the user's words: "dead on"), and the measured residual headset
movement was 3–6 mm RMS against about 45 mm uncompensated. That measurement was taken with the
earlier default filter settings.

**Verified only in simulation and automated tests:**

- other motion software (FlyPT Mover, Sim Racing Studio, Yaw VR, Roto VR);
- the physical-tracker path beyond the simulator;
- the controller-probe step;
- the in-headset overlay marker and the dashboard tab in its current form;
- the screen-correction outputs against real games (TrackIR / FreeTrack / vJoy have not been tried
  with any game);
- headsets that are not lighthouse-tracked.

**Known limitations:**

- The driver hooks SteamVR internals (`IVRServerDriverHost_004` to `_006`). A SteamVR update that
  changes them needs an updated driver. The driver logs a warning when it sees an unknown host
  interface.
- Inside-out headsets whose tracking origin changes between sessions should not lock the reference
  pose. The wizard asks about this.
- SimHub can leak haptic effects (for example traction loss) into the pose it publishes. Use the
  vibration filter for that.
- The built-in "Move the rig for me" sender emulates DiRT Rally 2.0 UDP telemetry or the Sim Racing
  Studio API. The DiRT Rally 2.0 mode has been tested on a real rig through SimHub; the Sim Racing
  Studio mode has only run against the simulator.
- There is no in-headset chroma-key or crosshair as in OpenXR-MotionCompensation.

## Quick start

1. Download the release archive and unpack it anywhere.
2. Close SteamVR. Run `install.bat`. It backs up an existing OpenVR-MotionCompensation driver and
   its settings first. See [docs/install.md](docs/install.md).
3. Start your motion software and enable its motion-compensation output.
4. Start SteamVR and put the headset on. On the first start the setup wizard opens by itself.
5. Follow the wizard. See [docs/getting-started.md](docs/getting-started.md).

Afterwards `CTRL+INS` switches compensation on and off and `CTRL+DEL` re-centres it.

## How it works

```
motion software ──telemetry (shared memory)──┐
                                             ▼
tracker on the rig ──pose──►  reference pose "Cur"  (filtered)
                                             │
              calibration fixes "Ref" ───────┤
                                             ▼
                          correction  Delta = Ref * Cur^-1
                                             │
headset driver ──pose──► [hook in vrserver] ─┴─► corrected pose ──► SteamVR ──► game
```

- The driver is loaded by SteamVR's `vrserver`. It exposes no device. It hooks the function every
  other driver uses to submit poses (`TrackedDevicePoseUpdated`).
- A reference describes where the rig is now (`Cur`): either a tracker on the rig, or
  `Ref * Rig(telemetry)` for motion software. Calibration stores where it was at rest (`Ref`).
- Every headset pose is left-multiplied by `Delta = Ref * Cur^-1`. The rig's velocity at the
  headset is subtracted from the reported velocities, so SteamVR's own prediction does not put the
  motion back.
- For telemetry sources the centre of rotation, heading, gains and latency are unknown at first.
  The automatic calibration finds them by fitting the model
  `Hmd(t) = Cor * Rig(gain * dof(t - latency)) * Mount` to a short recording.
- The screen tool uses the same telemetry and the same calibration to compute how far the eye
  moved relative to the fixed screens, and sends the inverse to the game as head tracking.

Details: [docs/developer/architecture.md](docs/developer/architecture.md) and
[docs/developer/math.md](docs/developer/math.md).

## Documentation

| Page | Content |
|---|---|
| [docs/README.md](docs/README.md) | Index |
| [docs/install.md](docs/install.md) | Requirements, installer, uninstall, manual install |
| [docs/getting-started.md](docs/getting-started.md) | First run and the wizard, step by step |
| [docs/daily-use.md](docs/daily-use.md) | Shortcuts, filters, desktop app, `ovrmc-ctl` |
| [docs/configuration.md](docs/configuration.md) | Complete ini reference |
| [docs/screen-correction.md](docs/screen-correction.md) | `ovrmc-screen` for monitor users |
| [docs/troubleshooting.md](docs/troubleshooting.md) | Symptoms, causes, fixes |
| [docs/developer/](docs/developer/architecture.md) | Architecture, math, protocol, building, contributing |

## Building from source

Requirements: 64-bit Windows, Visual Studio with the C++ workload (CMake 3.24 or newer ships with
it), and Qt 6 for the wizard, the desktop app and the screen tool.

```
cmake -S . -B build -G "Visual Studio 18 2026" -A x64 -DCMAKE_PREFIX_PATH=C:/Qt/6.5.3/msvc2019_64
cmake --build build --config Release
ctest --test-dir build -C Release
```

The ready-to-copy driver folder is `build/00vrmotioncompensation`. Options and test suites are
described in [docs/developer/building.md](docs/developer/building.md).

## Credits

- **OpenVR-MotionCompensation**, the upstream project this fork is based on:
  <https://github.com/openvrmc/OpenVR-MotionCompensation>, project site
  <https://ovrmc.dschadu.de/>. Its sources are kept in `legacy/` for reference. The upstream
  readme (`legacy/Readme.md`) does not name individual authors; credit goes to the openvrmc
  maintainers and contributors.
- **OpenXR-MotionCompensation** (OXRMC) is the feature reference: virtual trackers, centre-of-rotation
  offsets, filters, input stabilizer, pose modifier, shortcut layout and ini key names follow it.
- **opentrack**: the mapping spline, the Accela and EWMA filters, the FreeTrack writer and the
  FreeTrack client are ported from it (ISC licence).
- **openhouse**: its findings on the lighthouse driver's `DriverPose_t` conventions are what the
  pose handling relies on.
- **MinHook** for function hooking, the **OpenVR SDK**, and **Qt 6** for the user interfaces.

## Licence

GPL-3.0, see [LICENSE](LICENSE). Third-party notices for the screen-correction component are in
[src/screen/THIRD-PARTY.md](src/screen/THIRD-PARTY.md). "TrackIR" is a trademark of NaturalPoint
Inc.; this project is not affiliated with or endorsed by NaturalPoint, Valve, SimHub or any other
vendor named here.
