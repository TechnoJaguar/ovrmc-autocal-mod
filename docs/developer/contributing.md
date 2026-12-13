# Contributing

This page describes the source layout, the conventions the code actually follows, and step-by-step
recipes for the most common extensions: an ini key, an action, a virtual tracker type and a
screen-correction output.

## Layout

```
CMakeLists.txt        top level: options, component selection
LICENSE               GPL-3.0
README.md
docs/                 this documentation
legacy/               upstream OpenVR-MotionCompensation sources, not built, for reference
openvr/               OpenVR SDK (headers, import library, DLL)
third-party/MinHook/  MinHook headers and prebuilt library
packaging/            release folder / zip target, installer scripts, installer tests, icon tool
src/
  shared/    math.h  settings.h  protocol.h  log.h  shared.cpp
  core/      compensator  filters  stabilizer  glitch  modifier  virtual_tracker  autocal   + tests/
  runtime/   config  hotkeys  sound  recorder  control_server                               + tests/
  driver/    driver.cpp  hooks  service  pose_math.h  manifest  resources/                  + tests/
  client/    ovrmc_client  ovrmc_ctl  client_util.h                                         + tests/
  panel/     ovrmc-panel (Qt)
  wizard/    wizard_core  motion_sender  motion_packets  vr_overlay  wizard_widget  main    + tests/
  screen/    model  engine  profile  outputs  filters  spline  clients/  app/  data/        + tests/
```

Dependencies point one way: `shared` ← `core`, `runtime` ← `driver`; `shared` ← `client` ←
`panel`, `wizard`; `core`, `runtime` ← `screen`. Keep it that way. In particular:

- `core` has no OpenVR types and no file or UI code.
- `runtime` has no OpenVR dependency.
- `wizard_core` has no Qt and no OpenVR, and does not link `core`. It mirrors the few enums it
  needs (`SolveFailure`).
- Tools never write the driver's ini. They send `SetValue` and `save_config`.

## Conventions used in the code

**Language and build**

- C++20, MSVC, `/W4 /permissive-`. No compiler extensions. Warnings are expected to be clean.
- Windows only. Win32 API directly; no Boost. Qt only in the three UI programs.
- `NOMINMAX`, `WIN32_LEAN_AND_MEAN`, `UNICODE` are defined globally. Use the `W` APIs.
- Source files are UTF-8.

**Style**

- Tabs for indentation. Lines up to about 140 characters.
- Namespaces `ovrmc`, `ovrmc::wizard`, `ovrmc::screen`, `ovrmc::detail` for private helpers and
  test hooks.
- Types `PascalCase`, functions and variables `camelCase`, members with a trailing underscore,
  constants `kPascalCase`, file names `snake_case`.
- `#pragma once`. Standard headers first, then Windows, then project headers.
- Public classes hide their state behind `struct Impl; std::unique_ptr<Impl> impl_;`.
- Each file starts with a comment that says what it is for. Comments explain *why*: units, frames,
  thread ownership, and deliberate deviations from a ported original.
- Units are stated at every interface: metres and radians inside the engine; cm, mm and degrees at
  the ini, the protocol and the telemetry. The DOF order is always sway, surge, heave, yaw, roll,
  pitch.

**Robustness**

- Nothing may throw into `vrserver`. Driver callbacks and the service loop catch everything, log
  it and carry on. The pose hook does not allocate and takes one short lock.
- Validate at the boundary: non-finite numbers and degenerate quaternions are rejected where they
  enter (`isUsable`, `validPose`, `validCommand`, the config setters).
- Settings are clamped when set, not when used.
- Files are written to a temporary name and renamed.
- Every kernel object name, registry root, port and key-state source can be replaced for tests
  (`setControlNamesForTest`, `setChannelNamesForTesting`, `setKeyStateSource`, `EngineOptions`).
  Tests must never touch a real driver, the real registry or real devices.

**Messages**

- `say(sound, fmt, …)` in the service: sets `Status.message`, logs, and plays a cue.
  `note(fmt, …)` does the same without a cue. Use `say` for things the user did or must know at
  once.
- `LOG_INFO` / `LOG_WARN` / `LOG_ERROR` / debug for the log only.
- User-facing text is plain and says what to do next. The wizard never shows a raw number without
  context.

**Safety-relevant code**

`motion_sender.*` moves a physical machine with a person in it. Changes there must keep these
properties: commanded signal and its first derivative are continuous; amplitude starts small and
is raised only on a measured response; hard caps hold whatever the rig does; it ramps to neutral
when feedback stops, on stop, and in the destructor. Add a test for any new behaviour, and say in
the change description whether it ran on real hardware.

**Tests**

Plain executables with a `check(condition, message)` helper, registered with `add_test`. New
logic in `core`, `runtime`, `client`, `wizard_core` or `screen` comes with a test in that
component's `tests/` folder. See [building.md](building.md#test-suites).

**Documentation honesty**

State what was verified and how. Code that could not be run against real hardware is marked
`UNVERIFIED` in comments (see `vr_overlay.cpp`), and the user documentation says "simulation
only". Keep doing that.

## Adding an ini key

Example: a new boolean `[compensation] my_option`.

1. **`src/shared/settings.h`**: add the field with its default and a comment with the unit to the
   right struct.

   ```cpp
   bool myOption = false;   // what it does
   ```

2. **`src/runtime/config.cpp`**, `buildTable()`: add one entry in the section where it belongs.
   The order of entries is the order in a newly created file.

   ```cpp
   t.addBool("compensation", "my_option", "one-line comment written above the key",
             [](Settings& s) -> bool& { return s.general.myOption; });
   ```

   Use `addDouble(section, key, comment, lo, hi, ref)` or `addInt` for numbers; the range is
   enforced on every set. Use `add(...)` with custom get / set lambdas for anything else (see
   `tracker.type`, `telemetry_latency_ms`).

   That is all it takes for the key to be loaded, saved, appended to existing files with its
   comment, settable through `SetValue` / `ovrmc-ctl set`, and listed by `configKeys()`.

3. **Use it.** Settings belong to the service thread. If the pose hook needs the value, add an
   atomic to `Service` and set it in `applySettings()`. If the engine needs it, read it in
   `Compensator::configure`.

4. **Optional:** show it in the desktop app (`src/panel/main_window.cpp`: `boundCheck`,
   `boundDouble`, `boundInt` take the `section.key` name). If clients need the live value, it has
   to go into `Status`, which is a protocol change (see below).

5. **Test** in `src/runtime/tests/runtime_tests.cpp` (group `config`): default, clamping, round
   trip.

6. **Document** it in [../configuration.md](../configuration.md).

## Adding an action

Example: `toggle_my_option`.

1. **`src/shared/protocol.h`**: add the enumerator to `Action`, **before `Count`**. Appending at
   the end keeps existing ids stable. Inserting in the middle renumbers the later actions, which
   breaks every client built before. If you must insert, bump the protocol version.
2. **`src/shared/shared.cpp`**: add the name to `kActionNames`. That name is the ini key under
   `[shortcuts]`, the `ovrmc-ctl action` name and what `ovrmc-ctl actions` prints.
3. **`src/runtime/config.cpp`**: add a default binding in `defaultSettings()` (`"NONE"` for
   unbound), and optionally a comment in `shortcutComment()`. The `[shortcuts]` entry itself is
   generated from the enum.
4. **`src/runtime/hotkeys.cpp`**: add it to `isRepeatable()` if holding the key should repeat it.
5. **`src/driver/service.cpp`**, `handleAction()`: implement it. Call `engine_.configure(settings_)`
   or `applySettings()` after changing settings, and report with `say(...)`.
6. **Test**: a hotkey test if it repeats; a host-harness check if it changes compensation.
7. **Document** it in [../daily-use.md](../daily-use.md) and
   [../configuration.md](../configuration.md), and in the action table of
   [protocol.md](protocol.md).

## Changing the protocol

Any change to `Command`, `Status`, `AutocalStatus`, `DeviceStatus` or `ControlBlock`:

1. Bump `kProtocolVersion` and the suffix of `kControlMappingName` together.
2. Rebuild everything. Driver, `ovrmc-ctl`, panel and wizard must ship together.
3. Add new status flags to `kStatusFlagNames` in `client_util.h` if `ovrmc-ctl status --json`
   should print them.
4. Update [protocol.md](protocol.md).

Adding a status flag bit or a new `SetValue` key does not change the layout and needs no bump.

## Adding a virtual tracker type

Example: a new motion software that publishes its rig pose in shared memory.

1. **`src/shared/protocol.h`**: add the enumerator at the end of `TrackerType`. The value is
   published in `Status.trackerType`.
2. **`src/core/virtual_tracker.cpp`**:
   - `mappingName()`: the name of the memory-mapped file.
   - `read()`: copy the raw struct out of the view and fill the `Dof` in the standard order and
     units (mm, degrees). Use `memcpy`; never read through a typed pointer into foreign memory.
   - `rigPose()`: the signs. This is the part to get right. Write down the motion software's
     convention (which direction is positive pitch, roll, yaw; which frame the translations are
     in) and express it as `fromEuler({pitch, yaw, roll})` in this project's frame (+X right, +Y
     up, −Z forward).
3. **`src/runtime/config.cpp`**: add the ini name to `kTrackerTypes`.
4. **`src/driver/service.cpp`**: add the display name to `trackerTypeName()`.
5. **`src/client/client_util.h`**: add the name there too, for `ovrmc-ctl` and the wizard.
6. **Wizard**: `probeMapping()` in `src/wizard/main.cpp`, `sourceLabel()` and the `virtualTypes`
   list in `refreshSources()` in `wizard_core.cpp`.
7. **Panel**: the type combo in `main_window.cpp`.
8. **Screen tool**: `SourceType`, `sourceTypeName`, `parseSourceType`, `trackerTypeLabel` in
   `profile.*`, the mapping to `TrackerType` and the probe list in `engine.cpp`, and the source
   combo in `app/pages.cpp`.
9. **Tests**: a `rigPose` sign test in `core_tests.cpp`; an autocal test with the new type (the
   solver is generic and finds out by itself which DOFs the type uses); a `--type` in the rig
   simulator if you want the end-to-end flow.
10. **Document** it in [../getting-started.md](../getting-started.md#choosing-a-source) and
    [../configuration.md](../configuration.md).

Wrong signs in `rigPose` are not fatal: the automatic calibration solves a gain per axis and
reports "inverted". But the default should match the software, so that manual setup works.

## Adding a screen-correction output

Example: a new protocol `Foo`.

1. **`src/screen/profile.h`**: add the switch and its settings to `OutputSettings`.
2. **`src/screen/profile.cpp`**: read and write the keys (`out.foo`, …) in the profile reader and
   writer, with ranges.
3. **`src/screen/outputs.h/.cpp`**: add a class with `open(...)`, `isOpen()`, `write(const Axes&
   pose)` and `close()`. `pose` is in opentrack's convention: TX, TY, TZ in cm, yaw, pitch, roll
   in degrees. Make every external name or port a parameter. `close()` should leave the game with
   a neutral pose.
4. **`src/screen/engine.h/.cpp`**: add an `OutputStatus` to `EngineSnapshot`; open it in
   `startOutputs()`, write it in the tick, close it in `stopOutputs()`. A failing output reports
   its error and must not stop the others. Honour `EngineOptions::dryOutputs`.
5. **`src/screen/app/pages.cpp`**: a card on the Outputs page and a row in the Home page's output
   list.
6. **Tests** in `src/screen/tests/test_io.cpp`: a new group, registered in
   `src/screen/CMakeLists.txt` (`_screen_groups`). Use loopback or private names only.
7. **`src/screen/THIRD-PARTY.md`**: if anything was ported or an interface was re-implemented,
   state the provenance and licence.
8. **Document** it in [../screen-correction.md](../screen-correction.md).

## Supporting a new SteamVR host interface

When SteamVR introduces `IVRServerDriverHost_007`, the driver logs the "Unknown host interface"
warning and the affected devices are not compensated.

1. Update `openvr/` to an SDK that declares the new interface.
2. Check that `TrackedDevicePoseUpdated` is still vtable slot 1 and that `DriverPose_t` has the
   same layout. If the layout changed, the detour's size check passes poses through untouched
   until `pose_math.h` is adapted.
3. Add the version string to `kKnownHostVersions` in `src/driver/hooks.cpp`.
4. Give the fake host in `host_harness.cpp` the new version and run the harness.
5. Test in a headset.

## Submitting changes

- One topic per change. Describe what was tested and how: unit tests, harness, simulator, real
  hardware (which headset, which motion software).
- Run `ctest` with SteamVR closed.
- Do not commit build output, personal paths, serial numbers or recordings from your rig.
- The project is GPL-3.0. Code ported from elsewhere needs a compatible licence and a notice in
  the file and, for the screen component, in `THIRD-PARTY.md`.
