# Architecture

This page describes the components, how they depend on each other, the threads inside the driver,
the path a pose takes, and the lifecycle of the hooks. The math is in [math.md](math.md) and the
control channel in [protocol.md](protocol.md).

## Components

| Directory | Target | Kind | Depends on | Role |
|---|---|---|---|---|
| `src/shared` | `ovrmc_shared` | static lib | – | Header-only math, the `Settings` struct, the shared-memory protocol, action names, the logger. |
| `src/core` | `ovrmc_core` | static lib | shared | Compensation engine, filters, stabilizer, glitch absorber, pose modifier, virtual-tracker readers, the automatic-calibration solver. No OpenVR, no I/O apart from reading the telemetry mappings. |
| `src/runtime` | `ovrmc_runtime` | static lib | shared | ini file, keyboard shortcuts, audio cues, CSV recorder, control-channel server. Windows only, no OpenVR. |
| `src/driver` | `driver_00vrmotioncompensation` | DLL | core, runtime, MinHook, OpenVR driver headers | The SteamVR driver: hooks, pose conversion, the service thread. |
| `src/client` | `ovrmc_client`, `ovrmc-ctl` | static lib, exe | shared | Client side of the control channel and the command-line tool. |
| `src/panel` | `ovrmc-panel` | Qt 6 exe | client | Desktop app. |
| `src/wizard` | `ovrmc_wizard_logic`, `ovrmc-wizard` | static lib, Qt 6 exe | client, OpenVR client API | Setup wizard, dashboard companion, built-in telemetry sender. The logic library has no Qt and no OpenVR. |
| `src/screen` | `ovrmc_screen_core`, `ovrmc-screen`, client DLLs | static lib, Qt 6 exe, DLLs | core, runtime | Screen correction. |
| `legacy/` | – | not built | – | Upstream sources, kept for reference. |

```mermaid
flowchart LR
    subgraph vrserver.exe
        other[Other drivers<br/>lighthouse, ...] -- TrackedDevicePoseUpdated --> hook[hooks.cpp<br/>detours]
        hook --> svc[Service<br/>service.cpp]
        svc --> eng[Compensator<br/>core]
        svc --> ac[Autocal<br/>core]
        svc --> vt[VirtualTracker<br/>core]
        svc --> rt[runtime:<br/>config, hotkeys,<br/>sound, recorder]
        svc --> cs[ControlServer]
        hook -- corrected pose --> host[IVRServerDriverHost]
    end
    ms[Motion software] -- "Local\motionRigPose etc." --> vt
    cs <-- "Local\OVRMC_Control_v3" --> cl[ovrmc_client]
    cl --- ctl[ovrmc-ctl]
    cl --- panel[ovrmc-panel]
    cl --- wiz[ovrmc-wizard]
    wiz -- "UDP DiRT / SRS" --> ms
    wiz -- overlays --> steamvr[SteamVR compositor]
    ini[(ini file)] <--> rt
    ms -- same mappings --> scr[ovrmc-screen]
    ini -. import .-> scr
    scr -- "FreeTrack / TrackIR / vJoy / UDP" --> game[Game]
```

Design rules that follow from this layout:

- The driver owns the settings. Tools change them through the control channel and ask the driver
  to save. No tool writes the driver's ini. (`ovrmc-screen` reads it for the import; the desktop
  app reads it to display values the status does not carry.)
- The driver works with no client running. Shortcuts, audio cues and the ini are enough.
- The control channel never blocks the driver. Commands are polled; status is published with a
  seqlock.
- `ovrmc_core` is pure and testable without SteamVR. The driver is glue.
- The wizard logic is a state machine that produces a view model. The Qt layer only renders it and
  forwards clicks, so the whole flow runs in unit tests and against a fake driver (`demo_link.h`).

## The driver

The driver exposes no device. `HmdDriverFactory` returns one
`IServerTrackedDeviceProvider`:

| Callback | What happens |
|---|---|
| `Init` | Open `driver.log`. Create the `Service`, load the ini. If `[startup] enabled = 1`, install the hooks. Start the service thread. Always returns success: on any failure the driver stays loaded but passive, so it can never keep `vrserver` from starting. |
| `RunFrame` | `Service::registerDevices()`: read class and serial of devices that have submitted a pose. |
| `Cleanup` | Stop the service thread (compensation stops first), remove the hooks, stop the audio worker, close the log. |

The manifest sets `alwaysActivate`, and `resources/settings/default.vrsettings` gives the driver a
load priority of 1000. The folder name starts with `00`. Both aim at loading before the device
drivers, so the `GetGenericInterface` hook sees their requests.

### Threads

| Thread | Entry | Work | May block? |
|---|---|---|---|
| Pose threads (other drivers' threads) | `poseUpdatedDetour` → `Service::onPose` | Convert the pose, feed the reference or fetch the correction, rewrite the pose. | No. Atomics plus one short engine lock. No allocation. |
| `vrserver` main thread | `RunFrame` → `registerDevices` | Property reads through `IVRProperties`, at most every 0.25 s while devices are pending. | Briefly. |
| Service thread ("OVRMC service") | `Service::run` | Everything else, see below. Priority above normal. | Yes, but it holds the engine lock only for short calls. |
| Audio worker | `sound.cpp` | Plays tone patterns from memory. | Yes. |

Ownership: `Settings` belongs to the service thread. The pose hook reads only atomics derived from
it (`enabled_`, `physical_`, `zeroVelocities_`, `modifier_`, device roles, marker and probe ids).
The engine (`Compensator`) has its own mutex and is safe from any thread.

### The service loop

One iteration per millisecond with a telemetry source (a high-resolution waitable timer; plain
`Sleep` would give ~15.6 ms), every 5 ms with a physical tracker.

Every iteration:

1. Apply device-table changes (`updateRoles`).
2. Telemetry source: read the mapping, store the raw values, apply the gains, apply the latency
   (delay line for positive values), feed `engine_.updateVirtual`.
3. `tickAutocal`: add a sample to the recording (200 Hz) or to the verification statistics.
4. Handle up to 16 client commands.

Every 10 ms:

5. Poll the shortcuts and run their actions.
6. Auto-activation, connection watchdog, wizard launch, marker pose.
7. Recorder row, if recording.
8. Every 50 ms: publish the status.

Exceptions in an iteration are logged and the loop continues. If the thread ever ends, it disables
compensation, because nothing may be compensated without it.

## The pose path

```mermaid
sequenceDiagram
    participant D as Device driver thread
    participant H as poseUpdatedDetour
    participant S as Service::onPose
    participant E as Compensator
    participant V as vrserver (original function)
    D->>H: TrackedDevicePoseUpdated(id, pose)
    H->>S: handler(id, pose)
    alt id is the marker device
        S-->>H: pose replaced by the marker pose (or hidden)
    else role None (and not the probe)
        S-->>H: false (untouched)
    else role Reference
        S->>E: updatePhysical(world kinematics)
        S-->>H: false (the tracker itself is not changed)
    else role Compensated
        S->>E: noteHmd (headset only)
        S->>E: correction(time)
        E-->>S: Delta, curPos, curVel, curAngVel
        S->>E: modifyForHmd (headset, if the modifier is on)
        S-->>H: true, modified pose
    end
    H->>V: original(id, pose or modified pose)
```

Step by step for a compensated device:

1. The detour checks `size == sizeof(DriverPose_t)` and the id range. A different struct size is
   passed through untouched.
2. `onPose` returns early when the driver is disabled, the pose is invalid, the device is not
   connected, or any field the math reads is not finite (`isUsable`).
3. `toKinematics` turns the `DriverPose_t` into a world-frame pose, velocities and a sample time
   (`now + poseTimeOffset`).
4. `Compensator::correction(time)` copies the current reference state under the lock and, outside
   the lock, extrapolates it to `time`.
5. `applyCorrection` left-multiplies `Delta` onto the world-from-driver transform and corrects the
   velocities. The device's own driver-frame pose fields are not touched.
6. The detour calls the original function with the modified pose.

Roles (`updateRoles`):

| Device | Role |
|---|---|
| The reference tracker (physical source) | Reference |
| Every HMD-class device | Compensated |
| Controllers and generic trackers | Compensated only with `compensate_controllers = 1` |
| Everything else (base stations, …) | None |

Two special devices are identified by id, not by role: the **probe** (its raw pose is copied for
the automatic calibration) and the **marker device** (serial starting
`MotionPoseVirtualController`; its pose is replaced by ours).

The hook statistics in the status (`poseRateHz`, `hookMicrosAvg`, `hookMicrosMax`) cover
compensated devices only.

## Hook lifecycle

Two kinds of hooks, both installed with MinHook:

| Hook | Target | Purpose |
|---|---|---|
| `GetGenericInterface` | vtable slot 0 of the `IVRDriverContext` passed to `Init` | Sees every interface request of every driver loaded after us. When a known `IVRServerDriverHost_00x` is handed out, its pose function gets hooked. Unknown `IVRServerDriverHost_*` versions are reported once in the log. |
| `TrackedDevicePoseUpdated` | vtable slot 1 of `IVRServerDriverHost_004`, `_005`, `_006` | The pose detour. |

Details that matter:

- **Slots.** Different interface versions can be served by different functions. Each distinct
  target gets its own trampoline and its own detour instantiation (`poseUpdatedDetour<N>`, six
  slots). A target that is already hooked is not hooked twice.
- **Install order.** At `Init` the context hook is installed first. Then every known version is
  requested once, which hooks whatever this SteamVR build provides. If no host could be hooked,
  `installHooks` fails, the status shows "HOOKS FAILED" and the driver stays passive.
- **Trampoline publication.** The trampoline pointer is stored before the hook is enabled, so a
  detour never sees a null original.
- **Re-entrancy.** One host version may be implemented by forwarding to another that is also
  hooked. A thread-local depth counter makes sure the pose is corrected exactly once, by the
  outermost detour.
- **Removal.** `removeHooks` clears the handler, disables all hooks, then waits (up to about
  220 ms) until an in-flight counter shows that no thread is inside a detour. Only then is
  MinHook uninitialised. If a detour is still in flight, MinHook stays initialised and the
  `Service` object is deliberately leaked rather than freed under a running call.

What depends on SteamVR internals: the vtable slot numbers (0 and 1), the three interface version
strings, the `DriverPose_t` layout (checked by size), and the pose conventions in
[math.md](math.md#driverpose_t). A new `IVRServerDriverHost_007` needs an entry in
`kKnownHostVersions` after checking that the slot is unchanged.

## Devices and properties

The legacy driver hooked `TrackedDeviceAdded` and `Activate` to learn about devices. This one does
not. `onPose` sets a bit in `seenMask_` for every id that submits a pose. `RunFrame` then reads
`Prop_DeviceClass_Int32` and `Prop_SerialNumber_String` through `IVRProperties` until both are
available, and gives up on an id after 120 attempts (about 30 s). New devices set
`devicesDirty_`, and the service thread recomputes the roles.

## Automatic calibration in the driver

The solver (`core/autocal`) is pure. The driver side in `service.cpp` adds:

- the state machine `Idle → Capturing → Solved / Failed → Applied → Verifying → Verified`, driven
  by `CommandType::Autocal`;
- sampling at 200 Hz of raw telemetry plus the raw headset pose, or the probe pose;
- a running estimate: about once a second, as soon as there is enough movement, it solves what it
  has and publishes the result with `kAutocalLiveEstimate`;
- the physical-pivot computation and the CSV dump after a solve (`finishAutocalRecording`);
- `Apply`: write offsets, gains, latency and the solved pose into the settings, zero the filter
  strengths, calibrate onto the solved pose, set the lock as requested, save, activate;
- verification: RMS and maximum movement of the *compensated* headset pose (and of the compensated
  probe pose when a probe is selected), plus the telemetry range seen meanwhile.

The wizard never computes anything itself. It sends commands and reads `Status.autocal`.

## The wizard process

`ovrmc-wizard.exe` is one program with three faces:

| Mode | Started by | Surfaces |
|---|---|---|
| Companion (`--dashboard`) | The driver, every session | Dashboard tab. The floating panel and the desktop window appear while the wizard flow runs. Exits when SteamVR does, or 10 s after the driver stopped answering. |
| First run (`--dashboard --first-run`) | The driver while `wizard_completed = 0` | As above; opens the wizard by itself. |
| Standalone (`--force`, `--desktop`, `--demo`, `--auto`) | You or a test | Desktop window, plus the floating panel if SteamVR is running. |

A named mutex (`Local\OVRMC_Wizard_Single`) allows one instance. A second launch with `--force`
sets an event that makes the running one show the setup.

Inside:

| File | Role |
|---|---|
| `wizard_core.*` | The state machine. `tick(now)` at 20 Hz, `click(id)`, a `ViewModel` out. |
| `driver_link.h` | Interface to the driver; `ClientLink` wraps `ovrmc::Client`, `DemoLink` (`demo_link.h`) simulates driver and rig. |
| `motion_sender.*`, `motion_packets.h` | The built-in sender: its own thread, closed loop on the rig pose fed in from `Status.rig`. |
| `wizard_widget.*` | Renders the view model with Qt widgets into a 1200 × 800 image; keyboard, mouse and gaze-dwell input. |
| `vr_overlay.*`, `marker_math.h` | OpenVR overlays: dashboard tab, floating panel, marker triads. Polled at 30 Hz. |
| `rig_model.h`, `udp_listener.h` | The simulated rig used by `--demo` and the tests. |

The wizard uses `VR_Init(VRApplication_Overlay)` and only does so when `vrserver.exe` is already
running, so it never starts SteamVR.

## Screen correction

`ovrmc_screen_core` reuses `VirtualTracker` and the ini reader. `Engine` runs a 250 Hz thread:
resolve the source, read telemetry, condition it (gain, latency), run `Model::step`, write the
outputs that are open, publish a snapshot for the UI. Every kernel object name, registry root and
port is injectable, so tests and `--selftest` never touch the real ones.

The client DLLs in `src/screen/clients` are separate, tiny projects with a static CRT, built for
x64 and, when the toolset is there, for x86 through a nested configure.

## Compared with the upstream driver

The upstream sources are in `legacy/`. What changed in the rewrite:

| Area | Upstream (legacy) | This project |
|---|---|---|
| Build | VS2019 solution, hard-coded drive paths, Boost, Qt 5 | CMake, no Boost, Qt 6 for the three UI programs only |
| Hooks | `GetGenericInterface`, `TrackedDeviceAdded`, `TrackedDevicePoseUpdated`, `Activate` | `GetGenericInterface` and `TrackedDevicePoseUpdated` only; device information read through `IVRProperties` |
| Reference velocity | Finite differences with a time stamp that was never updated (always about 0) | The tracker's own driver-reported velocities |
| Timing | Reference pose used as it is | Reference extrapolated to the compensated pose's time stamp |
| Velocities | Subtracted without the lever-arm term | Rig velocity at the device removed (`v_rig + ω_rig × r`), angular velocity in the device frame |
| Filters | Per-sample DEMA, broken slerp | EMA / DEMA / TEMA and cascaded slerp, independent of the sample rate |
| Reference sources | Physical tracker | Physical tracker, Yaw VR / Yaw GE, Sim Racing Studio, FlyPT Mover / SimHub, Roto VR |
| Control | Boost message queue, blocking | Shared memory, never blocks the driver |
| Settings | In the overlay app | ini file owned by the driver; works with no client running |
| Calibration | Manual | Automatic for telemetry sources, with wizard |

Features that follow OpenXR-MotionCompensation (OXRMC): virtual trackers with centre-of-rotation
calibration and offsets, non-neutral calibration, constant pitch, lockable reference pose,
translation and rotation filters with order 1–3 and vertical factor, input stabilizer, pose
modifier, connection-loss time-out, auto-activation with countdown, keyboard shortcuts with a
fast modifier, audio feedback, config save and reload, CSV recorder, optional controller
compensation.

Not ported from OXRMC, because they are OpenXR-specific or need rendering inside the headset:
frame-submission reversal and the eye cache, legacy mode, the crosshair overlay, chroma-key
passthrough, moving the centre of rotation with a motion controller, and the external COR
estimator. A pivot marker exists here in a different form; see
[../getting-started.md](../getting-started.md#the-marker).
