# Control channel protocol (version 3)

This page specifies the shared-memory channel between the driver and its clients: object names,
layout rules, the command queue, the status block, the automatic-calibration sequence, and how to
write a client. The authoritative definition is `src/shared/protocol.h`.

## Overview

The driver creates one named file mapping that holds a `ControlBlock`. Clients open it.

| Direction | Mechanism |
|---|---|
| Client → driver | A ring of 64 command slots. Multiple producers, serialised by a named mutex. One consumer: the driver, which polls. |
| Driver → client | One `Status` struct, published about 20 times per second under a seqlock. |

The driver never waits for a client. A client never waits longer than its own timeout.

| Object | Name | Created by |
|---|---|---|
| File mapping | `Local\OVRMC_Control_v3` | Driver. Size `sizeof(ControlBlock)`. |
| Mutex | `Local\OVRMC_Control_Mutex` | Whoever comes first. Clients hold it while enqueueing. |

`Local\` means the objects live in the session's namespace. Driver and clients must run in the
same Windows session. The driver creates the mapping with a security descriptor that grants access
to authenticated users and carries a medium integrity label, so a non-elevated client can still
write if `vrserver` happens to run elevated.

Constants:

| Name | Value |
|---|---|
| `kProtocolMagic` | `0x434D564F` (`'OVMC'`) |
| `kProtocolVersion` | 3 |
| `kCommandSlots` | 64 |
| `kMaxDevices` | 64 |

## Layout rules

- Plain C structs, fixed-width types only, natural alignment of the MSVC x64 ABI. Clients are
  64-bit.
- Positions in metres. Quaternions as `w, x, y, z`. Poses are in the raw tracking universe.
- DOF arrays are always `sway, surge, heave` (mm), `yaw, roll, pitch` (degrees).
- Strings are NUL-terminated `char` arrays.
- Any layout change bumps `kProtocolVersion` **and** the version suffix of the mapping name, so
  old and new builds never map each other's memory.

```c
struct ControlBlock {
    uint32_t magic;               // kProtocolMagic
    uint32_t version;             // kProtocolVersion
    uint32_t size;                // sizeof(ControlBlock)
    uint32_t driverPid;
    volatile long writeIndex;     // advanced by clients
    volatile long readIndex;      // advanced by the driver
    volatile long statusSeq;      // seqlock: odd = write in progress
    uint32_t reserved;
    Command commands[64];
    Status status;
};
```

## Commands

```c
struct Command {
    uint32_t type;      // CommandType
    uint32_t action;    // Action or AutocalCommand
    uint32_t flags;
    uint32_t reserved;
    double   value;
    char     text[104]; // NUL-terminated
};
```

| `type` | Name | Fields | Effect |
|---|---|---|---|
| 1 | `Action` | `action` = `Action` id, `flags` bit 0 = fast modifier | Same as pressing that shortcut. |
| 2 | `SetValue` | `text` = `"section.key=value"` | Sets one setting by its ini name. Range-checked. Applies at once, not saved. |
| 3 | `SetActive` | `value` ≠ 0 activates, 0 deactivates | Explicit, unlike the toggle action. |
| 4 | `Autocal` | `action` = `AutocalCommand`, `flags` bit 0 = lock the reference pose (for `Apply`) | See below. |

### Enqueueing

```
WaitForSingleObject(mutex, timeout)          // WAIT_ABANDONED is fine: you own it now
if (writeIndex − readIndex < 64) {           // unsigned arithmetic
    commands[writeIndex % 64] = command;     // write the whole slot first
    InterlockedIncrement(&writeIndex);       // then publish it
}
ReleaseMutex(mutex)
```

The slot is published only after it is completely written, so the queue stays consistent even if
a client dies while holding the mutex.

### What the driver does with a command

It handles up to 16 commands per millisecond tick. Before use it validates each one: the text is
forced to be NUL-terminated and must not contain control characters; an `Action` id must be in
range; `SetValue` needs `key=value` with a non-empty key; `value` must be finite. Invalid commands
are dropped. The driver keeps its own read index and never trusts the shared one.

There is no per-command reply. The effect shows in the status, and the last user-visible event is
in `Status.message`. `ovrmc-ctl` waits up to 500 ms for the message to change.

### Actions

Ids are the enum order in `protocol.h`, starting at 1. The names are the ini key names, available
through `actionName()` / `actionFromName()` and printed by `ovrmc-ctl actions`.

| Id | Name | Id | Name |
|---|---|---|---|
| 1 | `activate` | 14 | `offset_up` |
| 2 | `calibrate` | 15 | `offset_down` |
| 3 | `lock_reference_pose` | 16 | `offset_right` |
| 4 | `release_reference_pose` | 17 | `offset_left` |
| 5 | `translation_increase` | 18 | `rotate_right` |
| 6 | `translation_decrease` | 19 | `rotate_left` |
| 7 | `rotation_increase` | 20 | `toggle_pose_modifier` |
| 8 | `rotation_decrease` | 21 | `toggle_controllers` |
| 9 | `toggle_stabilizer` | 22 | `save_config` |
| 10 | `stabilizer_increase` | 23 | `reload_config` |
| 11 | `stabilizer_decrease` | 24 | `toggle_verbose_logging` |
| 12 | `offset_forward` | 25 | `toggle_recording` |
| 13 | `offset_back` | 26 | `log_tracker_pose` |

### SetValue keys

Every key of the ini file, as `section.key`; see [../configuration.md](../configuration.md). The
driver answers in `Status.message` with "Set key = value" or "Rejected setting key = value".

One key exists only here:

| Key | Meaning |
|---|---|
| `autocal.device` | Serial of a controller or tracker to record instead of the headset (the "probe"). Empty string clears it. The driver answers "Calibration probe: device N (serial)", "Calibration probe not found; using the headset" or "Calibration probe cleared; using the headset". |

Key plus `=` plus value must fit in 103 characters.

## Status

The driver publishes every 50 ms.

### Reading (seqlock)

```
repeat:
    before = statusSeq
    if (before is odd) retry            // write in progress
    copy = status                       // memcpy of the whole struct
    MemoryBarrier()
    if (statusSeq != before) retry
```

Limit the retries. The reference client gives up after 2000 attempts, which only happens when the
writer died mid-update.

`statusCounter` increments on every publish. If it has not changed for a second, the driver is
hung or gone. The mapping can outlive the driver while another client keeps it open, so also check
that the process `driverPid` is still running.

### Fields

```c
struct Status {
    uint32_t flags;             // StatusFlags
    uint32_t trackerType;       // 0 physical, 1 yaw, 2 srs, 3 flypt, 4 rotovr
    double translationStrength, rotationStrength, stabilizerStrength;
    double offsetForward, offsetDown, offsetRight, offsetYaw;   // cm / degrees
    PoseStatus reference;       // Ref
    PoseStatus tracker;         // Cur (filtered)
    PoseStatus delta;           // Ref * Cur^-1, identity if uncalibrated
    double poseRateHz;          // compensated pose updates per second
    double hookMicrosAvg, hookMicrosMax;
    uint64_t uptimeMs;
    uint64_t statusCounter;
    char message[128];          // last user-visible event
    PoseStatus hmd;             // raw headset pose
    double rig[6];              // latest raw telemetry
    double gain[6];             // configured gains
    double latencyMs;           // configured latency
    AutocalStatus autocal;
    DeviceStatus devices[64];   // indexed by OpenVR device id
};
```

`flags`:

| Bit | Name | Set when |
|---|---|---|
| 0 | `kStatusEnabled` | Master switch on. |
| 1 | `kStatusHooked` | The pose hook is installed. |
| 2 | `kStatusActive` | Compensation is being applied. |
| 3 | `kStatusCalibrated` | A reference pose is set. |
| 4 | `kStatusReferenceLocked` | `load_ref_pose_from_file` is on. |
| 5 | `kStatusTrackerConnected` | A reference sample arrived within the last 0.5 s. |
| 6 | `kStatusHmdSeen` | A headset is known. |
| 7 | `kStatusStabilizer` | Input stabilizer enabled. |
| 8 | `kStatusModifier` | Pose modifier enabled. |
| 9 | `kStatusRecording` | CSV recorder running. |
| 10 | `kStatusControllers` | Controller compensation on. |
| 11 | `kStatusAutoActivatePending` | Auto-activation configured and not done yet. |
| 12 | `kStatusWizardCompleted` | `wizard_completed` is set. |
| 13 | `kStatusMarkerDevice` | A marker device is present and driven by the driver. |
| 14 | `kStatusMarkerShown` | `show_marker` is on. |

`DeviceStatus`: `present`, `deviceClass` (`vr::ETrackedDeviceClass`: 1 HMD, 2 controller,
3 generic tracker, 4 tracking reference), `role` (0 none, 1 reference, 2 compensated), `serial`
(59 characters).

### AutocalStatus

| Field | Valid | Meaning |
|---|---|---|
| `state` | always | `AutocalState`: 0 Idle, 1 Capturing, 2 Solved, 3 Failed, 4 Applied, 5 Verifying, 6 Verified. |
| `failure` | Failed | `AutocalFailure`: 1 TooFewSamples, 2 NoRigMotion, 3 NoHeadsetMotion, 4 Inconsistent. |
| `samples`, `duration`, `range[6]`, `hmdTravel` | Capturing | Progress: sample count, seconds, peak-to-peak telemetry per DOF, peak-to-peak travel of the recorded device in metres. |
| `flags` | Capturing and later | See below. |
| `cor`, `offsetForward/Down/Right/Yaw`, `gain[6]`, `latencyMs` | Solved and later, or Capturing with `kAutocalLiveEstimate` | The result. |
| `pivotForward/Down/Right`, `pivotWorld[3]`, `pivotValid` | as above | Physical pivot, relative to the headset (cm) and in the world (m). Use only when `pivotValid` ≠ 0. |
| `rmsBeforeMm`, `rmsAfterMm`, `rmsRotBeforeDeg`, `rmsRotAfterDeg` | as above | Movement in the recording, raw and with the result applied. |
| `probeDevice`, `probeFresh`, `probe` | always | Probe device id (`0xFFFFFFFF` = none), whether it delivered a pose within 0.25 s, and its latest raw pose. |
| `verifySeconds`, `verifyRmsMm`, `verifyMaxMm`, `verifyRmsDeg`, `verifyMaxDeg`, `verifyRigRange[6]` | Verifying, Verified | Residual movement of the compensated headset pose and the telemetry range meanwhile. |
| `verifyProbeRmsMm`, `verifyProbeMaxMm`, `verifyProbeSamples` | Verifying, Verified | The same for the compensated probe pose. Zero samples = not measured. |

`autocal.flags`:

| Bits | Name | Meaning |
|---|---|---|
| 0, 1, 2 | `kAutocalPitchExcited`, `RollExcited`, `YawExcited` | Enough movement of that axis recorded. |
| 3 | `kAutocalReady` | Enough to solve: one rotational axis excited, 200 samples, 3 seconds. |
| 4, 5, 6 | `kAutocalCorRight`, `CorUp`, `CorForward` | That COR component was determined by the recording. |
| 7 | `kAutocalLiveEstimate` | While Capturing: the result fields hold a running estimate, updated about once a second. |
| 8 – 13 | `1 << (kAutocalGainShift + dof)` | The gain of that DOF was solved (sway, surge, heave, yaw, roll, pitch). |

## The automatic-calibration sequence

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Capturing: Start
    Capturing --> Capturing: Start (restart)
    Capturing --> Idle: Cancel
    Capturing --> Solved: Solve, ok
    Capturing --> Failed: Solve, failed
    Solved --> Applied: Apply
    Failed --> Capturing: Start
    Applied --> Verifying: VerifyStart
    Verifying --> Verified: VerifyStop
    Verified --> Applied: Apply
    Verified --> Verifying: VerifyStart
    Solved --> Capturing: Start
    Applied --> Capturing: Start
    Verified --> Capturing: Start
```

| Command | Id | Precondition | Effect |
|---|---|---|---|
| `Start` | 1 | `tracker.type` is a telemetry type | Deactivates compensation, clears the recording, enters Capturing. Uses the probe if one is selected at this moment. |
| `Cancel` | 2 | – | Back to Idle; the recording is discarded. |
| `Solve` | 3 | Capturing | Solves, saves the recording as CSV, computes the pivot. State Solved or Failed. |
| `Apply` | 4 | Solved or Verified | Writes offsets, solved gains, latency and the solved pose into the settings; sets both filter strengths to 0; calibrates onto the solved pose; sets `load_ref_pose_from_file` to `flags & 1`; saves; activates. State Applied. |
| `VerifyStart` | 5 | Compensation active | Clears the statistics, enters Verifying. |
| `VerifyStop` | 6 | Verifying | State Verified. |

A typical client run:

1. `SetValue tracker.type=<type>`; wait for `trackerType` and `kStatusTrackerConnected`.
2. Optional: `SetValue autocal.device=<serial>`; wait for `probeFresh`.
3. `Autocal Start`; wait for `state == Capturing`.
4. The rig performs roll and pitch moves. Poll `flags`, `range`, `duration` and, with
   `kAutocalLiveEstimate`, the running result.
5. `Autocal Solve`; wait for Solved or Failed (allow ten seconds).
6. Show the result. `Autocal Apply` with `flags` bit 0 as the user chose; wait for Applied and
   `kStatusActive`.
7. Make the rig move again. `Autocal VerifyStart`; watch `verifySeconds`; `Autocal VerifyStop`.
8. `SetValue startup.wizard_completed=1`, `Action save_config`.

Timing: the driver samples at 200 Hz and keeps at most 120 000 samples (ten minutes); beyond that
the older half is thinned. With a probe, sampling pauses while the probe has not delivered a pose
for 0.25 s.

## Writing a client

### In C++

Link `ovrmc_client` and include `src/client/ovrmc_client.h`:

```cpp
#include "client/ovrmc_client.h"

ovrmc::Client client;
std::string error;
if (!client.connect(&error)) { /* "driver is not running (...)" or a mismatch text */ }

ovrmc::Status st;
if (client.status(st) && (st.flags & ovrmc::kStatusCalibrated)) { /* ... */ }

client.setActive(true);
client.sendAction(ovrmc::Action::Calibrate);
client.setValue("translation_filter.strength", "0.3");
client.sendAutocal(ovrmc::AutocalCommand::Start);
bool alive = client.driverAlive(1000);
```

No call blocks for longer than its timeout (200 ms by default), so the class is safe on a UI
thread. `client_util.h` has name tables for tracker types, device classes, roles and status flags.

### In another language

1. `OpenFileMapping(FILE_MAP_READ | FILE_MAP_WRITE, FALSE, "Local\\OVRMC_Control_v3")`. Not found
   means the driver is not running.
2. Map it. Before trusting any offset, check `magic`, then `version == 3`, then
   `size == sizeof(ControlBlock)` as your binding computes it. A size mismatch means your struct
   definitions do not match the driver's build. Refuse to continue.
3. Optionally open the process `driverPid` with `SYNCHRONIZE` to detect that it exited.
4. Read the status with the seqlock loop above.
5. To send: create or open the mutex `Local\OVRMC_Control_Mutex`, then enqueue as shown above. Zero
   the whole `Command` first.

A read-only monitor needs only `FILE_MAP_READ` and steps 1, 2 and 4.

Quick alternative for scripts: `ovrmc-ctl status --json` prints the main status fields, and
`ovrmc-ctl status --json --watch` prints one JSON object per line twice a second. The JSON does
not include the `autocal` block.

### Rules for clients

- Do not write anything but command slots and `writeIndex`.
- Do not hold the mutex across anything slow.
- Treat every string as untrusted: `message` and `serial` are NUL-terminated by the driver, but
  bound your reads by the array size anyway.
- Do not assume a command was executed. Check the status.
- Version bumps are breaking. A client built for version 2 looks for `…_v2` and will simply
  report that the driver is not running.

## History

| Version | Mapping name |
|---|---|
| 2 | `Local\OVRMC_Control_v2` |
| 3 | `Local\OVRMC_Control_v3` (current) |

The upstream driver used a Boost message queue instead and is not compatible in any way.
