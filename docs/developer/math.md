# Math

This page documents the frames and conventions, how `DriverPose_t` is read and rewritten, the
correction and velocity formulas, timestamp alignment, the filters, the automatic calibration, the
physical-pivot computation and the screen-correction derivation. File names point at the code that
implements each part.

## Conventions

`src/shared/math.h`. Double precision throughout.

| Item | Convention |
|---|---|
| Axes | Right-handed. +X right, +Y up, −Z forward. Same as OpenVR. |
| World | The raw tracking universe of the headset's driver, gravity-aligned. Not the seated or standing universe. |
| Quaternion | `(w, x, y, z)`, Hamilton product. `a * b` rotates by `b` first, then `a`. |
| Pose | `(p, q)`. `compose(a, b)` applies `b` first, then `a`: `(a.p + a.q·b.p, a.q * b.q)`. |
| Euler | `q = Ry(yaw) · Rx(pitch) · Rz(roll)`, roll applied first. Yaw about +Y, pitch about +X, roll about +Z. |
| `yawOnly(q)` | The rotation about +Y that keeps the azimuth of the forward direction. Falls back to the up vector when looking straight up or down. |
| `logRot`, `expRot` | Quaternion ↔ rotation vector (axis × angle). |
| DOF order | `sway, surge, heave` in mm, `yaw, roll, pitch` in degrees (`DofIndex`). This is the FlyPT / SRS memory layout. |

OXRMC code was ported from DirectXMath. Two identities used when porting: OXRMC's
`Pose::Multiply(a, b)` is `compose(b, a)` here, and `XMQuaternionMultiply(a, b)` is `b * a`.

## DriverPose_t

`src/driver/pose_math.h`. The conventions relied upon were verified against the stock lighthouse
driver by the openhouse project:

| Field | Meaning |
|---|---|
| `vecPosition`, `vecVelocity` | In the driver frame. |
| `qRotation` | Device → driver. |
| `qWorldFromDriverRotation`, `vecWorldFromDriverTranslation` | Driver → world. |
| `vecAngularVelocity` | Expressed in the **device** frame. |
| `poseTimeOffset` | Sample time minus now, in seconds. |

Whether other headset drivers follow the same conventions for angular velocity is not verified.

### Reading (`toKinematics`)

```
q_wfd  = normalize(qWorldFromDriverRotation)
p_w    = vecWorldFromDriverTranslation + q_wfd · vecPosition
q_w    = normalize(q_wfd * qRotation)
v_w    = q_wfd · vecVelocity
ω_w    = q_w · vecAngularVelocity
t      = now + clamp(poseTimeOffset, −0.1, +0.1)        (NaN counts as −0.1)
```

`now` is `QueryPerformanceCounter` at the moment the hook runs.

A pose is used only if `poseIsValid`, `deviceIsConnected`, every field above is finite and both
quaternions have a squared norm above 0.25 (`isUsable`). A reference tracker sample is used only
with `TrackingResult_Running_OK`.

### Writing (`applyCorrection`)

Given the correction `Δ = (Δp, Δq)`:

```
qWorldFromDriverRotation'      = normalize(Δq * q_wfd)
vecWorldFromDriverTranslation' = Δp + Δq · T_wfd
```

That left-multiplies `Δ` onto the device's world pose without touching its driver-frame fields.
The velocities are corrected as described below. `vecAcceleration` and `vecAngularAcceleration`
are left as they are, except with `zero_velocities`, which zeroes all four velocity and
acceleration vectors.

## The correction

`src/core/compensator.*`. The engine keeps two poses in the world frame:

| Pose | Meaning |
|---|---|
| `Ref` | The reference pose, fixed at calibration. |
| `Cur` | The reference pose now: after stabilizer, filters and the tracker-stage modifier. |

```
Δ = Ref * Cur⁻¹                         (compose(Ref, inverse(Cur)))
device_world' = Δ * device_world
```

If the rig moved rigidly by `M` since calibration, then `Cur = M * Ref`, a device riding on the
rig is at `M * X`, and `Δ * M * X = Ref * Ref⁻¹ * M⁻¹ * M * X = X`. The device ends up where it
would be with the rig at its calibration pose.

With `[compensation] rotation = 0` only the translation is used: `Δ = (Ref.p − Cur.p, identity)`.

### Where Cur comes from

**Physical tracker.** `Cur` is the tracker's world pose, `Ref` its pose at calibration.

**Virtual tracker.** `Cur = Ref * Rig(dof)`, where `Ref` is the centre-of-rotation (COR) pose and
`Rig` is the rig pose in the COR's frame (`VirtualTracker::rigPose`, a port of OXRMC's
`DataToPose`). With `p, y, r` the pitch, yaw and roll angles after gains:

| Type | Rotation `q` | Translation |
|---|---|---|
| `flypt` (SimHub, FlyPT Mover) | `fromEuler(pitch = p, yaw = y, roll = −r)` | `q · (sway, heave, −surge) / 1000` |
| `srs` | `fromEuler(−p, y, r)` | `q · (sway, heave, −surge) / 1000` |
| `yaw` | `fromEuler(−p, −y, r)` | none |
| `rotovr` | `fromEuler(−p, y, r)` (only yaw is published) | none |

Note that the published translation is rotated by the rig rotation: it is expressed in the moving
rig's frame. A non-zero `constant_pitch_angle` `c` is applied as `q ← q * Rx(c)`; the position is
not affected.

Before `rigPose`, the service thread multiplies each telemetry value by its gain and applies the
latency (see [Timestamp alignment](#timestamp-alignment)).

### Calibration

`Compensator::calibrate`:

| Case | `Ref` | Forward frame `fwd` |
|---|---|---|
| Locked (`load_ref_pose_from_file`) | The saved pose. Rejected if not finite or its quaternion norm is off by more than 10⁻³. | Virtual: `yawOnly(Ref.q)`. Physical: the headset's heading. |
| Physical | The tracker's latest raw pose. | The headset's heading (the tracker's if there is no headset pose). |
| Virtual | `computeCor(...)`, below. | `Ref.q`. |

`fwd` is the yaw-only frame in which the stabilizer and the pose modifier express sway, surge,
heave, yaw, roll and pitch.

**COR from the headset and the offsets** (`computeCor`, a port of OXRMC's `GetForwardView` +
`ApplyOffsets`). With `c = (offset_right, −offset_down, −offset_forward) / 100`:

- `non_neutral_calibration = 0`:

  ```
  COR = (hmd.p, yawOnly(hmd.q)) ∘ (c, Ry(offset_yaw)),   then levelled: COR.q = yawOnly(COR.q)
  ```

- `non_neutral_calibration = 1`: the current telemetry is undone first. The offset vector is
  reduced by the rig's current translation, rotated by the rig's current pitch and roll, the
  rig's yaw is removed from the orientation, and the result is placed at the headset with a
  corrected heading. The intent is that `COR * Rig(dof_now)` puts the headset where it is now.

  One deliberate difference from OXRMC: OXRMC composes pitch and roll here in the order
  `roll * pitch`, which contradicts its own `DataToPose` (`Ry · Rx · Rz`) and misplaces the COR by
  about `pitch × roll` radians when both are non-zero. This code uses `pitch * roll`, matching
  `rigPose`, which makes the calibration exact. The switch is `kOxrmcLiteralPitchRollOrder`.

Calibration resets the whole filter pipeline and re-seeds it from the latest sample, so there is
no transient.

### Nudging the reference

`adjustReference(t, yaw)`: `Ref' = Ref ∘ (t, Ry(yaw))`. For a virtual tracker, `Cur = Ref * Rig`
follows the reference, so all pose state (filter states, `Cur`, velocities, the finite-difference
anchor) is moved rigidly by `Ref' * Ref⁻¹`. The service thread updates `tracker.offset_*` to
match, rotating the step by `offset_yaw` so that the next calibration lands on the same spot.

## Velocities

SteamVR predicts poses forward with the velocities the driver reports. If only the pose were
corrected, prediction would put part of the rig motion back. So the rig's motion is removed from
the velocities too.

The rig is a rigid body with linear velocity `v_cur` at `Cur.p` and angular velocity `ω_cur`. Its
velocity at the device's position `p_w` is

```
v_rig(p_w) = v_cur + ω_cur × (p_w − Cur.p)
```

The second term is the lever-arm term. For a headset 0.6 m above the pivot and a rig rolling at
20°/s it is about 0.2 m/s; the legacy driver left it out. The corrected fields are

```
vecVelocity'        = vecVelocity        − q_wfd⁻¹ · v_rig(p_w)
vecAngularVelocity' = vecAngularVelocity − q_w⁻¹   · ω_cur
```

using the *uncorrected* `q_wfd` and `q_w`. The linear velocity is in the driver frame; since the
new world-from-driver rotation is `Δq * q_wfd`, the world velocity becomes `Δq · (v_w − v_rig)`.
The angular velocity is in the device frame, which the correction does not change.

A driver that reports all-zero velocities gets no prediction from `vrserver`. Its velocities are
left at zero.

Where `v_cur`, `ω_cur` come from:

| Source | Velocity |
|---|---|
| Physical tracker | The tracker's own driver-reported velocities. (The legacy driver used finite differences with a time stamp that was never updated, which gave about zero.) |
| Virtual tracker | Finite differences between telemetry *changes*: when the DOF vector changes, `v = Δp / Δt` and `ω = logRot(q_new * q_old⁻¹) / Δt` against the previous change point. If the telemetry has not changed for 0.1 s, both are set to zero. |

Both then pass through the same smoothing as the pose: `v` with the per-axis translation alpha,
`ω` with the rotation alpha.

## Timestamp alignment

The reference sample and the device sample are taken at different times. With
`align_timestamps = 1`, `correction(t)` extrapolates `Cur` from its own time `t_cur` to the device
sample's time `t`:

```
dt     = clamp(t − t_cur, −0.05, +0.05)
Cur.p += v_cur · dt
Cur.q  = expRot(ω_cur · dt) * Cur.q
```

If `t − t_cur` exceeds 0.1 s the reference is considered stale: the pose is held (with the 50 ms
extrapolation that was in effect, so it does not snap back) and the velocities are zeroed. The
watchdog deactivates after `connection_timeout`.

**Telemetry latency** (`telemetry_latency_ms`, `L` in seconds; service loop):

| `L` | Meaning | Handling |
|---|---|---|
| `> 0` | The rig lags the telemetry. | Samples wait in a delay line and are fed to the engine `L` seconds later. |
| `≤ 0` | The telemetry lags the rig. | The sample is fed at once with the time stamp `now + L`, so the extrapolation above carries it forward. |

Since the extrapolation is clamped to 50 ms, a negative latency beyond that is only partly made
up. The ini accepts ±250 ms.

Samples older than the previous one are dropped. A sample more than 1 s older restarts the
pipeline (clock restart).

## Filters

Order of the stages (`Compensator::Impl::pipelinePhysical` / `pipelineVirtual`):

```
physical:  raw pose → glitch absorber → [stabilizer] → translation + rotation filter → [modifier] → Cur
virtual:   dof → [stabilizer] → Ref * Rig(dof) → translation + rotation filter → [modifier] → Cur
```

### Translation and rotation (`src/core/filters.h`)

Strength semantics follow OXRMC at 90 Hz, where `alpha = 1 − strength` per sample, made
independent of the sample rate:

```
alpha(dt) = 1 − strength^(dt · 90)            strength ≤ 0 → 1 (bypass), strength ≥ 1 → 0
```

`dt` is clamped to 0.1 s. The vertical axis uses the strength
`min(1, vertical_factor · strength)`.

Translation, with `e1, e2, e3` three cascaded exponential averages of the input:

| Order | Output |
|---|---|
| 1 (EMA) | `e1` |
| 2 (DEMA) | `2·e1 − e2` |
| 3 (TEMA) | `3·e1 − 3·e2 + e3` |

Rotation: three cascaded `slerp(state, input, alpha)` stages; the output is stage `order`.

Changing the order collapses all stages onto the current output, and a strength change keeps the
state, so neither makes the output jump.

### Stabilizer (`src/core/stabilizer.*`)

A second-order Butterworth low-pass (biquad, direct form I) per DOF. Cut-off from the strength
`s` and the per-DOF factor `f`:

```
k  = min(s · f, 1)
fc = max(0, 12.5 / (2k + 0.1) − 12.5 / 2.1)   Hz
```

| Condition | Result |
|---|---|
| `s < 0.001` or `k < 0.001` | DOF passes through. |
| `s > 0.999`, or `fc = 0` (that is `k = 1`) | DOF is blocked: output 0. |

The coefficients are computed for the measured sample rate. The rate estimate is an EMA of the
sample interval and the coefficients are recomputed when it drifts by more than 10 %. OXRMC
assumes 600 Hz; that is the starting value here. The cut-off is limited to 0.45 of the sample
rate. Gaps over 0.1 s re-seed the filters. Angles are filtered as their cosine and sine and
recombined with `atan2`, so wrap-around is harmless.

For a physical tracker there are no DOF values. The tracker pose is expressed as one through a
chart fixed at calibration: `rel = F⁻¹ * pose * G` with `F = (Ref.p, fwd)` and
`G = (0, Ref.q⁻¹ * fwd)`, then sway, surge, heave from `rel.p` and yaw, roll, pitch from
`toEuler(rel.q)`. The filtered values are converted back with the inverse.

### Glitch absorber (`src/core/glitch.*`)

Physical tracker only. For samples less than 20 ms apart that carry velocities, the expected pose
is predicted from the previous one with the trapezoidal rule:

```
p_pred = p_prev + (v_prev + v) · dt/2
q_pred = expRot((ω_prev + ω) · dt/2) * q_prev
```

A residual over 2 cm or 3° is a tracking jump. It is added to an offset that is subtracted from
all following samples and decays with a 60 ms time constant, so a step becomes a short glide. The
decaying offset is added to the reported velocities so they stay consistent.

### Pose modifier (`src/core/modifier.*`)

Both stages work in the `fwd` frame.

- Tracker stage: the rotation of `Cur` relative to `Ref` is decomposed into pitch, yaw, roll, each
  multiplied by its factor and recomposed; the translation relative to `Ref` is scaled per axis
  (x by sway, y by heave, z by surge).
- HMD stage: the same decomposition is applied to the correction `Δ` as it acts on the headset
  pose, so the headset keeps part of the rig motion.

## Automatic calibration

`src/core/autocal.*`. Input: a recording of raw telemetry and the raw pose of the headset (or of a
probe) while the rig makes small test moves.

### Model

```
Hmd(t) = Cor * Rig(gain ⊙ dof(t − latency)) * Mount
```

| Symbol | Meaning | Parameters |
|---|---|---|
| `Cor` | COR pose in the world. Its orientation is yaw-only: the rig's heading `ψ`. | position `c` (3), heading `ψ` (1) |
| `Rig` | `rigPose(type, dof, constant_pitch)`. | – |
| `gain` | Per-DOF factor between reported and actual movement. Negative = inverted. | one per excited DOF (up to 6) |
| `latency` | Seconds the real rig lags the telemetry. Clamped to ±0.25 s. | 1 |
| `Mount` | Constant pose of the headset relative to the moving platform. | position (3), orientation (3) |

At most 17 parameters. The residual of a sample has six components: the position error in metres
and the rotation-vector error multiplied by an arm length (0.3 m at first), which puts both in
metres.

### Algorithm

1. **Prepare.** Sort by time. Rebuild the telemetry as a piecewise-linear track: telemetry is
   usually published more slowly than it is sampled, so repeated values are collapsed to their
   change points. A new value first seen at a sample was published somewhere in the preceding
   interval, so it is shifted back by half of that. Held values stay flat instead of becoming a
   ramp. 0.3 s is trimmed from both ends so every candidate lag stays inside the track.
2. **Fit set.** Decimate to about 20 Hz, between 300 and 1500 samples.
3. **Excited DOFs.** A rotational DOF is used when its telemetry spans at least 1.5°, a
   translational one at 4 mm. DOFs the tracker type does not use are ignored.
4. **Coupled translations.** Some motion software (SimHub) publishes translations that are a
   deterministic function of the rotation angles, the lever arm of its own reference point. Their
   gain cannot be separated from the COR position. A translation gain is therefore solved only if
   the part of that telemetry *not* explained by a quadratic function of the excited rotation
   angles still spans 4 mm.
5. **Initial guess.** Linear regression of the headset's small pose changes on the excited DOFs,
   over a grid of 21 lags from −0.25 to +0.25 s, with a parabolic refinement of the best lag. This
   gives the latency. The heading comes from the world-space rotation axes seen during pitch and
   roll, which is only defined modulo 180°; the ambiguity is resolved by assuming the user faces
   roughly forward in the rig. Gains and signs follow from projecting the regression coefficients
   onto the expected rig response. Then a linear least squares gives the COR position and the
   mount.
6. **Refine, stage 1.** Levenberg–Marquardt on the full model with a Huber loss (threshold: three
   times the median residual), noise treated as white. Eight iterations at most.
7. **Refine, stage 2.** Head wobble is slow, coloured noise. The residuals are whitened with an
   AR(1) model (coefficient estimated from the stage-1 residuals, capped at 0.97): a posture shift
   then becomes a single outlier instead of a long run of biased samples. The arm length is
   re-estimated from the whitened position and rotation noise so both parts weigh equally. Twelve
   more iterations with a Huber threshold of twice the median.
8. **Statistics.** Residual scale `σ = median / 2.3`, with a floor of 0.3 mm. "Explained" is one
   minus the ratio of whitened residual energy to the whitened movement of the headset about its
   mean pose.

A very weak prior (σ = 0.5 m) pulls the COR towards the position implied by the currently
configured offsets. It only matters in directions the data does not constrain.

### Observability

Small roll and pitch moves do not always pin down all three COR components. The COR block of the
information matrix, with the other parameters eliminated (Schur complement), gives a predicted
standard deviation for the COR along the rig's right, up and forward axes.

| Component | Needs | Flag |
|---|---|---|
| Right | roll or yaw movement, and σ below 2.5 cm | `kAutocalCorRight` |
| Up | pitch or roll movement, and σ below 2.5 cm | `kAutocalCorUp` |
| Forward | pitch or yaw movement, and σ below 2.5 cm | `kAutocalCorForward` |

An undetermined component is replaced by the value the configured offsets imply, and the mount is
recomputed so the neutral headset pose stays the same. If neither pitch nor roll moved, the
heading is not observable and follows the configured yaw offset.

Gains that were not solved stay at 1 in the result and are not written to the settings.

### Failure rules

| `AutocalFailure` | Rule |
|---|---|
| `TooFewSamples` | Fewer than 200 samples, or under 3 s, or fewer than 50 samples in the fit set. |
| `NoRigMotion` | No DOF excited. |
| `NoHeadsetMotion` | The headset's movement, as the peak-to-peak of a sine with the same RMS, is below 20 % of the telemetry's range, for rotation and for translation. |
| `Inconsistent` | A non-finite result; a solved gain with magnitude outside 0.2 – 5; a COR more than 3 m from the neutral headset pose; or "explained" below 0.5. |

### Result

| Field | Meaning |
|---|---|
| `cor` | COR pose in the world, yaw-only orientation. |
| `hmdNeutral` | The headset pose the model predicts with the rig at neutral. |
| `offsetForward/Down/Right/Yaw` | The COR expressed the way the settings store it, relative to `hmdNeutral`. |
| `gain`, `solved[]` | Gains and which were estimated. |
| `latency` | Seconds. |
| `rmsBefore`, `rmsRotBefore` | RMS distance and angle of the raw headset pose from `hmdNeutral`. |
| `rmsAfter`, `rmsRotAfter` | The same for the pose compensated with the solved model, `Cor * Rig⁻¹ * Cor⁻¹ * Hmd`, against the compensated neutral pose. |

With a probe, the recorded device is the controller, so the solver's offsets are relative to it.
The driver re-expresses the COR against the current headset pose before reporting and applying
(`finishAutocalRecording`, `handleAutocal`).

The expected accuracy of the pivot is roughly (noise of the recorded device relative to the rig) /
(rig angle in radians). 2 mm of head wobble at 3° (0.052 rad) is about 4 cm of pivot uncertainty;
at 6° it is 2 cm. This is why the wizard asks for 3° or more and why the probe helps.

## Physical pivot

`Service::finishAutocalRecording`. The solved model reproduces the headset's motion. A rigid
motion is fully described by its rotation and the path of one point, so the point of the rig that
moves least is a physical property, whatever reference point the telemetry itself uses.

With `(R_i, t_i)` the solved rig pose (gains applied) of sample `i` in the COR frame, find the
point `x` in the COR frame that minimises

```
Σ_i | (R_i − I) · x + t_i |²
```

The normal equations are 3 × 3: `A = Σ (R_i − I)ᵀ (R_i − I)`, `b = −Σ (R_i − I)ᵀ t_i`, solved by
Cramer's rule with a tiny ridge term. Up to 3000 samples are used. The pivot is reported only when
all three COR components were determined and it lies within 5 m of the headset. It is published in
the world (`pivotWorld = Cor · x`) and relative to the headset like the offsets.

When the telemetry carries no translation, or translations that are independent of the rotations,
`x` is zero and the pivot coincides with the COR. With SimHub-style coupled translations
`t_i ≈ −(R_i − I) · x₀`, and the pivot comes out at `x₀`: the motion software's reference point is
`−x₀` away from the mechanical pivot. The compensation is correct either way, because it uses the
COR together with the published translations.

## Verification metric

`Service::tickAutocal`. While verifying, the driver computes the compensated headset pose itself,
`Δ * hmd` with `Δ = Ref * Cur⁻¹`, at 200 Hz, and accumulates the RMS and maximum of its distance
and rotation angle from the first such pose. With a probe selected it does the same for the probe
pose. The probe figure is the true compensation error; the headset figure also contains the
user's own movement in the seat.

## Screen correction

`src/screen/model.*`. Frame: the COR frame, fixed in the room. Rig pose `(R, t)` from `rigPose`.
`L` is the eye point relative to the COR, in the rig.

The eye is at `L` at neutral and at `t + R·L` when the rig has moved. Relative to the fixed
screens it moved by

```
d = t + (R − I) · L
```

The game renders the cockpit from a camera attached to the car. To make the picture show the
cockpit displaced and rotated like the physical rig, the camera must stay where the eye was at
neutral, with the room's orientation, while the car moves by `(R, t)`. Expressed relative to the
car, as head-tracking interfaces expect:

```
head rotation    = R⁻¹
head translation = R⁻¹ · (−d)
```

Output in opentrack's convention, from the head rotation matrix `M` and translation `h` (metres):

```
TX = −h.x · 100     TY = h.y · 100     TZ = h.z · 100          [cm]
yaw = atan2(M20, M00)    pitch = atan2(−M12, M11)    roll = asin(M10)     [degrees]
```

**Importing `L` from the VR calibration** (`leverArmFromTracker`). The VR calibration places the
COR from the headset: `COR.p = hmd.p + Ry(hmdYaw) · c` and `COR.q = Ry(hmdYaw + offset_yaw)`, with
`c = (right, −down, −forward) / 100`. The headset stood where the eye is, so the eye in the COR
frame is

```
L = Ry(−offset_yaw) · (−c)
```

**Mixing** for rotation-only games. A screen of width `W` subtends the game's horizontal field of
view `fov` at the distance

```
D = W / (2 · tan(fov / 2))
```

A sideways eye displacement `d_x` shifts the picture like a yaw of `atan(d_x / D)`, so

```
yaw   += −atan(d_x / D) · mix_yaw
pitch += −atan(d_y / D) · mix_pitch
```

The physically correct field of view for a screen seen from distance `E` is
`2 · atan(W / (2E))`.

**Smoothness filter.** One-pole low-pass with time constant `rc`:
`alpha = dt / (dt + rc)`, with angle wrap-around handled. Accela and EWMA are ports of opentrack's
filters with the time step passed in explicitly.

**vJoy scaling** (opentrack's): a value `v` in `[−range, +range]` maps to
`clamp((v + range) · max / (2 · range) − min, min, max)` with the axis limits `min`, `max`.

**TrackIR scaling** (interface fact): radians × 16383 / π, millimetres × 16383 / 500, clamped to
±16383.
