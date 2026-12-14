# Head-tracking axis conventions per game (TrackIR / FreeTrack)

Researched 2026-12-14. Reference convention throughout is opentrack's internal pose:
TX + = left, TY + = up, TZ + = back (cm); Yaw + = look right, Pitch + = look up, Roll + = tilt head LEFT (deg).

Confidence: **Confirmed** = a source states it (URL given). **Likely** = inferred or from general knowledge, not verified here. **Unknown** = no usable source found.

---

## 1. Does opentrack's NPClient flip any signs? **No.**

### 1a. opentrack NPClient.dll / NPClient64.dll
Source: `contrib/npclient/npclient.c`. Its `COMPILE.TXT` builds `NPClient.dll` and `NPClient64.dll` from this one file and moves them into `bin/`, which holds the shipped DLLs. The code was written by uglyDwarf (linux-track).
- https://github.com/opentrack/opentrack/blob/master/contrib/npclient/npclient.c
- https://github.com/opentrack/opentrack/blob/master/contrib/npclient/COMPILE.TXT

`NP_GetData`, lines ~309-347:

```c
y = pMemData->data.Yaw   * NP_AXIS_MAX / M_PI;
p = pMemData->data.Pitch * NP_AXIS_MAX / M_PI;
r = pMemData->data.Roll  * NP_AXIS_MAX / M_PI;

tx = pMemData->data.X * NP_AXIS_MAX / 500.;
ty = pMemData->data.Y * NP_AXIS_MAX / 500.;
tz = pMemData->data.Z * NP_AXIS_MAX / 500.;
...
data->roll  = clamp_(r);
data->pitch = clamp_(p);
data->yaw   = clamp_(y);

data->tx = clamp_(tx);
data->ty = clamp_(ty);
data->tz = clamp_(tz);
```

- `NP_AXIS_MAX` is 16383, and `clamp_` clamps to ±16383.
- Rotations: π rad maps to 16383, so ±180° is full scale.
- Translations: 500 mm (50 cm) maps to 16383.
- There are no sign flips on any axis.
- The game id is read from shared memory (`pMemData->GameId`) only for the encryption table. Nothing is done per game.

### 1b. opentrack's FreeTrack writer
Source: `proto-ft/ftnoir_protocol_ft.cpp`, `freetrack::pose()`.
https://github.com/opentrack/opentrack/blob/master/proto-ft/ftnoir_protocol_ft.cpp

```cpp
const float yaw = float(-headpose[Yaw] * d2r);
const float roll = float(headpose[Roll] * d2r);
const float tx = float(headpose[TX] * 10);
const float ty = float(headpose[TY] * 10);
const float tz = float(headpose[TZ] * 10);
...
const float pitch = float(-d2r * (is_crossing_90 ? 89.86 : headpose[Pitch]));
```

(The `Raw*` fields use slightly different signs: RawPitch is not negated. Games normally read the non-raw fields.)

### What this means
- Your chain is the same as opentrack's:
  - FreeTrack: yaw = -yaw, pitch = -pitch, roll = +roll, values in radians and mm.
  - NPClient: straight pass-through, scaled.
- So stock opentrack sends Assetto Corsa exactly the same roll sign you do. **The reversed roll in AC is not caused by a missing flip in your DLL.** Changing the DLL globally would flip roll for every TrackIR game, including the ones that are currently right.
- What remains, in this order:
  1. AC itself reads roll with the opposite sign. This is plausible: Kunos's other title, ACC, is reported to read its axes inverted compared with other TrackIR games (see the table).
  2. Your reference convention has the roll sign backwards compared with opentrack's real one (see 1c).
- **Recommended check:** feed the same roll into one or two other TrackIR games, for example DCS or ETS2 with roll enabled.
  - If they also come out reversed, the convention is the issue, and the fix is global (in your app or DLL).
  - If they come out correct, the fix belongs in a per-game override for AC (exe `acs.exe` / id 1002).

### 1c. Is opentrack's roll really "+ = tilt left"?
**Confirmed from source.** The SteamVR tracker (`tracker-steamvr/steamvr.cpp`) converts the HMD matrix as follows:

```cpp
data[TX] = (double)(-corrected.m[0][3] * c);
data[TY] = (double)(corrected.m[1][3] * c);
data[TZ] = (double)(corrected.m[2][3] * c);
...
yaw   = std::atan2(mat.m[2][0], mat.m[0][0]);
pitch = std::atan2(-mat.m[1][2], mat.m[1][1]);
roll  = std::asin(mat.m[1][0]);
```

OpenVR axes are +X right, +Y up, +Z back. Worked through, these lines give:
- TX + = left.
- TZ + = back.
- Yaw + = right, because the head's right-axis rotates toward +Z.
- Pitch + = up.
- Roll + = tilt LEFT: tilting right gives the head's +X axis a negative Y component, so `m[1][0] < 0` and roll is negative.

This matches your stated convention.

Conflicting claim: the capcam README (https://github.com/SkorczanFFF/capcam) says "Signs match opentrack: ... roll+ = right ear down". That is a third-party claim, and it contradicts the source above. Treat it as wrong unless you can verify it.

Weak supporting evidence: an Elite Dangerous forum user said opentrack showed positive roll when tilting the head left. The thread is https://forums.frontier.co.uk/threads/ed-tracker-roll-axis-inverted.438397/ (seen only via search snippet; the page returns 403).

### 1d. Other opentrack outputs (for comparison)
- **SimConnect (MSFS)** sends `Pitch = -pitch, Yaw = +yaw, Roll = +roll, TX = -tx, TZ = -tz` to `SimConnect_CameraSetRelative6DOF` (`proto-simconnect/ftnoir_protocol_sc.cpp`).
- **FlightGear** sends `h = -yaw, r = -roll, x = -tx` (`proto-flightgear/ftnoir_protocol_fg.cpp`).
- **X-Plane plugin** (Wine/posix shm path) writes roll unchanged into `sim/graphics/view/pilots_head_phi` (`x-plane-plugin/plugin.c`).

Each target API therefore needs its own signs. There is no universal "roll sign".

---

## 2. NaturalPoint's own TrackIR sign convention
- **No public documentation found.** The TrackIR Enhanced SDK is only available under NDA.
- The de facto convention is what NPClient emulators send. With opentrack + FreeTrack, that is:
  - yaw + = look LEFT
  - pitch + = look DOWN
  - roll + = tilt LEFT
  - TX + = left, TY + = up, TZ + = back
  - scaled to ±16383 = ±180° / ±50 cm
- Two partial hints, neither conclusive for roll:
  - Starshatter's open-source TrackIR client reads only pitch and yaw. It maps both with a sign inversion (`az = -yaw/16000`, `el = -pitch/8000`) and inverts X and Z. https://git.ignore.pl/starshatter/tree/Stars45/TrackIR.cpp?h=5.1.66
  - Forum users report that real TrackIR roll flips sign when the user looks behind, and that games compensate via TrueView. https://forum.il2sturmovik.com/topic/34751-trackir-issue-after-3001-reversed-roll-when-looking-behind

---

## 3. Per-game table

"Axes to invert" means: compared with what stock opentrack sends through freetrack 2.0 / NPClient (= your current output), which axes must be flipped so the camera follows the reference convention.

| Game | Exe name(s) | TrackIR id | Interface | DOF | Axes to invert vs opentrack convention | Confidence | Source URLs |
|---|---|---|---|---|---|---|---|
| Assetto Corsa | `acs.exe` | 1002 (as measured by you). In the opentrack CSV, 1002 = "Lock-On: Modern Air Combat", so AC appears to reuse LockOn's id. | TrackIR (built in, on by default) | 6DOF (your test) | **Roll** | Confirmed by your measurement. No public report found. | trackir.ini (rotation range `VALUE`, max rot = 36000/VALUE; no invert key): https://steamcommunity.com/app/244210/discussions/0/617330406662368334 |
| Assetto Corsa Competizione | `AC2-Win64-Shipping.exe` (Likely) | 8140 (CSV) | TrackIR | Rotation only in 2019 reports ("Roll, X, Y and Z not active"). Current status Unknown. | **Yaw + Pitch** (2019, v1.0.7). Another user said "all axes inverted compared to every other game". Whether this was fixed later is Unknown. | Confirmed (2019), current Unknown | https://steamcommunity.com/app/805550/discussions/0/1640919103667763673/ ; https://www.overtake.gg/threads/assetto-corsa-competizione-v1-0-7-public-update-now-live.171947/page-3 |
| Assetto Corsa EVO | Unknown | Not in CSV | TrackIR, official since EA patch v0.91 (article dated 2026-09-01). A community mod (HeadTracking.ini with InvertYaw/Pitch/Roll) existed before that. | 6 movements described (Likely 6DOF) | Unknown | Unknown | https://cpstesters.com/latest-assetto-corsa-evo-update-adds-official-trackir-support/ ; https://www.overtake.gg/downloads/assetto-corsa-evo-head-tracking.86062/ |
| Assetto Corsa Rally | Unknown | Not in CSV | Reported usable via opentrack (capcam has an ACR section). Native details Unknown. | Unknown | Unknown | Unknown | https://github.com/SkorczanFFF/capcam |
| rFactor 2 | `rFactor2.exe` (Likely) | 7402 (CSV) | TrackIR (Likely) | Likely 6DOF | None reported | Unknown | Third-party compatibility listing only: https://mysimrig.nl/en/blog/simracing/visapex-webcam-head-tracking-review/ |
| Le Mans Ultimate | `Le Mans Ultimate.exe` (Likely) | 8290 (CSV) | TrackIR + opentrack, native (user post on Steam) | Likely 6DOF | None reported | Unknown | https://steamcommunity.com/app/2399420/discussions/0/603023217322408542/ |
| Automobilista 2 | `AMS2AVX.exe` / `AMS2.exe` (Likely) | Not in CSV | TrackIR. PCGamingWiki lists yaw, pitch, roll, X, Y, Z. | 6DOF (PCGamingWiki) | None reported | Unknown | https://www.pcgamingwiki.com/wiki/Automobilista_2 |
| Project CARS 2 | `pCARS2AVX.exe` / `pCARS2.exe` (Likely) | 2826 (CSV) | TrackIR (Likely) | Likely 6DOF | None reported | Unknown | — |
| RaceRoom | `RRRE64.exe` / `RRRE.exe` (Likely) | 3905 (CSV) | TrackIR (Likely) | Unknown | None reported | Unknown | — |
| iRacing | `iRacingSim64DX11.exe` (Likely) | 14101 (CSV) | TrackIR | Likely 6DOF | None reported | Unknown | — |
| F1 24 / F1 25 (EA) | `F1_24.exe` / `F1_25.exe` (Likely) | Not in CSV for 2019+ (F1 2018 = 8114) | TrackIR ("Head Tracking with TrackIR" toggle). opentrack users enable TrackIR in freetrack 2.0 settings; mixed success reported. | Unknown | None reported | Interface Confirmed, axes Unknown | https://beam.eyeware.tech/games/f1-24/ ; https://github.com/opentrack/opentrack/discussions/1882 |
| DiRT Rally 2.0 | `dirtrally2.exe` (Likely) | Not in CSV | TrackIR (user video says it works) | Unknown | None reported | Unknown | https://www.youtube.com/watch?v=uQNO0NghN3k |
| EA WRC | `WRC.exe` (Likely) | Not in CSV | **No native TrackIR** at launch. Users fell back to joystick emulation. No patch note adding it was found. | — | — | Likely unsupported | https://steamcommunity.com/app/1849250/discussions/0/3881599865342436427/ ; https://steamcommunity.com/app/1849250/discussions/0/3941272762723906002/ |
| BeamNG.drive | `BeamNG.drive.x64.exe` (Likely) | 4525 (CSV) | TrackIR (Likely) | Unknown | None reported | Unknown | — |
| Richard Burns Rally (RSF) | `RichardBurnsRally_SSE.exe` (Likely) | 3401 (CSV) | TrackIR (Likely, via RSF) | Unknown | None reported | Unknown | — |
| Euro Truck Simulator 2 / American Truck Simulator | `eurotrucks2.exe` / `amtrucks.exe` (Likely) | 13602 / 13603 (CSV) | TrackIR (`uset g_trackir "1"`). Tobii is a separate option. | 6DOF. **Roll is off by default in game settings.** | None confirmed. Guides mention inverting *pitch* in opentrack, which is probably tracker-specific. A community opentrack profile sets `yaw-alt-axis-sign`, which is a looking-back option, not an inversion. | Unknown | https://github.com/muzakkystrg-dotcom/ets2-headtracker ; https://forum.truckersmp.com/index.php?%2Ftopic%2F103923-guide-setup-a-headtracker-using-your-webcam%2F= ; https://github.com/opentrack/profiles |
| MSFS 2020 / 2024 | `FlightSimulator.exe` / `FlightSimulator2024.exe` (Likely) | 8150 / 8151 (CSV) | TrackIR (opentrack also has a direct SimConnect output) | 6DOF | None reported for the NPClient path | Unknown | — |
| DCS World | `DCS.exe` (Likely) | 1006 (CSV) | TrackIR | 6DOF | None reported. Community opentrack profiles only use `*-alt-axis-sign` (behaviour when looking behind). | Unknown | https://github.com/opentrack/profiles |
| X-Plane 11/12 | `X-Plane.exe` (Likely) | 7701 (CSV) | TrackIR native (Windows). opentrack also has its own plugin (Linux/macOS). | 6DOF | None reported | Unknown | https://flyawaysimulation.com/ask/answers/set-up-head-tracking-x-plane-12/ |
| IL-2 Great Battles | `Il-2.exe` (Likely) | 1008 (CSV, "Battle of Stalingrad") | TrackIR + FreeTrack | 6DOF | None vs convention. Since update 3.001 (2018), roll reverses when looking behind; users fix it with relative or TrueView-style modes or by disabling roll. | Confirmed behaviour, inversion N/A | https://forum.il2sturmovik.com/topic/34751-trackir-issue-after-3001-reversed-roll-when-looking-behind ; https://forum.il2sturmovik.com/topic/34655-opentracktrackir-issues-after-update-3001/page/3/ |
| War Thunder | `aces.exe` (Likely) | Not in CSV | TrackIR | 6DOF (Likely) | Community opentrack profiles: 3 of 4 set `pitch-invert-sign=true`, but those are for Hatire/IMU trackers, so probably tracker-specific. 1 sets `roll-alt-axis-sign`. | Unknown | https://github.com/opentrack/profiles |
| Elite Dangerous | `EliteDangerous64.exe` (Likely) | 3475 (CSV) | TrackIR | 6DOF. A reply says roll in headlook mostly comes from opentrack. | Roll direction is user-configurable in game (Options > Controls > Flight Rotation > Roll Axis); users report it as "reversed". | Confirmed in-game option, default Unknown | https://forums.frontier.co.uk/threads/ed-tracker-roll-axis-inverted.438397/ ; https://forums.frontier.co.uk/threads/head-tilt-is-reversed-from-what-i-want-it-to-be.616213 |
| Star Citizen | `StarCitizen.exe` (Likely) | 3450 (CSV) | TrackIR (Head Tracking > Source: TrackIR; separate "Enable Roll in Seats / FPS") | 6DOF (Likely) | None reported | Unknown | https://robertsspaceindustries.com/spectrum/community/SC/forum/50174/thread/trackir-how-to-use-all-axis |
| Forza Motorsport / Horizon | `ForzaHorizon5.exe` etc. (Likely) | — | **No TrackIR/FreeTrack support** | — | — | Likely unsupported | — |
| Gran Turismo | console | — | Skipped | — | — | — | — |

---

## 4. Notes
- **CSV ids:**
  - From `facetracknoir supported games.csv`: ACC 8140, LMU 8290, rF2 7402, PC2 2826, R3E 3905, iRacing 14101, RBR 3401, BeamNG 4525, ETS2 13602, ATS 13603, MSFS2020 8150, MSFS2024 8151, DCS 1006, X-Plane 7701, IL-2 BoS 1008, Elite 3475, Star Citizen 3450.
  - Not in the CSV: AC original (uses 1002 = Lock-On), AC EVO, AC Rally, AMS2, F1 2019+, DiRT Rally 2.0, EA WRC, War Thunder.
- **"alt-axis-sign" vs "invert"** in opentrack profiles: `*-alt-axis-sign` changes behaviour when the head is turned past 90°, not the basic sign. `*-invert-sign` / `invert-*` is a plain inversion. Most community inversions are compensating for tracker hardware orientation (Hatire IMU, PointTracker cap), so they are not evidence about the game.
- **Lack of complaints is weak evidence.** For DCS, MSFS, X-Plane, IL-2, ETS2, rF2, iRacing and others, no reports of a default-sign mismatch were found with opentrack's freetrack/NPClient output. Since your output is identical to opentrack's, these are *Likely* correct as-is, but that is not verified.
- **Motion-rig (compensation) note:** the sign problems above are about the game reading the pose. On a rig, also check that the counter-rotation is in the right direction per game. Users report AC rig roll in the wrong direction regardless of settings, but that concerns motion-platform output, not head tracking. https://www.xsimulator.net/community/goto/post?id=159275
- **Suggested implementation:** a per-exe / per-game-id override table, initially `acs.exe` → invert roll. Then confirm ACC (possibly yaw + pitch) and the others on the rig before adding entries. Do not change NPClient globally unless a second, unrelated TrackIR game also shows reversed roll.
