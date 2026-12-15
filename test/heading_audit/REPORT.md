# Noah heading pipeline: mathematical and software audit

2026-12-15 · branch `sidewalk_vision` · no production code changed

## Bottom line

**The heading math is correct.** Every bearing, shortest-angle, offset, lever-arm and quaternion calculation in the pipeline matches an independently derived reference across all 360 integer headings. That includes 129,600 (heading, bearing) pairs through each of 13 angle-difference implementations. I found no atan2 swap, no lat/lng swap, no degree/radian mix, no 0°/360° break and no wrong-way rotation.

**The heading is still wrong because of how the compasses are used, not because of arithmetic:**

1. **Only one compass steers Noah.** `get_heading` reads the HWT905 alone. The two BNO055s are log-only witnesses. Today 0x28 isn't on the bus, and 0x29's magnetometer reports calibration 0 for the whole run. Nothing combines them.
2. **The HWT905 is pulled by Noah's own hardware.** At today's delivery (14:32:44–14:33:03) Noah was stationary at 0 rpm. The HWT905 swung **100.6° → 5.6°** while the BNO055 stayed at **101.2°**.
3. **The code models heading as `raw + one constant`, and the sources that reset that constant are often worse than the compass.** Today's car sync set 215.8°, while GPS and the operator put Noah at about 271–300°. The undock GPS calibration uses a 1 m segment, which has **8.3° of noise (1σ)** at today's RTK-float accuracy.
4. **The steering code ignores errors of a few degrees.** In GPS mode, heading errors under **5°** produce **zero** steering. Spin-alignment stops anywhere within **±6°**. In simulation a **4° compass bias puts Noah 0.47 m off the line** within 25 m, which is enough to leave a narrow sidewalk.

There is also a display problem. The Pixhawk's own heading disagrees with Noah's navigation heading by **−174° to +176°**, so anything that displays the Pixhawk heading is wrong.

## 1. Scope and method

- I traced every reader and writer of heading in `lib/`, and checked them against the field logs in `logger/`.
- **Atlas Mission Control and notip_car are not on this Pi**, so I couldn't audit the frontend or the car compass code. I covered only what reaches Noah from them (§7).
- The test suite in `test/heading_audit/heading_audit.js` drives the real production functions with synthetic input. Where the math is inline in a larger function, it lifts the exact source lines out of the file, so it tests the code as written and fails if those lines change. Every expected value comes from separately written reference math: a local east-north-up (ENU) frame with east = sin θ and north = cos θ, bearing = atan2(east, north), and signed difference = wrap₁₈₀(b − h).
- No hardware is opened. `compass_calibration` normally saves offsets to setup.json. The suite intercepts those writes and hashes setup.json and setup_example.json before and after the run; both were unchanged.

## 2. The pipeline as it runs today

```
HWT905 (UART 9600, 0x53 angle packet, yaw CCW+)
  connect_to_witmotion_hwt905.js:184   heading_raw = (−yaw + 360) % 360          CW compass frame
  connect_to_witmotion_hwt905.js:187   heading     = (heading_raw + compass_offset_deg + 360) % 360
  get_heading.js:5                     return imu_data.heading || 0               ← the one heading
      ├─ run_mission.js:836            yaw_to_waypoint = wrap(bearing − heading)
      │     ├─ |yaw| > 60°  → yaw_white_rabbit (4-wheel spin until |yaw| ≤ 6° for 3 ticks)
      │     └─ else         → 2-wheel: steer = clamp(0.4·nav_yaw + crosstrack, ±6°), 0 if |·| < 2°
      ├─ run_mission.js:349            dock heading alignment (±8°)
      ├─ yaw_..._package_delivery.js   180° delivery turn (±5°)
      ├─ follow_the_yellow_brick_road.js:170   lost-edge recovery yaw (±5°)
      ├─ pixhawk_message_handler.js:218        antenna→centre lever arm (0.36 m)
      └─ send_imu_to_pixhawk.js:20-28          ATT_POS_MOCAP quaternion → Pixhawk EKF

compass_offset_deg is written by:
  set_heading      ← car sync at undock (car + 90°), the "set compass" voice command, delivery restore
  apply_segment    ← 1 m undock segment (forced), 2 m mission segments every 30 s; change ≤ 3° each

BNO055 0x28 (absent today), 0x29 (mag cal 0) → compass_watch.js → logs only
UM982 dual-antenna GNSS → parser exists, but no port is configured, so nothing reads its heading
Sidewalk following → camera x_angle + 8° trim → steering. The compass is not used there.
```

## 3. Verified correct

| What | Equation (independently derived) | Where | Result |
|---|---|---|---|
| Waypoint bearing (2 implementations) | θ = atan2(sin Δλ·cos φ₂, cos φ₁ sin φ₂ − sin φ₁ cos φ₂ cos Δλ), normalized to [0,360) | `mission/get_bearing.js:1`, `navigation/calculate_bearing.js:11` | 2,214 cases, max error < 0.01° |
| Argument order | (lat, lng, lat, lng) at every call | all 39 `get_bearing`/`gps_distance` calls | all correct |
| Lever arm | north = d·cos θ, east = d·sin θ | `navigation/coordinates_offset.js:1` | 721 cases, correct; inputs > 360 OK |
| HWT905 frame conversion | compass = −yaw (CCW→CW), scale 180/32768, + offset once | `connect_to_witmotion_hwt905.js:173-187` | 1,825 headings × 5 offsets incl. ±180 wrap; byte-split/corrupt framing OK |
| No double offset | heading = raw + offset applied exactly once | driver :187 → `get_heading` → `send_imu_to_pixhawk` | confirmed |
| Signed heading error (13 implementations) | wrap₁₈₀(b − h) | run_mission :836, :1027, :735, :349, :629, :5; delivery :74, :31; follow :170; preform_turn :103; avoid_object :17; compass_calibration/watch `signed_diff`; journey :141; dance_utils :12 | 129,600 pairs each, all correct |
| Offset algebra | set_heading: c = wrap(target − raw); segment: c ← c + clamp(0.3·wrap(c* − c), ±3°) | `compass_calibration.js:254-288`, `:101-166` | correct, including the 179°/−179° wrap |
| Circular median | argmin Σ\|wrap(ψᵢ − ψⱼ)\| | `compass_watch.js:79-84` | 359/1/2 → 1 |
| Gyro jump check | allowed = threshold + \|ω\|·Δt, deg/s × s | `compass_watch.js:58-62` | 720° spin through north: 0 false jumps |
| Pixhawk quaternion | ZYX; yaw(q) = atan2(2(wz+xy), 1−2(y²+z²)) | `send_imu_to_pixhawk.js:20-28` | yaw(q) = heading for all 360°, with roll/pitch ≠ 0 |
| Spin direction | +error → driver side forward, passenger side back → clockwise | `yaw_white_rabbit.js:14-34` | correct |
| Shortest turn, every direction | sign(steer or spin) = sign(wrap(b − h)) | full nav decision | 129,600 combinations, 0 wrong-way |
| Roll-through blend | ψ = from + t·wrap(to − from) | `run_mission.js:11` | correct across north and at 179.9°/180.1° |

## 4. Confirmed defects

### D1. Heading comes from one compass; the others are never combined. Severity: critical.
- **Where:** `navigation/get_heading.js:4-6` reads only `imu_data.heading`. `imu/compass_watch.js:92` can only name an outlier when ≥ 3 compasses are present, and nothing reads `median_heading` anyway.
- **Evidence:** `logger/2026-12-15/3/imu-*` 14:32:44–14:33:03, rpm = 0: `hwt905=5.6 bno055_0x29=101.2 spread=95.6 outlier=none`. 0x28: `no device on I2C bus 1 — Remote I/O error`. 0x29: `mag(bno055_0x29:0)` on all 363 log lines.
- **Test:** S8 "2 compasses … no outlier can be named".
- **Corrected method:** keep a gyro-propagated heading and correct it only with absolute readings that agree with it:
  - predict: ψ̂ₖ = ψₖ₋₁ + ω_z·Δt, with ω_z in compass (CW+) sign
  - accept compass *i* only if |wrap(ψᵢ − ψ̂ₖ)| < gate (e.g. 10°)
  - fused absolute reading: ψ_abs = atan2(Σ wᵢ sin ψᵢ, Σ wᵢ cos ψᵢ), with Σwᵢ = 1 over the accepted compasses. Never take an arithmetic mean of angles.
  - update: ψₖ = ψ̂ₖ + K·wrap(ψ_abs − ψ̂ₖ), with K ≈ 0.02–0.05 per 10 Hz tick
  - if no compass is accepted, keep ψ̂ₖ (gyro only) and flag it.

### D2. The HWT905 is pulled off by Noah's own mechanism, and the model can't represent that. Severity: critical.
- **Where:** `connect_to_witmotion_hwt905.js:187` (heading = raw + one constant).
- **Evidence:**
  - Today: 95° of movement while stationary (D1).
  - 2026-12-02 13:59:58: `delivery compass restore: saved=135.4° now=274.3°`, 139° while stationary.
  - The code comment at `yaw_white_rabbit_for_package_delivery.js:50-53` already records 135–175° drags.
  - Across 19 logged undock calibrations (Nov 25 – Dec 15), the GPS bearing is 271–278° every time but one (257°, a 0.95 m segment). Over the same 19 undocks, the offset the GPS implies ranges from −173° to +63°.
- **What it means:** the relationship between raw reading and true heading changes during a run. No single offset can be right for a whole mission, and the existing "delivery compass restore" (`run_mission.js:449`) is a hand-written patch for one known case of this.
- **Fix:** the D1 filter handles it in general, because a step the gyro didn't feel is rejected. Until that exists, also hold the heading on the gyro while the arm or belt moves.

### D3. The undock car sync can set a heading that's badly wrong, or none at all. Severity: high.
- **Where:** `dock/down_the_rabbit_hole.js:44-53`, `setup.json imu.car_compass_offset = 90`.
- **Evidence (today):**
  - Undock 1 set 125.8 + 90 = **215.8°**. The operator corrected it to 300°, and the GPS bearing was 271.4°.
  - Undock 2 received no CAR_HDG at all (run 3's `CAR_HDG` log is 0 bytes). The run 2 process was still alive and receiving it.
  - The car's own reading jumped 121° → 56° → 182° within a minute (run 2, 14:23–14:24).
  - `setup_example.json` has `car_compass_offset: 0`, out of sync with setup.json.
- **Partly fixed already (today, separate change):** a stale or missing car heading is now refused and Noah says so out loud.
- **Still open:** the 90° offset itself. The data points to roughly 150–180°. Measure it rather than guess.

### D4. The undock calibration accepts a 1 m segment. Severity: high.
- **Where:** `imu/compass_calibration.js:234-245` skips the `SEGMENT_DISTANCE_M = 2.0` check that the in-mission path applies at line 219. `setup.json irlock.post_ramp_drive_distance_m = 1`.
- **Noise (Monte Carlo, matches theory σ_θ = atan(√2·σ/L)):**

  | GPS | 1 m segment | 2 m segment |
  |---|---|---|
  | RTK float (h_acc 0.10 m, today) | **8.3°** | 4.1° |
  | RTK fixed (~0.014 m) | 1.15° | 0.57° |

- The 3° step clamp limits the damage, but each undock still nudges the offset in a random direction.
- **Fix:** reject L < 2 m, or weight each sample by its noise: α = 0.3 · σ_ref² / (σ_ref² + σ_θ²).

### D5. `get_heading` reports north when it has no data, and keeps a frozen value after the sensor drops. Severity: high.
- **Where:** `navigation/get_heading.js:5` (`|| 0`). No check of `connected` or `timestamp`.
- **Test:** S5. Missing data → 0°. Disconnected for 10 s → still returns 250°.
- **Fix:** return `null` when `!connected` or the reading is older than ~500 ms. Callers must then stop rather than steer.

### D6. `calc_steering_and_rpm` wheel angles and wheel speeds describe opposite turns. Severity: medium.
- **Where:** `navigation/calc_steering_and_rpm.js:38-41` vs `:49-63`. For a positive command (which turns right, per S10 and the spin direction), the left wheels get the larger "inner" steering angle, but the left wheels get the faster "outer" speed.
- **Corrected:** for a right turn the right wheels are the inside wheels: θ_FR = θ_BR = atan(L/2 / (R − T/2)) and θ_FL = θ_BL = atan(L/2 / (R + T/2)), with signs per servo. The speeds are already correct.
- **Impact:** small in GPS mode (≤ 6° gives inside 6.8° vs outside 5.4°), larger in the sidewalk-mode branch above 20°. It causes tyre scrub and a steady yaw pull, which could be part of the "hugs the left" trim.

### D7. `calculate_bearing` creates the globals `x`, `y`, `brng`. Severity: low.
- **Where:** `navigation/calculate_bearing.js:17-19`.
- **Fix:** declare them with `const`.

### D8. The Pixhawk's heading doesn't follow the heading Noah sends it. Severity: medium (display), none (navigation).
- **Evidence:** run 3, matched by second: `VFR_HUD.heading − get_heading` has mean −33°, sd 82°, range −174° to +176° (n = 354). `GLOBAL_POSITION_INT.hdg` is the same.
- **Cause:** not the quaternion, which S9 verifies. So it's on the Pixhawk side, probably `EK3_SRC1_YAW = 6`, `VISO_TYPE = 1` or `COMPASS_USE* = 0`, which the code comment assumes but no log records.
- **Impact:** Noah navigates by `get_heading` and raw GPS, so steering isn't affected. Anything that displays the Pixhawk heading (Atlas, Mission Planner) is.

## 5. Control-layer findings (design choices, not math errors)

These are why a few degrees of compass error ends a mission on a narrow sidewalk.

| # | Finding | Where | Effect |
|---|---|---|---|
| C1 | 2-wheel steering zeroes any command under the deadband: steer = 0 when \|0.4·e\| < 2°, i.e. **\|e\| < 5°** | `run_mission.js:1043-1049` | S11: 3,238 of 129,600 cases get no correction |
| C2 | Spin-alignment stops at **±6°** (`mission_yaw_stop_deg`) and starts at **60°** (CLAUDE.md says 20°, which is out of date) | `run_mission.js:876-922`, setup.json | the sidewalk heading is entered ±6° plus the compass error |
| C3 | Sidewalk gate "already aligned" path: if the error is under 60° when the gate waypoint is reached, no spin runs and the gate opens immediately | `run_mission.js:956-965` | can enter the sidewalk up to 59° off (both openings today went through the spin path) |
| C4 | Steering trim (8°) is applied only to sidewalk steering. GPS legs get none, and the comment at `notip.js:76-80` claiming `angle_to_pwm` applies it is wrong | `carrot.js:7`, `angle_to_pwm.js` | a mechanical pull isn't corrected in GPS mode |

**Closed-loop simulation (S12).** This drives the real `nav_yaw`, steering and cross-track code over a 25 m leg, with perfect GPS. Noah starts the leg with its compass pointing at the waypoint, as after a spin.

| Compass bias | 0° | 2° | 4° | 6° | 10° |
|---|---|---|---|---|---|
| Max distance off the line (no pull) | 0.00 m | 0.31 m | **0.47 m** | 0.60 m | 0.80 m |

The cross-track term ignores errors under 0.30 m and is capped at 6°, so the error builds up to about 0.3 m before anything pushes back.

**Corrected control law:** steer = k_p·e + k_x·x_track, with no input deadband. If chatter is a problem, apply a small deadband to the *output* only (e.g. ±0.5°), and add an integrator on cross-track, clamped to a few degrees, to remove steady bias.

## 6. Suspected issues (need data from outside this Pi)

1. **Magnetic declination is never applied.** That's fine for offsets learned from GPS or Atlas, which are true-north. But if notip_car's compass is magnetic, every car sync adds about 5–6° of error here (west declination; confirm with the NOAA calculator). That alone is enough to cause a C1/C2-sized error. Needs the notip_car code.
2. **Calibration assumes Noah is driving forward.** It treats GPS course as heading and doesn't check direction of travel; reversing would give a 180° error. Missions don't currently reverse, so the risk is low.
3. **UM982 dual-antenna GNSS.**
   - It's not connected (`witmotion_mjrtk_comName` isn't in setup.json).
   - If it is connected: `witmotion_message_handler.js:256-261` keeps the last heading when the solution drops (its own comment says it shouldn't), and there's no antenna-baseline mounting offset.
4. **HWT905 gyro z is CCW+ while heading is CW+** (`connect_to_witmotion_hwt905.js:170,196`). Harmless today because `compass_watch` uses |ω|. The D1 filter must negate it.
5. **`preform_turn.js:60,67` labels positive degrees as LEFT but computes the target as start + degrees (clockwise).** It's only called with 180°, which is symmetric, so this is latent. `guided_mode_command.js:57` doesn't wrap below 0 and is unused.
6. **The `(b − h + 360) % 360` form is only correct for inputs in [0, 360).** It fails at h = 1000 (S6). Every current input is normalized, so this is latent; `wrap180` from §3 would be safe everywhere.
7. **`follow_the_yellow_brick_road.js:26` treats a steering angle of exactly 0 as "edges lost".** With the 8° trim this needs x_angle = −8.0 exactly. Negligible.
8. **Two misleading comments:**
   - `connect_to_witmotion_hwt905.js:95-96` says `send_imu_to_pixhawk` adds the offset "on top". It doesn't; the offset is applied once.
   - `imu_data.quaternion` (line 192) is built from the raw, uncorrected heading and nothing reads it.

## 7. Atlas Mission Control

- **Inbound:** a dispatch `heading_degrees` is normalized to [0,360) (`dispatch_waypoint.js:27-28`) and used as a true-north target for the sidewalk entrance (`run_mission.js:831-833`). Correct.
- **Displayed heading:** I couldn't audit it, because the frontend isn't on this Pi. If Atlas draws Noah's heading from Pixhawk telemetry (`VFR_HUD`, `GLOBAL_POSITION_INT.hdg`, `ATTITUDE.yaw`), it shows D8's wrong value, up to 180° off.
- **What to check in the frontend:**
  - the marker rotates clockwise by the heading in degrees, with 0 = north (some map libraries use counter-clockwise or radians)
  - map bearing and marker rotation aren't both applied
  - which MAVLink field feeds the marker.

## 8. Test suite

```
node test/heading_audit/heading_audit.js
```

4,892 checks in about 10 s. Results go to `test/heading_audit/results/results.csv` (suite, case, expected, actual, angular error, status, responsible function) and `summary.json`. The exit code is non-zero while any FAIL remains.

| Suite | Covers |
|---|---|
| S1 | both bearing functions, every integer bearing + boundary fractions, 2/10/100 m; global leak |
| S2 | lat/lng argument order at every call site (static scan) |
| S3 | lever-arm offset, every direction, inputs > 360 |
| S4 | HWT905 driver end to end: synthetic packets at every heading × 5 offsets, framing, gyro sign, 9-axis register bytes |
| S5 | get_heading with missing and stale data |
| S6 | 13 angle-difference implementations × 129,600 pairs, out-of-range inputs, roll-through blend |
| S7 | set_heading / segment offset algebra, wraparound, guards, GPS-bearing noise |
| S8 | compass_watch: circular median, outlier vote with 3 vs 2 compasses, stationary drag, 720° spin |
| S9 | Pixhawk quaternion yaw, all headings × 3 attitudes |
| S10 | spin direction and steering-geometry consistency |
| S11 | waypoint navigation, every heading × every waypoint direction |
| S12 | closed-loop 25 m leg with compass bias and steering pull |

Current result: 7 FAIL (D1, D4, D5 ×2, D6 ×2, D7), with the rest pass, info, design, latent or simulation.

## 9. Proposed fix order (none implemented — waiting for approval)

1. **Heading fusion (D1, D2):** the gyro-plus-gated-absolute filter from D1, inside the existing `get_heading` / `imu_data` path. No architecture change.
2. **An absolute reference that isn't magnetic:** connect the UM982 dual-antenna GNSS that already has a driver. Dual-antenna RTK heading is typically < 0.5°, independent of magnetism, and works while stationary. Use it as ψ_abs when NARROW_INT, and the magnetometers otherwise.
3. **Hardware:** restore BNO055 0x28, and calibrate 0x29's magnetometer or use it only as a second gyro.
4. **Car sync (D3):** measure `car_compass_offset`, confirm whether the car heading is true or magnetic, and sync setup_example.json.
5. **Calibration (D4):** require ≥ 2 m (or noise-weight it), and blend less when the GPS fix is float.
6. **D5:** `get_heading` returns null when stale, and callers stop.
7. **Control (C1–C3):** remove the input deadband, tighten the stop tolerance to 2–3° at the sidewalk entrance, and require \|e\| ≤ stop before the gate's "already aligned" path opens.
8. **D8:** read back the Pixhawk EKF yaw source parameters. **D6, D7** and the §6 cleanups last.
