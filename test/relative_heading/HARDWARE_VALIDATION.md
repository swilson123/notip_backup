# Relative heading: hardware validation

The estimator (`lib/imu/relative_heading.js`) passes 35 automated tests (`node --test test/relative_heading/`).
None of the following has been checked on Noah yet. Work through it before turning
`imu.relative_heading.use_for_navigation` on for a real delivery.

Everything below is read from `logger/<date>/<run>/relative_heading-*.log`. Once a second it logs:

```
relative heading: fused=… existing=… diff=… status=… nav=on|off hwt905=…(Δ…) bno055_0x28=…(Δ…) bno055_0x29=…(Δ…) hwt_bias=… resets=… discontinuities=…
```

Here `fused` is the new estimate, `existing` is the HWT905 magnetic heading, and `Δ` is the rotation each IMU has felt since the start.

## 1. Startup (Noah parked)
- [ ] `imu-*.log` shows `bno055_0x28: connected in IMU mode` and `bno055_0x29: connected in IMU mode`.
- [ ] No `OPR_MODE reads 0x…, not 0x8 — sensor reset` lines while the sensors sit still. A line like that
      while nothing happened would mean the reset check misreads IMU mode. If you see one, set
      `imu.bno055.mode` back to `"ndof"` and report it.
- [ ] Say "Hey Noah, set compass to <true heading>". The log should show `START from voice` with all
      three sources ready, then `status=ok`.

## 2. Sign check (unverified assumption)
All signs are `+1` in `imu.relative_heading.signs`. That rests on one observation (2026-12-15): both
BNO055 headings and the HWT905 heading increased together on the same spin. The HWT905 gyro path is new.
- [ ] Turn Noah clockwise, viewed from above, by 90°. Every `Δ` should grow by about +90. Any source
      that goes negative needs `signs.<name>: -1`.

## 3. Known-angle rotations
- [ ] Turn Noah through 90°, 180° and 360° against a marked reference (a floor tape or the sidewalk edge).
      `fused` should change by the same angle within about 2°.
- [ ] Spin through 720° and back. `fused` should return to its start within about 3°, with no
      `DISCONTINUITY` lines.
- [ ] Note how far the HWT905's `Δ` lands from the BNO055s'. Its gyro arrives at only 10 Hz, so it may lag
      on fast spins. If it is regularly more than 5° off, lower `weights.hwt905` or set
      `use_hwt905_gyro: false`.

## 4. Drift (the open question)
- [ ] Parked for 20 minutes: record how much `fused` moved. Also record `hwt_bias` once it settles.
- [ ] One full delivery with `use_for_navigation: false`: compare `fused` with the GPS course on straight
      segments. Drift over a whole mission must stay within what the sidewalk tolerates. If it exceeds
      about 5°, the design needs an absolute correction (the UM982's dual-antenna heading, `$GPTHS`) before
      it can steer.

## 5. Undock anchor
- [ ] Undock from the car: `run_mission` shows `compass synced to car`, and `relative_heading` shows
      `START from car_undock`, then `mission start — keeping the undock car anchor`.
- [ ] Noah must be still when the anchor is taken. A `WARNING Noah was turning` line means it wasn't.

## 6. Failure behavior
- [ ] Unplug one BNO055 for a few seconds, then reconnect it. Expect `gone` / `dropped`, the reconnect in
      `imu-*.log` with a new epoch, then `joined` or `RESET … re-baselined`. `fused` must not jump.
- [ ] Delivery arm cycle: `existing` should swing (the known magnetic drag), and `fused` must not.
      This is the main payoff.

## 7. Only then: steer by it
- [ ] Set `imu.relative_heading.use_for_navigation: true` in **both** setup.json and setup_example.json,
      then restart the server.
- [ ] The log should say `navigation is steering by the RELATIVE heading`. Any `FELL BACK` line means
      `get_heading` switched back to the existing heading. That is safe, but note why.

## Rollback
| What | How |
|---|---|
| Stop steering by it | `use_for_navigation: false` |
| Turn it off completely | `relative_heading.enabled: false` |
| BNO055s back to magnetic witnesses | `bno055.mode: "ndof"` |
| Remove the code | revert the commit |
