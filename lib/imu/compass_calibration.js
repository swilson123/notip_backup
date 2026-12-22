'use strict';
const fs   = require('fs');
const path = require('path');

const SETUP_PATH         = path.join(__dirname, '../../setup.json');
const SETUP_EXAMPLE_PATH = path.join(__dirname, '../../setup_example.json');

// --- Calibration design --------------------------------------------------
// RTK GPS is the truth. Every undock sets the offset from the straight post-ramp
// drive; in-mission segments then refine it by consensus. (The car-compass sync at
// undock was removed 2026-12-22 — the car compass jumps.)
//
// One calibration sample = a single straight ~1 m segment. We measure the
// distance travelled from WHEEL ODOMETRY (the same encoder feedback the voice
// nudges use), then compare the GPS bearing over that segment against the raw
// compass heading. That gives one measurement of the true offset.
//
// Guards keep the sample honest:
//   1. RTK FIXED only — every tick of the segment. On float/DGPS the position
//      wanders tens of cm to metres, so a short bearing is noise (2026-12-16:
//      float wander and 1.7 m DGPS read as a compass "error").
//   2. Two-wheel steering within MAX_STEER_DEG — a spin in place or a turn
//      breaks the segment. With nav_tuning.all_wheel_steer_enabled the gate is
//      ALL_WHEEL_MAX_STEER_DEG instead: all four wheels point the same way, so
//      Noah travels at heading + wheel angle with his nose held. That wheel
//      angle is subtracted from the GPS bearing, and it must hold steady
//      (within MAX_SEG_HEADING_CHANGE_DEG) over the segment.
//   3. Raw heading must not swing more than MAX_SEG_HEADING_CHANGE_DEG.
//   4. Odometry vs GPS cross-check — wheel-odometry and GPS distance must agree
//      within ODO_GPS_AGREE_FRAC (wheel slip / GPS jump).
//
// Consensus, not creep: the offset moves only when the last CONSENSUS_SAMPLES
// measurements agree within CONSENSUS_SPREAD_DEG — and then it moves ALL the
// way to their mean. One bad sample can't move it; a wrong undock offset is gone
// after three straight 1 m stretches. (It used to blend 30% capped at 3° per
// sample with a 30 s cooldown — an 11° wrong sync took the whole of mission 26
// and never caught up.) Every sample is measured against RAW heading, so the
// window survives an offset change; set_heading clears it, because a re-anchor
// means the raw reading itself may have shifted (the delivery arm drag).
//
// Entry points:
//   compass_calibration(white_rabbit)                  — per-tick, in-mission
//   compass_calibration.calibrate_undock_segment(...)  — bottom-of-ramp undock
//   compass_calibration.start()                        — reset between missions
const SEGMENT_DISTANCE_M       = 1.0;    // straight-line distance for one sample ("1 m ahead")
const MAX_STEER_DEG            = 5.0;    // gate: only calibrate when steering stays within this
const ALL_WHEEL_MAX_STEER_DEG  = 45.0;   // same gate when all_wheel_steer is enabled (its max angle)
const ODO_GPS_AGREE_FRAC       = 0.35;   // odometry vs GPS distance must agree within this fraction
const MAX_SEG_HEADING_CHANGE_DEG = 8.0;  // raw heading must not swing more than this over the segment
const RTK_FIXED                = 6;      // GPS_RAW_INT.fix_type — the only fix a sample is taken on
const CONSENSUS_SAMPLES        = 3;      // this many recent samples must agree...
const CONSENSUS_SPREAD_DEG     = 5.0;    // ...within this spread before the offset moves
const SAMPLE_MAX_AGE_MS        = 120000; // samples older than this no longer vote
const MIN_OFFSET_CHANGE_DEG    = 0.5;    // agreement that changes less than this isn't written
const UNDOCK_MIN_GPS_DIST_M    = 0.5;    // undock drive cut short of 1 m: below this the RTK bearing is noise

let _snapshot = null;   // { lat, lng, raw_heading, odo_pulses }
let _samples  = [];     // [{ offset, ts }] — recent ideal offsets, newest last

function signed_diff(a, b) {
    return ((a - b + 540) % 360) - 180;
}

// Wheel odometry geometry — same drivetrain constants the voice nudges measure
// with (voice_config). distance_m = avg|Δpulses| / (cpr / (π·wheel_diameter)).
function pulses_per_m(white_rabbit) {
    const vcfg = white_rabbit.voice_config || {};
    const wheel_diam_m = typeof vcfg.wheel_diameter_m === 'number' ? vcfg.wheel_diameter_m : 0.254;
    const cpr          = typeof vcfg.cpr_pulses_per_rev === 'number' ? vcfg.cpr_pulses_per_rev : 16385;
    return cpr / (Math.PI * wheel_diam_m);
}

function snapshot_pulses(white_rabbit) {
    const p = white_rabbit.zling && white_rabbit.zling.actual_position_pulses_by_id;
    if (!p) return null;
    return { 1: p[1] | 0, 2: p[2] | 0, 3: p[3] | 0, 4: p[4] | 0 };
}

// Distance (m) travelled since `start_pulses`, averaged across all four wheels.
// Returns null when there is no encoder feed to measure against.
function odo_distance_m(white_rabbit, start_pulses) {
    const now = white_rabbit.zling && white_rabbit.zling.actual_position_pulses_by_id;
    if (!now || !start_pulses) return null;
    let sum_abs_delta = 0;
    for (let id = 1; id <= 4; id++) {
        sum_abs_delta += Math.abs((now[id] | 0) - (start_pulses[id] | 0));
    }
    return (sum_abs_delta / 4) / pulses_per_m(white_rabbit);
}

function log_fn(white_rabbit) {
    return (msg) => {
        if (white_rabbit.logs && white_rabbit.logs.run_mission) {
            white_rabbit.logs.run_mission.log(white_rabbit, msg);
        } else {
            console.log(msg);
        }
    };
}

function rtk_fixed(white_rabbit) {
    return !!(white_rabbit.robot_data && white_rabbit.robot_data.GPS_RAW_INT
        && white_rabbit.robot_data.GPS_RAW_INT.fix_type === RTK_FIXED);
}

// Circular mean of a list of angles (deg), as a signed -180..180 offset.
function circular_mean(angles) {
    let s = 0, c = 0;
    for (const a of angles) { s += Math.sin(a * Math.PI / 180); c += Math.cos(a * Math.PI / 180); }
    return signed_diff(Math.atan2(s, c) * 180 / Math.PI, 0);
}

function persist_offset(new_offset, log) {
    for (const p of [SETUP_PATH, SETUP_EXAMPLE_PATH]) {
        try {
            const data = JSON.parse(fs.readFileSync(p, 'utf8'));
            if (!data.imu) data.imu = {};
            data.imu.compass_offset_deg = parseFloat(new_offset.toFixed(2));
            const tmp = p + '.tmp';
            fs.writeFileSync(tmp, JSON.stringify(data, null, 4));
            fs.renameSync(tmp, p);
        } catch (e) {
            log('compass_calibration: write failed for ' + path.basename(p) + ': ' + e.message);
        }
    }
}

// Core: one measured straight segment is one vote for the true offset. When the
// last CONSENSUS_SAMPLES votes agree, imu.compass_offset_deg moves to their mean
// and is persisted. Returns true if the sample was accepted as a vote. `odo_dist_m` of 0 (or
// null) disables the odometry/GPS cross-check (no encoder feed available).
function apply_segment(white_rabbit, start_lat, start_lng, start_raw, end_lat, end_lng, end_raw, odo_dist_m, source, force, start_wheel_deg, end_wheel_deg) {
    // `force` (undock bottom-of-ramp) bypasses the auto_calibrate master switch
    // so that calibration always takes place on undock; the correctness guards
    // below still apply so a curved drive or wheel slip can't corrupt the offset.
    if (!white_rabbit.imu || (!force && white_rabbit.imu.auto_calibrate === false)) return false;
    const log = log_fn(white_rabbit);

    if (!rtk_fixed(white_rabbit)) {
        log('compass_calibration: reject ' + source + ' — GPS not RTK fixed (fix_type='
            + (white_rabbit.robot_data.GPS_RAW_INT && white_rabbit.robot_data.GPS_RAW_INT.fix_type) + ')');
        return false;
    }

    const gps_dist_m = white_rabbit.gps_distance(start_lat, start_lng, end_lat, end_lng) * 1000;

    // Straightness guard — raw heading must not have swung over the segment.
    if (start_raw != null && end_raw != null
        && Math.abs(signed_diff(end_raw, start_raw)) > MAX_SEG_HEADING_CHANGE_DEG) {
        log('compass_calibration: reject ' + source + ' — heading swung '
            + Math.abs(signed_diff(end_raw, start_raw)).toFixed(1) + '° over segment (not straight)');
        return false;
    }

    // Odometry/GPS cross-check — a big mismatch means wheel slip or a GPS jump.
    if (odo_dist_m && odo_dist_m > 0
        && Math.abs(gps_dist_m - odo_dist_m) > ODO_GPS_AGREE_FRAC * odo_dist_m) {
        log('compass_calibration: reject ' + source + ' — odo=' + odo_dist_m.toFixed(2)
            + 'm vs gps=' + gps_dist_m.toFixed(2) + 'm disagree');
        return false;
    }

    // All-wheel steer: Noah travels at heading + wheel angle. The wheels must hold
    // steady over the segment, and their midpoint angle comes off the GPS bearing.
    const wheel_deg = ((start_wheel_deg || 0) + (end_wheel_deg || 0)) / 2;
    if (Math.abs((end_wheel_deg || 0) - (start_wheel_deg || 0)) > MAX_SEG_HEADING_CHANGE_DEG) {
        log('compass_calibration: reject ' + source + ' — all-wheel angle moved '
            + Math.abs((end_wheel_deg || 0) - (start_wheel_deg || 0)).toFixed(1) + '° over segment');
        return false;
    }

    const gps_bearing = white_rabbit.get_bearing(start_lat, start_lng, end_lat, end_lng);
    // Heading held during the segment — midpoint of start/end raw on a straight run.
    const seg_raw = (start_raw != null && end_raw != null)
        ? (start_raw + signed_diff(end_raw, start_raw) / 2 + 360) % 360
        : (end_raw != null ? end_raw : start_raw);

    const ideal_offset   = signed_diff(gps_bearing - wheel_deg, seg_raw);
    const current_offset = white_rabbit.imu.compass_offset_deg || 0;

    // One more vote. Only the recent, agreeing majority moves the offset.
    const now = Date.now();
    _samples.push({ offset: ideal_offset, ts: now });
    _samples = _samples.filter(x => now - x.ts <= SAMPLE_MAX_AGE_MS).slice(-CONSENSUS_SAMPLES);
    const votes  = _samples.map(x => x.offset);
    const mean   = circular_mean(votes);
    const spread = Math.max(0, ...votes.flatMap(v => votes.map(w => Math.abs(signed_diff(v, w)))));
    // Undock (force) is decisive: the 1 m RTK-fixed straight drive off the ramp sets the
    // offset outright — it is the only anchor since the car-compass sync was removed.
    const agreed = force || (votes.length >= CONSENSUS_SAMPLES && spread <= CONSENSUS_SPREAD_DEG);
    const new_offset = force ? ideal_offset : (agreed ? mean : current_offset);

    log(
        'compass_calibration[' + source + ']:' +
        ' odo=' + (odo_dist_m ? odo_dist_m.toFixed(2) : '--') + 'm' +
        ' gps=' + gps_dist_m.toFixed(2) + 'm' +
        ' bearing=' + gps_bearing.toFixed(1) + '°' +
        (wheel_deg ? ' wheel=' + wheel_deg.toFixed(1) + '°' : '') +
        ' raw=' + (seg_raw != null ? seg_raw.toFixed(1) : '--') + '°' +
        ' ideal_offset=' + ideal_offset.toFixed(1) + '°' +
        ' votes=[' + votes.map(v => v.toFixed(1)).join(',') + '] spread=' + spread.toFixed(1) + '°' +
        ' old=' + current_offset.toFixed(1) + '°' +
        ' new=' + new_offset.toFixed(1) + '°' +
        (force ? ' (undock RTK)' : agreed ? ' (GPS consensus)' : ' (waiting for ' + CONSENSUS_SAMPLES + ' agreeing samples)')
    );

    if (!agreed || Math.abs(signed_diff(new_offset, current_offset)) < MIN_OFFSET_CHANGE_DEG) return true;

    white_rabbit.imu.compass_offset_deg = new_offset;
    persist_offset(new_offset, log);

    // All three compasses take the GPS truth. The HWT905 learned it through its offset; every synced
    // BNO055 is anchored to that same corrected heading — not shifted by the HWT905's change, which
    // would carry along whatever each witness had drifted since its last sync. Runtime only, like
    // set_heading. An unsynced witness is still settling after a reset: it syncs to the corrected
    // HWT905 on its own (sync_to_hwt905) once it has found north.
    const truth = (white_rabbit.imu_data.heading_raw + new_offset + 360) % 360;
    for (const sensor of white_rabbit.bno055.sensors) {
        if (!sensor.synced || sensor.heading_raw === null) continue;
        sensor.offset_deg = signed_diff(truth, sensor.heading_raw);
        sensor.heading = truth;
        log('compass_calibration[' + source + ']: ' + sensor.name + ' raw=' + sensor.heading_raw.toFixed(1)
            + '° → offset=' + sensor.offset_deg.toFixed(1) + '° (GPS truth ' + truth.toFixed(1) + '°)');
    }
    // Every offset just moved — a step from here is a sync, not a jump.
    white_rabbit.compass_watch_data.prev = {};

    // Spoken confirmation each time GPS consensus moves the offset. Silenced 2026-11-09
    // (it repeated every calibration); re-enabled 2026-12-18 at Scott's request.
    // Undock speaks its own "Compass calibrated" in calibrate_undock_segment.
    if (white_rabbit.voice && !force) {
        white_rabbit.voice.say('Compass calibration complete.');
    }

    return true;
}

// In-mission, per-tick calibration. Builds a straight ~1 m segment from wheel
// odometry while steering stays within MAX_STEER_DEG (ALL_WHEEL_MAX_STEER_DEG when
// all_wheel_steer is enabled); each segment is one vote.
var compass_calibration = function (white_rabbit) {

    if (!white_rabbit.imu || white_rabbit.imu.auto_calibrate === false) return;

    // Sidewalk-follow gate open — vision steering corrections mean commanded
    // steering no longer implies Noah is actually driving straight, so the
    // GPS-bearing-vs-compass sample can't be trusted. Drop any in-progress
    // segment and wait until the gate closes again.
    if (white_rabbit.mission && white_rabbit.mission.sidewalk_follow_active === true) {
        _snapshot = null;
        return;
    }

    // Paused at the drop-off — the delivery arm drags the compasses until run_mission's
    // restore resyncs all three (set_heading clears mission.delivery_heading).
    if (white_rabbit.mission && white_rabbit.mission.delivery_heading !== null) {
        _snapshot = null;
        return;
    }

    const lat = white_rabbit.robot_data && white_rabbit.robot_data.robot_latitude;
    const lng = white_rabbit.robot_data && white_rabbit.robot_data.robot_longitude;
    const raw = white_rabbit.imu_data  && white_rabbit.imu_data.heading_raw;

    if (!lat || !lng || raw === undefined || raw === null) return;

    // RTK fixed for the whole segment — a single float/DGPS tick restarts it.
    if (!rtk_fixed(white_rabbit)) { _snapshot = null; return; }

    // Steering gate: only calibrate on (near) straight two-wheel driving. A spin in
    // place (four_wheels) or steering past MAX_STEER_DEG drops the in-progress
    // segment until he straightens out.
    if (white_rabbit.motor && white_rabbit.motor.current_steering_type !== 'two_wheels') { _snapshot = null; return; }
    const all_wheel = !!(white_rabbit.nav_tuning && white_rabbit.nav_tuning.all_wheel_steer_enabled);
    const wheel_deg = all_wheel ? (white_rabbit.motor.all_wheel_steer_deg || 0) : 0;
    const steer = all_wheel
        ? Math.abs(wheel_deg)
        : (white_rabbit.mission && white_rabbit.mission.nav_control)
            ? Math.abs(white_rabbit.mission.nav_control.last_two_wheel_steering_deg || 0)
            : 0;
    if (steer > (all_wheel ? ALL_WHEEL_MAX_STEER_DEG : MAX_STEER_DEG)) { _snapshot = null; return; }

    if (!_snapshot) {
        _snapshot = { lat, lng, raw_heading: raw, odo_pulses: snapshot_pulses(white_rabbit), wheel_deg };
        return;
    }

    // Prefer wheel odometry for the distance gate; fall back to GPS if encoders
    // are silent (cross-check is skipped in that case).
    const odo  = odo_distance_m(white_rabbit, _snapshot.odo_pulses);
    const dist = (odo != null) ? odo : white_rabbit.gps_distance(_snapshot.lat, _snapshot.lng, lat, lng) * 1000;
    if (dist < SEGMENT_DISTANCE_M) return;

    apply_segment(white_rabbit, _snapshot.lat, _snapshot.lng, _snapshot.raw_heading,
        lat, lng, raw, odo != null ? odo : 0, 'mission', false, _snapshot.wheel_deg, wheel_deg);

    // Re-snapshot from here: the next 1 m stretch is the next vote.
    _snapshot = { lat, lng, raw_heading: raw, odo_pulses: snapshot_pulses(white_rabbit), wheel_deg };
};

// Bottom-of-ramp calibration. down_the_rabbit_hole snapshots position + raw
// heading at the bottom of the ramp; as the arm raises after the straight 1 m
// post-ramp drive it calls this with that snapshot and the odometry distance it
// already measured. If the drive timed out short of 1 m it still calibrates on
// the segment driven, as long as RTK saw at least UNDOCK_MIN_GPS_DIST_M of it. Run BEFORE the undock heading is recorded so that heading
// is captured with a fresh offset. ALWAYS runs on undock — independent of the
// auto_calibrate switch (force) — so the compass is calibrated every undock.
compass_calibration.calibrate_undock_segment = function (white_rabbit, start, odo_dist_m) {
    if (!white_rabbit.imu) return false;
    if (!start || !start.lat || !start.lng || start.raw_heading == null) return false;

    const lat = white_rabbit.robot_data && white_rabbit.robot_data.robot_latitude;
    const lng = white_rabbit.robot_data && white_rabbit.robot_data.robot_longitude;
    const raw = white_rabbit.imu_data  && white_rabbit.imu_data.heading_raw;
    if (!lat || !lng || raw == null) return false;

    const gps_dist_m = white_rabbit.gps_distance(start.lat, start.lng, lat, lng) * 1000;
    const short = (odo_dist_m || gps_dist_m) < SEGMENT_DISTANCE_M * 0.95;   // drive timed out before 1 m
    if (gps_dist_m < UNDOCK_MIN_GPS_DIST_M) {
        log_fn(white_rabbit)('compass_calibration: reject undock_arm_raise — drive only '
            + gps_dist_m.toFixed(2) + 'm (< ' + UNDOCK_MIN_GPS_DIST_M + 'm), offset unchanged');
        return false;
    }

    const calibrated = apply_segment(white_rabbit, start.lat, start.lng, start.raw_heading,
        lat, lng, raw, odo_dist_m || 0, short ? 'undock_arm_raise' : 'undock', true);
    // Every successful undock calibration is announced — even when the offset barely moved.
    if (calibrated && white_rabbit.voice) white_rabbit.voice.say('Compass calibrated');
    return calibrated;
};

// Manual field calibration: the operator declares Noah's TRUE current heading
// (e.g. by voice — "set compass 360" means "you are facing 360°/north right
// now"). Solve the offset so the fused heading reads that value going forward:
// offset = signed_diff(target_heading, raw_heading). Persisted to both setup
// files. Returns the new offset, or null if there's no raw heading to anchor
// against. Clears the GPS votes: a re-anchor means the raw reading may have
// shifted (delivery arm drag), so samples measured before it no longer apply —
// GPS re-confirms from the next three straight stretches.
compass_calibration.set_heading = function (white_rabbit, target_heading_deg) {
    if (!white_rabbit.imu) return null;
    if (typeof target_heading_deg !== 'number' || !isFinite(target_heading_deg)) return null;

    const target = ((target_heading_deg % 360) + 360) % 360;
    const log = log_fn(white_rabbit);

    // The BNO055 witnesses take the same declared heading. Runtime only — every undock re-syncs.
    for (const sensor of white_rabbit.bno055.sensors) {
        if (!sensor.connected || sensor.heading_raw === null) continue;
        sensor.offset_deg = signed_diff(target, sensor.heading_raw);
        // heading moves with the offset now — otherwise a poll that read this sensor before the
        // sync hands compass_watch a stale pre-offset heading as its baseline: a false JUMP.
        sensor.heading = target;
        sensor.synced = true;
        log('compass_calibration[manual]: ' + sensor.name + ' raw=' + sensor.heading_raw.toFixed(1)
            + '° → offset=' + sensor.offset_deg.toFixed(1) + '°');
    }
    // Every offset just moved — a step from here is a sync, not a jump.
    white_rabbit.compass_watch_data.prev = {};
    white_rabbit.compass_watch_data.outlier_since = null;

    // The IMU raw heading is the only anchor — the Pixhawk compass is never used.
    const raw = white_rabbit.imu_data && white_rabbit.imu_data.heading_raw;
    if (raw === undefined || raw === null) return null;

    const new_offset = signed_diff(target, raw);
    log('compass_calibration[manual]: target=' + target.toFixed(1) + '°'
        + ' raw=' + raw.toFixed(1) + '° → offset=' + new_offset.toFixed(1) + '°');

    white_rabbit.imu.compass_offset_deg = new_offset;
    persist_offset(new_offset, log);
    _samples  = [];
    _snapshot = null;
    return new_offset;
};

// Call at each mission start: a fresh mission collects fresh votes.
compass_calibration.start = function () {
    _snapshot = null;
    _samples  = [];
};

module.exports = compass_calibration;
