// Watches every compass Noah carries — the HWT905 and the two BNO055 witnesses — and logs what
// each one does. Runs after every BNO055 poll. compass_watch.vote is the same three-way vote
// get_heading uses to drop an outlier, so what the log calls the outlier is what steering drops.
//
// Two questions, both written to logs/imu:
//
//   JUMP     Did one compass's heading move more than its own gyro says Noah turned?
//            allowed = jump_threshold_deg + |gyro_z| · dt. The gyro cannot be pulled by a
//            magnetic field, so a heading step the gyro did not feel is interference.
//
//   DISAGREE Do the compasses still agree? The median is the reading closest to all the
//            others; the one compass more than disagree_threshold_deg from it, while the
//            other two agree, is the outlier — and get_heading stops steering by it. Outvoted
//            for outlier_correct_ms, it is re-anchored to the majority (correct_outlier).
//
// Reading the logs:
//   one compass jumps alone          → that sensor or its I2C link is bad; a median would fix it
//   all compasses jump together      → the field around Noah changed; no vote can fix it
//   jumps line up with rpm           → the drivetrain is the source; distance is the cure
//   jump right after "mag calibration" → the BNO055 re-decided north on its own

function signed_diff(a, b) {
    return ((a - b + 540) % 360) - 180;
}

// A reading older than this is a compass that stopped talking. It gets no vote — a frozen
// heading would otherwise outvote the compass that is actually watching Noah turn.
const STALE_MS = 500;

// Two readings this close in time came from the same poll.
const PAIR_SAME_POLL_MS = 40;

// Every compass that has a fresh heading pointing at real north right now. The HWT905's offset
// is persisted and RTK-calibrated on undock, so it is always comparable; a BNO055 once it has
// synced (to the HWT905 on start, to the GPS truth on each RTK calibration).
function synced_compasses(white_rabbit) {
    const now = Date.now();
    const compasses = [];
    // When a BNO055 leads, imu_data is that BNO055 — it votes once, under its own name below.
    if (white_rabbit.imu_data.source !== 'bno055'
        && white_rabbit.imu_data.connected && white_rabbit.imu_data.timestamp
        && now - white_rabbit.imu_data.timestamp <= STALE_MS) {
        compasses.push({
            name: 'hwt905',
            heading: white_rabbit.imu_data.heading,
            gyro_z: white_rabbit.imu_data.angular_velocity ? white_rabbit.imu_data.angular_velocity.z : 0,
            timestamp: white_rabbit.imu_data.timestamp
        });
    }
    for (const sensor of white_rabbit.bno055.sensors) {
        if (sensor.connected && sensor.synced && sensor.timestamp && now - sensor.timestamp <= STALE_MS) {
            compasses.push({ name: sensor.name, heading: sensor.heading, gyro_z: sensor.gyro_z, timestamp: sensor.timestamp });
        }
    }
    return compasses;
}

function mean_abs_rpm(white_rabbit) {
    const rpm = white_rabbit.zling.actual_rpm_by_id;
    if (!rpm) return 0;
    return ([1, 2, 3, 4].reduce((sum, id) => sum + Math.abs(rpm[id] || 0), 0) / 4);
}

var compass_watch = function (white_rabbit) {
    const compasses = synced_compasses(white_rabbit);
    const now = Date.now();

    for (const compass of compasses) {
        const prev = white_rabbit.compass_watch_data.prev[compass.name];
        // Same timestamp = this compass has not delivered a new reading since the last look.
        if (prev && prev.timestamp !== compass.timestamp) {
            const dt_s    = (compass.timestamp - prev.timestamp) / 1000;
            const step    = signed_diff(compass.heading, prev.heading);
            const turned  = Math.max(Math.abs(compass.gyro_z), Math.abs(prev.gyro_z)) * dt_s;
            const allowed = white_rabbit.bno055.jump_threshold_deg + turned;
            if (Math.abs(step) > allowed) {
                white_rabbit.compass_watch_data.jump_count++;
                white_rabbit.compass_watch_data.last_jump = { name: compass.name, step_deg: step, gyro_deg: turned, timestamp: now };
                white_rabbit.logs.imu.log(white_rabbit,
                    `compass JUMP ${compass.name}: ${prev.heading.toFixed(1)}→${compass.heading.toFixed(1)}° ` +
                    `(${step > 0 ? '+' : ''}${step.toFixed(1)}° in ${(dt_s * 1000).toFixed(0)}ms, gyro felt ${turned.toFixed(1)}°) ` +
                    `rpm=${mean_abs_rpm(white_rabbit).toFixed(0)}`
                );
            }
        }
        white_rabbit.compass_watch_data.prev[compass.name] = compass;
    }

    if (compasses.length < 2) return;
    const vote = compass_watch.vote(white_rabbit, compasses);

    white_rabbit.compass_watch_data.median_heading = vote.median.heading;
    white_rabbit.compass_watch_data.spread_deg = vote.spread;
    white_rabbit.compass_watch_data.outlier = vote.outlier;
    correct_outlier(white_rabbit, vote, now);
    sync_pair(white_rabbit, vote);

    if (now - white_rabbit.compass_watch_data.last_log_ts >= 1000) {
        white_rabbit.compass_watch_data.last_log_ts = now;
        const headings = compasses.map(c => `${c.name}=${c.heading.toFixed(1)}`).join(' ');
        const mags = white_rabbit.bno055.sensors.filter(s => s.connected).map(s => `${s.name}:${s.calibration.mag}`).join(' ');
        white_rabbit.logs.imu.log(white_rabbit,
            `compass watch: ${headings} median=${vote.median.heading.toFixed(1)} spread=${vote.spread.toFixed(1)} ` +
            `outlier=${vote.outlier || 'none'} rpm=${mean_abs_rpm(white_rabbit).toFixed(0)} mag(${mags}) jumps=${white_rabbit.compass_watch_data.jump_count}`
        );
    }
};

// The three-way vote. The median is the reading with the smallest total angular distance to all
// the others — a plain numeric median breaks across north (359° / 1° / 2° would pick 2° and call
// 359° the outlier). The outlier is the ONE compass farther than disagree_threshold_deg from the
// median while the other two agree. Two compasses cannot say which of them is wrong, and three
// that all disagree have no majority — either way there is no outlier.
compass_watch.vote = function (white_rabbit, compasses) {
    compasses = compasses || synced_compasses(white_rabbit);
    if (compasses.length === 0) return { compasses, median: null, spread: 0, outlier: null };

    let median = compasses[0];
    let best = Infinity;
    for (const candidate of compasses) {
        const total = compasses.reduce((sum, other) => sum + Math.abs(signed_diff(other.heading, candidate.heading)), 0);
        if (total < best) { best = total; median = candidate; }
    }

    let spread = 0;
    const off = [];
    for (const compass of compasses) {
        const gap = Math.abs(signed_diff(compass.heading, median.heading));
        if (gap > spread) spread = gap;
        if (gap > white_rabbit.bno055.disagree_threshold_deg) off.push(compass);
    }
    const outlier = (compasses.length >= 3 && off.length === 1) ? off[0].name : null;

    // The circular midpoint of a pair: the two that are not the outlier, or — when only two
    // compasses are available — those two. get_heading steers by it in either case.
    const pair = outlier ? compasses.filter(c => c.name !== outlier)
        : (compasses.length === 2 ? compasses : null);
    const pair_heading = pair
        ? (pair[0].heading + signed_diff(pair[1].heading, pair[0].heading) / 2 + 360) % 360
        : null;
    // The heading the majority agrees on — only when there is an outlier to outvote.
    const majority_heading = outlier ? pair_heading : null;

    return { compasses, median, spread, outlier, majority_heading, pair_heading };
};

// The two BNO055s stay together. Once they are pair_sync_deg apart, both are set to their average
// (Scott, 2026-12-22). get_heading already steers by that average, so Noah's heading does not step.
// Agreement, not truth — the average can be wrong; the GPS calibration is what makes it right.
// Runtime only, never persisted.
function sync_pair(white_rabbit, vote) {
    if (white_rabbit.imu_data.source !== 'bno055' || vote.compasses.length !== 2
        || vote.spread < white_rabbit.bno055.pair_sync_deg) return;
    // Both read in the same poll. A chip mid-glitch holds an old heading while Noah turns, and that
    // gap is not drift.
    if (Math.abs(vote.compasses[0].timestamp - vote.compasses[1].timestamp) > PAIR_SAME_POLL_MS) return;

    for (const compass of vote.compasses) {
        const sensor = white_rabbit.bno055.sensors.find(s => s.name === compass.name);
        sensor.offset_deg = signed_diff(vote.pair_heading, sensor.heading_raw);
        sensor.heading = vote.pair_heading;
        if (white_rabbit.bno055.leader === sensor.name) {
            white_rabbit.imu.compass_offset_deg = sensor.offset_deg;
            white_rabbit.imu_data.heading = vote.pair_heading;
        }
    }
    // Both headings just moved by the sync — a step from here is a sync, not a jump.
    white_rabbit.compass_watch_data.prev = {};
    white_rabbit.compass_watch_data.pair_sync_count++;
    white_rabbit.logs.imu.log(white_rabbit,
        `compass PAIR SYNC: ${vote.compasses.map(c => `${c.name}=${c.heading.toFixed(1)}`).join(' ')} ` +
        `were ${vote.spread.toFixed(1)}° apart → both ${vote.pair_heading.toFixed(1)}° (sync #${white_rabbit.compass_watch_data.pair_sync_count})`
    );
}

// The outlier is corrected by the other two. Once the same compass has been the outlier for
// outlier_correct_ms, its offset is re-solved so it reads the majority heading — runtime only,
// never persisted: GPS consensus (compass_calibration) is the only thing that writes an offset
// to disk. The hold keeps a turn's lag (one compass a poll behind) from re-anchoring anything;
// get_heading already drops the outlier meanwhile, so steering never waits on the correction.
//
// Paused at the drop-off. From the moment Noah stops aligned (mission.delivery_heading saved, the
// arm not yet moving) until run_mission's restore re-anchors all three to that heading
// (compass_calibration.set_heading clears it), the arm on top of the HWT905 drags it off — an
// outlier that is the mechanism, not the compass. Nothing is corrected; the resync is the cure.
function correct_outlier(white_rabbit, vote, now) {
    if (!vote.outlier || white_rabbit.mission.delivery_heading !== null) {
        white_rabbit.compass_watch_data.outlier_since = null;
        return;
    }
    if (!white_rabbit.compass_watch_data.outlier_since
        || white_rabbit.compass_watch_data.outlier_since.name !== vote.outlier) {
        white_rabbit.compass_watch_data.outlier_since = { name: vote.outlier, ts: now };
        return;
    }
    if (now - white_rabbit.compass_watch_data.outlier_since.ts < white_rabbit.bno055.outlier_correct_ms) return;
    white_rabbit.compass_watch_data.outlier_since = null;

    const was = vote.compasses.find(c => c.name === vote.outlier).heading;
    let raw, offset;
    if (vote.outlier === 'hwt905') {
        raw = white_rabbit.imu_data.heading_raw;
        offset = signed_diff(vote.majority_heading, raw);
        white_rabbit.imu.compass_offset_deg = offset;
        white_rabbit.imu_data.heading = vote.majority_heading;
    } else {
        const sensor = white_rabbit.bno055.sensors.find(s => s.name === vote.outlier);
        raw = sensor.heading_raw;
        offset = signed_diff(vote.majority_heading, raw);
        sensor.offset_deg = offset;
        sensor.heading = vote.majority_heading;
    }
    // Its heading just moved by the correction — a step from here is a correction, not a jump.
    delete white_rabbit.compass_watch_data.prev[vote.outlier];
    white_rabbit.compass_watch_data.correction_count++;
    white_rabbit.logs.imu.log(white_rabbit,
        `compass CORRECTED ${vote.outlier}: ${was.toFixed(1)}→${vote.majority_heading.toFixed(1)}° ` +
        `(raw ${raw.toFixed(1)}°, offset ${offset.toFixed(1)}°) — outvoted ${white_rabbit.bno055.outlier_correct_ms}ms by ` +
        vote.compasses.filter(c => c.name !== vote.outlier).map(c => `${c.name}=${c.heading.toFixed(1)}`).join(' ')
    );
}

compass_watch.STALE_MS = STALE_MS;

module.exports = compass_watch;
