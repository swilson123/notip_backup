// Relative heading — the car tells Noah where north is ONCE, the gyros carry it from there.
//
// EXPERIMENTAL (2026-12-15). Runs alongside the existing heading (the HWT905's magnetometer-fused
// yaw + compass_offset_deg) and never replaces it unless imu.relative_heading.use_for_navigation
// is true. Both are logged side by side in logs/relative_heading for physical testing.
//
// WHY: the BNO055s sit in a 200–300 µT field that turns with Noah (bench test 2026-12-15) and the
// delivery arm drags the HWT905's magnetometer (+138°, logger/2026-12-02). A gyro cannot be pulled
// by a magnet. The car's heading at undock is clean of Noah's field, so it is the one absolute
// reference; every degree after that is rotation the IMUs FELT.
//
// NO MAGNETOMETER EVER TOUCHES THIS ESTIMATOR:
//   bno055_0x28 / 0x29  — onboard IMU-mode fusion (gyro + accel, OPR_MODE 0x08). Their Euler
//                         heading is relative to the moment the mode started. Only read when
//                         white_rabbit.bno055.mode === 'imu'; an NDOF (magnetic) heading is refused.
//   hwt905              — its GYRO, never its yaw. The yaw is 9-axis (magnetic) because the
//                         existing estimator still needs it; connect_to_witmotion_hwt905
//                         integrates the tilt-compensated gyro yaw rate into imu_data.gyro_heading_deg.
//
// Each source i keeps total_deg — rotation felt since it was baselined — and anchor_deg, so its
// estimate is E_i = anchor_deg + total_deg. Fused heading = weighted mean of the fresh, trusted
// E_i around their circular median. With three sources the one farther than disagree_deg from
// the median is set aside as suspect; two that disagree cannot be voted on and are logged.
//
// A source that resets (new epoch), goes stale, or steps further than its own gyro allows is
// re-baselined to the CURRENT fused heading — it rejoins without moving Noah's heading. If every
// source is lost, the estimator stays lost for the rest of the mission: re-anchoring from the
// magnetic compass would break the rule above, so get_heading falls back to the existing heading.

function signed_diff(a, b) {
    return ((a - b + 540) % 360) - 180;
}

function normalize(deg) {
    return ((deg % 360) + 360) % 360;
}

// One sample from each source, or null when the source has nothing trustworthy to offer.
//   angle    — heading-direction angle (clockwise +): euler (wraps 0..360) or cumulative (unbounded)
//   ts       — when the sample was taken
//   epoch    — bumps whenever the sensor restarts its own reference (reset, reconnect, stream gap)
//   rate_dps — how fast the sensor says it is turning (bound for the discontinuity check)
function read_source(white_rabbit, source) {
    if (source.name === 'hwt905') {
        if (!white_rabbit.imu_data.connected || typeof white_rabbit.imu_data.gyro_heading_deg !== 'number'
            || !white_rabbit.imu_data.gyro_heading_ts) return null;
        return {
            angle: white_rabbit.imu_data.gyro_heading_deg,
            cumulative: true,
            ts: white_rabbit.imu_data.gyro_heading_ts,
            epoch: white_rabbit.imu_data.gyro_heading_epoch,
            rate_dps: Math.abs(white_rabbit.imu_data.heading_rate_dps || 0)
        };
    }
    for (const sensor of white_rabbit.bno055.sensors) {
        if (sensor.name !== source.name) continue;
        // An NDOF heading is magnetic — never let it in, whatever the config says.
        if (white_rabbit.bno055.mode !== 'imu' || !sensor.connected || !sensor.fusing
            || sensor.heading_raw === null || !sensor.timestamp) return null;
        return {
            angle: sensor.heading_raw,
            cumulative: false,
            ts: sensor.timestamp,
            epoch: sensor.epoch,
            rate_dps: sensor.gyro_mag_dps || 0
        };
    }
    return null;
}

function log(white_rabbit, msg) {
    if (white_rabbit.logs && white_rabbit.logs.relative_heading) {
        white_rabbit.logs.relative_heading.log(white_rabbit, msg);
    } else {
        console.log(msg);
    }
}

function set_status(white_rabbit, status, why) {
    if (white_rabbit.relative_heading_data.status === status) return;
    log(white_rabbit, `relative heading: status ${white_rabbit.relative_heading_data.status} → ${status}${why ? ' (' + why + ')' : ''}`);
    white_rabbit.relative_heading_data.status = status;
}

// Baseline a source so it reads `heading_deg` right now.
function baseline(source, sample, heading_deg) {
    source.last_angle = sample.angle;
    source.last_ts = sample.ts;
    source.last_rate_dps = sample.rate_dps;
    source.epoch = sample.epoch;
    source.total_deg = 0;
    source.anchor_deg = heading_deg;
    source.baselined = true;
    source.suspect = false;
}

function estimate(source) {
    return normalize(source.anchor_deg + source.total_deg);
}

// Circular median: the estimate with the smallest total angular distance to all the others.
function circular_median(values) {
    let best = Infinity;
    let median = values[0];
    for (const candidate of values) {
        const total = values.reduce((sum, other) => sum + Math.abs(signed_diff(other, candidate)), 0);
        if (total < best) { best = total; median = candidate; }
    }
    return median;
}

// Learn the HWT905's gyro zero-rate bias while the wheels are still and it is barely turning.
// Only for the HWT905: the BNO055's IMU-mode fusion tracks its own gyro bias.
function learn_hwt905_bias(white_rabbit, sample) {
    if (!white_rabbit.imu.relative_heading.hwt905_bias_learning) return;
    const rpm = white_rabbit.zling && white_rabbit.zling.actual_rpm_by_id;
    const wheels_still = rpm && [1, 2, 3, 4].every(id => Math.abs(rpm[id] || 0) < 1);
    if (!wheels_still || Math.abs(white_rabbit.imu_data.heading_rate_dps || 0) > 0.5) return;
    white_rabbit.relative_heading_data.hwt905_bias_dps += 0.02 * ((white_rabbit.imu_data.heading_rate_dps || 0) - white_rabbit.relative_heading_data.hwt905_bias_dps);
    white_rabbit.relative_heading_data.hwt905_bias_dps = Math.max(-0.5, Math.min(0.5, white_rabbit.relative_heading_data.hwt905_bias_dps));
}

// Fold one new sample into a baselined source. Returns false if the sample could not be trusted
// and the source was re-baselined instead.
function advance(white_rabbit, source, sample, now) {
    if (sample.ts === source.last_ts) return true; // nothing new since last look
    const dt_s = Math.max(0, (sample.ts - source.last_ts) / 1000);
    const sign = white_rabbit.imu.relative_heading.signs[source.name] === -1 ? -1 : 1;
    let step = sign * (sample.cumulative ? sample.angle - source.last_angle : signed_diff(sample.angle, source.last_angle));
    if (source.name === 'hwt905') step -= white_rabbit.relative_heading_data.hwt905_bias_dps * dt_s;

    // A step bigger than the sensor's own gyro allows is the reference moving, not Noah.
    const allowed = white_rabbit.imu.relative_heading.discontinuity_deg
        + 1.5 * Math.max(sample.rate_dps, source.last_rate_dps || 0) * dt_s;
    if (Math.abs(step) > allowed) {
        white_rabbit.relative_heading_data.discontinuity_count++;
        log(white_rabbit, `relative heading: DISCONTINUITY ${source.name} stepped ${step.toFixed(1)}° in ${(dt_s * 1000).toFixed(0)}ms ` +
            `(gyro allows ${allowed.toFixed(1)}°) — re-baselined to fused ${white_rabbit.relative_heading_data.heading.toFixed(1)}°`);
        baseline(source, sample, white_rabbit.relative_heading_data.heading);
        return false;
    }
    source.total_deg += step;
    source.last_angle = sample.angle;
    source.last_ts = sample.ts;
    source.last_rate_dps = sample.rate_dps;
    return true;
}

// Called after every sensor sample (BNO055 poll, HWT905 angle packet). Cheap: a handful of
// subtractions per source.
var relative_heading = function (white_rabbit, now) {
    if (!white_rabbit.imu.relative_heading.enabled) return;
    now = now || Date.now();
    white_rabbit.relative_heading_data.last_tick_ts = now;

    const hwt_sample = read_source(white_rabbit, { name: 'hwt905' });
    if (hwt_sample) learn_hwt905_bias(white_rabbit, hwt_sample);

    if (white_rabbit.relative_heading_data.anchor_heading === null) return; // no car heading yet
    if (white_rabbit.relative_heading_data.status === 'lost') return;      // stays lost until the next start

    const fresh = [];
    for (const source of white_rabbit.relative_heading_data.sources) {
        const sample = read_source(white_rabbit, source);
        const is_fresh = sample && (now - sample.ts) <= white_rabbit.imu.relative_heading.stale_ms;

        if (!is_fresh) {
            if (source.baselined) {
                log(white_rabbit, `relative heading: ${source.name} ${sample ? 'stale' : 'gone'} — dropped until it returns`);
                source.baselined = false;
            }
            continue;
        }

        if (!source.baselined) {
            const any_baselined = white_rabbit.relative_heading_data.sources.some(s => s.baselined);
            if (any_baselined) {
                baseline(source, sample, white_rabbit.relative_heading_data.heading);
                log(white_rabbit, `relative heading: ${source.name} joined at fused ${white_rabbit.relative_heading_data.heading.toFixed(1)}°`);
            } else if (white_rabbit.relative_heading_data.status === 'waiting'
                && now - white_rabbit.relative_heading_data.anchor_ts <= white_rabbit.imu.relative_heading.init_wait_ms) {
                // First source after a start with nothing ready — still close enough to the car reading.
                baseline(source, sample, white_rabbit.relative_heading_data.anchor_heading);
                log(white_rabbit, `relative heading: ${source.name} anchored to ${white_rabbit.relative_heading_data.anchor_source} ` +
                    `${white_rabbit.relative_heading_data.anchor_heading.toFixed(1)}° ${now - white_rabbit.relative_heading_data.anchor_ts}ms after start`);
            } else {
                continue; // nobody holds the heading — this source cannot know where it points
            }
            fresh.push(source);
            continue;
        }

        if (sample.epoch !== source.epoch) {
            white_rabbit.relative_heading_data.reset_count++;
            log(white_rabbit, `relative heading: ${source.name} RESET (epoch ${source.epoch} → ${sample.epoch}) — re-baselined to fused ` +
                `${white_rabbit.relative_heading_data.heading.toFixed(1)}°`);
            baseline(source, sample, white_rabbit.relative_heading_data.heading);
        } else {
            advance(white_rabbit, source, sample, now);
        }
        fresh.push(source);
    }

    if (fresh.length === 0) {
        if (white_rabbit.relative_heading_data.status === 'waiting') {
            if (now - white_rabbit.relative_heading_data.anchor_ts > white_rabbit.imu.relative_heading.init_wait_ms) {
                set_status(white_rabbit, 'lost', `no IMU ready within ${white_rabbit.imu.relative_heading.init_wait_ms}ms of start`);
            }
        } else {
            set_status(white_rabbit, 'lost', 'every IMU dropped — rotation since then is unknown');
        }
        return;
    }

    // Three or more: the one far from the median is set aside. Two cannot outvote each other.
    const median = circular_median(fresh.map(estimate));
    let disagree = false;
    for (const source of fresh) {
        const off = Math.abs(signed_diff(estimate(source), median));
        if (fresh.length >= 3) {
            if (!source.suspect && off > white_rabbit.imu.relative_heading.disagree_deg) {
                source.suspect = true;
                log(white_rabbit, `relative heading: ${source.name} SUSPECT — ${off.toFixed(1)}° from the median of ${fresh.length}`);
            } else if (source.suspect && off <= white_rabbit.imu.relative_heading.disagree_deg / 2) {
                source.suspect = false;
                log(white_rabbit, `relative heading: ${source.name} trusted again — ${off.toFixed(1)}° from the median`);
            }
        } else if (off > white_rabbit.imu.relative_heading.disagree_deg / 2) {
            // With two sources each sits half the gap from the median.
            disagree = true;
        }
    }

    let weight_sum = 0;
    let weighted = 0;
    for (const source of fresh) {
        if (source.suspect) continue;
        const weight = source.name === 'hwt905' ? white_rabbit.imu.relative_heading.weights.hwt905 : white_rabbit.imu.relative_heading.weights.bno055;
        weight_sum += weight;
        weighted += weight * signed_diff(estimate(source), median);
    }
    if (weight_sum > 0) {
        white_rabbit.relative_heading_data.heading = normalize(median + weighted / weight_sum);
    }
    white_rabbit.relative_heading_data.sources_used = fresh.filter(s => !s.suspect).length;

    if (disagree) {
        set_status(white_rabbit, 'degraded', `${fresh.map(s => s.name).join(' vs ')} disagree by more than ${white_rabbit.imu.relative_heading.disagree_deg}° — no third to vote`);
    } else if (white_rabbit.relative_heading_data.sources_used >= 2) {
        set_status(white_rabbit, 'ok');
    } else {
        set_status(white_rabbit, 'degraded', 'only one IMU trusted');
    }

    if (now - white_rabbit.relative_heading_data.last_log_ts >= 1000) {
        white_rabbit.relative_heading_data.last_log_ts = now;
        const existing = white_rabbit.imu_data.heading;
        const parts = white_rabbit.relative_heading_data.sources.map(s => s.baselined
            ? `${s.name}=${estimate(s).toFixed(1)}(Δ${s.total_deg.toFixed(1)}${s.suspect ? ',SUSPECT' : ''})`
            : `${s.name}=--`).join(' ');
        log(white_rabbit,
            `relative heading: fused=${white_rabbit.relative_heading_data.heading.toFixed(1)} ` +
            `existing=${typeof existing === 'number' ? existing.toFixed(1) : '--'} ` +
            `diff=${typeof existing === 'number' ? signed_diff(white_rabbit.relative_heading_data.heading, existing).toFixed(1) : '--'} ` +
            `status=${white_rabbit.relative_heading_data.status} nav=${white_rabbit.imu.relative_heading.use_for_navigation ? 'ON' : 'off'} ` +
            `${parts} hwt_bias=${white_rabbit.relative_heading_data.hwt905_bias_dps.toFixed(3)}dps ` +
            `resets=${white_rabbit.relative_heading_data.reset_count} discontinuities=${white_rabbit.relative_heading_data.discontinuity_count}`
        );
    }
};

// Anchor the estimator: Noah is facing `heading_deg` right now. Every source with a fresh sample
// is baselined to it on the spot; the rest may join within init_wait_ms.
relative_heading.start = function (white_rabbit, heading_deg, anchor_source, now) {
    if (!white_rabbit.imu.relative_heading.enabled) return false;
    if (typeof heading_deg !== 'number' || !isFinite(heading_deg)) return false;
    now = now || Date.now();

    white_rabbit.relative_heading_data.anchor_heading = normalize(heading_deg);
    white_rabbit.relative_heading_data.anchor_source = anchor_source;
    white_rabbit.relative_heading_data.anchor_ts = now;
    white_rabbit.relative_heading_data.heading = normalize(heading_deg);
    white_rabbit.relative_heading_data.status = 'waiting';
    white_rabbit.relative_heading_data.reset_count = 0;
    white_rabbit.relative_heading_data.discontinuity_count = 0;
    white_rabbit.relative_heading_data.nav_fallback_logged = null;

    // One entry per IMU this rover can read without a magnetometer.
    white_rabbit.relative_heading_data.sources = [];
    if (white_rabbit.imu.relative_heading.use_hwt905_gyro && white_rabbit.imu.compass_type === 'witmotion_hwt905') {
        white_rabbit.relative_heading_data.sources.push({ name: 'hwt905' });
    }
    if (white_rabbit.bno055.enabled && white_rabbit.bno055.mode === 'imu') {
        for (const sensor of white_rabbit.bno055.sensors) white_rabbit.relative_heading_data.sources.push({ name: sensor.name });
    }

    const ready = [];
    let max_rate = 0;
    for (const source of white_rabbit.relative_heading_data.sources) {
        source.baselined = false;
        source.suspect = false;
        const sample = read_source(white_rabbit, source);
        if (sample && (now - sample.ts) <= white_rabbit.imu.relative_heading.stale_ms) {
            baseline(source, sample, white_rabbit.relative_heading_data.anchor_heading);
            ready.push(source.name);
            max_rate = Math.max(max_rate, sample.rate_dps);
        }
    }
    if (ready.length > 0) set_status(white_rabbit, ready.length >= 2 ? 'ok' : 'degraded', 'started');

    log(white_rabbit, `relative heading: START from ${anchor_source} ${white_rabbit.relative_heading_data.anchor_heading.toFixed(1)}° — ` +
        `ready: ${ready.join(', ') || 'none yet'} of ${white_rabbit.relative_heading_data.sources.map(s => s.name).join(', ') || 'no sources configured'}`);
    if (max_rate > white_rabbit.imu.relative_heading.stationary_rate_dps) {
        log(white_rabbit, `relative heading: WARNING Noah was turning ${max_rate.toFixed(1)}°/s at start — the anchor may be off`);
    }
    return true;
};

// Every mission starts fresh. A mission that began with an undock was just anchored to the car —
// keep that (Noah has since driven down the ramp; the car's heading no longer describes him).
// Any other start re-anchors from the existing heading, because no car heading describes Noah
// on the ground. That is the one place the old estimator seeds the new one, and it is logged.
relative_heading.mission_start = function (white_rabbit, now) {
    if (!white_rabbit.imu.relative_heading.enabled) return;
    now = now || Date.now();
    const anchored_at_undock = white_rabbit.relative_heading_data.anchor_source === 'car_undock'
        && white_rabbit.relative_heading_data.status !== 'lost'
        && now - white_rabbit.relative_heading_data.anchor_ts <= white_rabbit.imu.relative_heading.undock_anchor_max_age_ms;
    if (anchored_at_undock) {
        log(white_rabbit, `relative heading: mission start — keeping the undock car anchor from ${((now - white_rabbit.relative_heading_data.anchor_ts) / 1000).toFixed(1)}s ago`);
        return;
    }
    relative_heading.start(white_rabbit, white_rabbit.imu_data.heading, 'existing_heading_no_undock', now);
};

// May get_heading use this estimate right now? Logs each switch between the two estimators.
relative_heading.usable = function (white_rabbit, now) {
    now = now || Date.now();
    const usable = white_rabbit.imu.relative_heading.enabled
        && (white_rabbit.relative_heading_data.status === 'ok' || white_rabbit.relative_heading_data.status === 'degraded')
        && now - white_rabbit.relative_heading_data.last_tick_ts <= white_rabbit.imu.relative_heading.stale_ms * 2;
    if (white_rabbit.relative_heading_data.nav_fallback_logged !== !usable) {
        white_rabbit.relative_heading_data.nav_fallback_logged = !usable;
        log(white_rabbit, usable
            ? 'relative heading: navigation is steering by the RELATIVE heading'
            : `relative heading: navigation FELL BACK to the existing heading (status=${white_rabbit.relative_heading_data.status})`);
    }
    return usable;
};

module.exports = relative_heading;
