// Two Bosch BNO055s on I2C bus 1 — 0x28 (ADR low) and 0x29 (ADR jumpered to 3.3V).
//
// Without the WitMotion they ARE Noah's IMU (2026-12-22: the HWT905 came off, too much magnetic
// interference). When it is silent for HWT905_WAIT_MS, lead() lets one BNO055 fill
// white_rabbit.imu_data — heading, pitch and roll — and the other syncs to it. A WitMotion that
// is there on boot leads as before.
//
// Beside the WitMotion they are WITNESSES. The HWT905 steers; the BNO055s vote. When Noah's heading jumps, does ONE
// compass jump (that sensor / its I2C link is bad — the vote drops it) or do ALL compasses jump
// together (the field around Noah changed — motors, a car, rebar — and no vote can fix it)?
// compass_watch.js compares all three after every poll; get_heading drops the outlier.
//
// Each sensor gets its own offset_deg. Once its heading has settled after every start it syncs to
// the HWT905 — so how it is turned on its mount does not matter, the offset absorbs it. Every start
// resets the chip, which restarts its heading reference, so a reconnect syncs again too. The
// "set compass" voice command syncs all three to the declared heading in
// compass_calibration.set_heading. An unsynced sensor points nowhere in particular and gets no vote.
//
// The rollback BNO055 driver (connect_to_imu.js) also lives at 0x28. connect_to_devices never
// starts this one when imu.compass_type === "bno055", so the two never share a chip.
//
// I2C: openPromisified + recursive setTimeout, never setInterval. The BNO055 stretches the
// I2C clock, which the Pi handles badly; a slow read must finish before the next one starts.

const fs = require('fs');
const path = require('path');

const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

const BNO055_CHIP_ID = 0xA0;

const REG_CHIP_ID        = 0x00;
const REG_PAGE_ID        = 0x07;
const REG_GYR_DATA_X_LSB = 0x14; // gyro x,y,z (1/16 deg/s) then Euler heading,roll,pitch (1/16 deg) — 12 contiguous bytes
const REG_CALIB_STAT     = 0x35; // bits[7:6]=sys [5:4]=gyro [3:2]=accel [1:0]=mag, 3=fully cal
const REG_SYS_STATUS     = 0x39; // 5 = fusion algorithm running
const REG_SYS_ERR        = 0x3A; // 0 = no error; 9 = fusion algorithm configuration error
const REG_UNIT_SEL       = 0x3B;
const REG_OPR_MODE       = 0x3D;
const REG_PWR_MODE       = 0x3E;
const REG_SYS_TRIGGER    = 0x3F;
const REG_CAL_DATA_START = 0x55; // 0x55..0x6A — 22 bytes of accel/mag/gyro offsets + radii

const MODE_CONFIG = 0x00;
const MODE_NDOF   = 0x0C; // 9-DOF absolute orientation fusion
const PWR_NORMAL  = 0x00;
const RST_SYS     = 0x20;

const CAL_DATA_LENGTH = 22;

// No WitMotion reading for this long → a BNO055 leads.
const HWT905_WAIT_MS = 3000;

// A chip that does not answer is asked again every poll for this long before it counts as dropped.
// Electrical noise knocks the bus out for a moment (2026-12-22 13:07:26: both chips and two USB
// devices in the same second); the chip itself usually never stopped tracking heading.
const READ_RETRY_MS = 1000;

// absorb_jump only judges back-to-back readings (a poll is ~55 ms).
const ABSORB_MAX_GAP_MS = 150;

function cal_file_path(sensor) {
    return path.resolve(process.cwd(), `bno055_calibration_0x${sensor.address.toString(16)}.json`);
}

function readInt16LE(buf, offset) {
    const val = buf[offset] | (buf[offset + 1] << 8);
    return val >= 0x8000 ? val - 0x10000 : val;
}

function load_saved_calibration(sensor) {
    try {
        if (!fs.existsSync(cal_file_path(sensor))) return null;
        const data = JSON.parse(fs.readFileSync(cal_file_path(sensor), 'utf8'));
        if (!Array.isArray(data.bytes) || data.bytes.length !== CAL_DATA_LENGTH) return null;
        return Buffer.from(data.bytes);
    } catch (e) {
        console.log(`${sensor.name}: failed to load saved calibration:`, e.message);
        return null;
    }
}

function save_calibration_to_disk(sensor, buf) {
    try {
        fs.writeFileSync(cal_file_path(sensor), JSON.stringify({ saved_at: new Date().toISOString(), bytes: Array.from(buf) }, null, 2));
        return true;
    } catch (e) {
        console.log(`${sensor.name}: failed to save calibration:`, e.message);
        return false;
    }
}

// A chip that lost power boots into CONFIG mode; one that only lost the bus is still in NDOF.
async function still_fusing(white_rabbit, sensor) {
    const mode = Buffer.alloc(1);
    const sys  = Buffer.alloc(2);
    await white_rabbit.bno055.bus.readI2cBlock(sensor.address, REG_OPR_MODE, 1, mode);
    await white_rabbit.bno055.bus.readI2cBlock(sensor.address, REG_SYS_STATUS, 2, sys);
    return (mode[0] & 0x0F) === MODE_NDOF && sys[1] === 0;
}

async function start_sensor(white_rabbit, sensor) {
    const id = Buffer.alloc(1);
    try {
        await white_rabbit.bno055.bus.readI2cBlock(sensor.address, REG_CHIP_ID, 1, id);
    } catch (err) {
        if (!sensor.missing_logged) {
            sensor.missing_logged = true;
            console.log(`${sensor.name}: no device on I2C bus 1 — ${err.message}`);
            white_rabbit.logs.imu.log(white_rabbit, `${sensor.name}: no device on I2C bus 1 — ${err.message}`);
        }
        return;
    }
    if (id[0] !== BNO055_CHIP_ID) {
        console.log(`${sensor.name}: wrong chip_id 0x${id[0].toString(16)} — not a BNO055`);
        return;
    }

    // Only the bus dropped, not the chip: still fusing, no error. Its heading reference is intact,
    // so keep it — a reset here would throw the heading away.
    if (sensor.timestamp !== null && await still_fusing(white_rabbit, sensor)) {
        sensor.failing_since = null;
        sensor.connected = true;
        sensor.missing_logged = false;
        const msg = `${sensor.name}: back on the bus — kept its heading, no reset`;
        console.log(msg);
        white_rabbit.logs.imu.log(white_rabbit, msg);
        return;
    }

    await white_rabbit.bno055.bus.writeByte(sensor.address, REG_OPR_MODE, MODE_CONFIG);
    await sleep(25);
    // Reset every start. The chip keeps its state across our restarts — seen on Noah 2026-11-03:
    // both sensors latched in SYS_ERR 9, mag reading 0,0,0 in NDOF while CALIB_STAT still claimed
    // mag=3. Only a reset clears it. The chip is off the bus for ~650 ms while it boots.
    await white_rabbit.bno055.bus.writeByte(sensor.address, REG_SYS_TRIGGER, RST_SYS);
    await sleep(700);
    await white_rabbit.bno055.bus.writeByte(sensor.address, REG_PAGE_ID, 0x00);
    await white_rabbit.bno055.bus.writeByte(sensor.address, REG_PWR_MODE, PWR_NORMAL);
    await white_rabbit.bno055.bus.writeByte(sensor.address, REG_UNIT_SEL, 0x00); // degrees, m/s², deg/s, Celsius
    await sleep(10);

    const saved_cal = load_saved_calibration(sensor);
    if (saved_cal) {
        await white_rabbit.bno055.bus.writeI2cBlock(sensor.address, REG_CAL_DATA_START, CAL_DATA_LENGTH, saved_cal);
        await sleep(25);
    }
    // Restored from disk → don't auto-resave; delete the JSON file to force a fresh calibration.
    sensor.calibration_saved = saved_cal !== null;

    await white_rabbit.bno055.bus.writeByte(sensor.address, REG_OPR_MODE, MODE_NDOF);
    await sleep(25);

    const sys = Buffer.alloc(2);
    await white_rabbit.bno055.bus.readI2cBlock(sensor.address, REG_SYS_STATUS, 2, sys);
    if (sys[1] !== 0) {
        const err = `${sensor.name}: SYS_ERR ${sys[1]} (SYS_STATUS ${sys[0]}) after NDOF — heading not trustworthy`;
        console.log(err);
        white_rabbit.logs.imu.log(white_rabbit, err);
    }

    // The reset above restarted the chip's heading reference — the old offset means nothing now.
    sensor.synced = false;
    sensor.settle = null;
    sensor.failing_since = null;
    sensor.timestamp = null;
    sensor.connected = true;
    sensor.missing_logged = false;
    const msg = `${sensor.name}: connected${saved_cal ? ', restored saved calibration' : ' — will save calibration when sys=3'}`;
    console.log(msg);
    white_rabbit.logs.imu.log(white_rabbit, msg);
}

// Point this sensor where the leader (white_rabbit.imu_data — the HWT905, or the leading BNO055)
// points. Waits for a fresh reading — syncing to a stale one would bake an old heading into the offset.
//
// And waits for the BNO055 to find north. After the reset NDOF wakes at a placeholder 0° and
// takes seconds to settle — seen on every boot 2026-12-17: synced at raw 0.0°, then 1–8 s later
// the chip found north and the witnesses landed 36–88° off the HWT905. So the sync waits until
// the offset it would take (HWT905 − raw) holds within sync_settle_deg for sync_settle_ms. The
// offset, not the raw heading: if Noah turns, both compasses turn together and it stays still.
function sync_to_leader(white_rabbit, sensor) {
    if (!white_rabbit.imu_data.connected || !white_rabbit.imu_data.timestamp
        || Date.now() - white_rabbit.imu_data.timestamp > white_rabbit.compass_watch.STALE_MS) return;
    const offset_deg = ((white_rabbit.imu_data.heading - sensor.heading_raw + 540) % 360) - 180;
    if (!sensor.settle
        || Math.abs(((offset_deg - sensor.settle.offset_deg + 540) % 360) - 180) > white_rabbit.bno055.sync_settle_deg) {
        sensor.settle = { offset_deg: offset_deg, since: Date.now() };
        return;
    }
    if (Date.now() - sensor.settle.since < white_rabbit.bno055.sync_settle_ms) return;
    sensor.settle = null;
    sensor.offset_deg = offset_deg;
    sensor.synced = true;
    // The heading just moved by the sync — a step from here is a sync, not a jump.
    delete white_rabbit.compass_watch_data.prev[sensor.name];
    const msg = `${sensor.name}: synced to ${white_rabbit.imu_data.source || 'hwt905'} ${white_rabbit.imu_data.heading.toFixed(1)}° ` +
        `(raw ${sensor.heading_raw.toFixed(1)}°, offset ${sensor.offset_deg.toFixed(1)}°)`;
    console.log(msg);
    white_rabbit.logs.imu.log(white_rabbit, msg);
}

// A heading step the chip's own gyro did not feel is the chip re-deciding north (after a reset, or
// a magnetic pull), not Noah turning. The offset takes the step, so his heading holds still.
// 2026-12-22 13:07:31: 205→296° in 55 ms, gyro 0.2°, with the wheels turning.
function absorb_jump(white_rabbit, sensor, prev_raw, prev_gyro_z, prev_timestamp) {
    const dt_s = (Date.now() - prev_timestamp) / 1000;
    if (dt_s > ABSORB_MAX_GAP_MS / 1000) return; // missed polls: Noah may have turned in the gap, unseen by the gyro
    const step   = ((sensor.heading_raw - prev_raw + 540) % 360) - 180;
    const turned = Math.max(Math.abs(sensor.gyro_z), Math.abs(prev_gyro_z)) * dt_s;
    if (Math.abs(step) <= white_rabbit.bno055.jump_threshold_deg + turned) return;
    sensor.offset_deg = ((sensor.offset_deg - step + 540) % 360) - 180;
    if (white_rabbit.imu_data.source === 'bno055' && white_rabbit.bno055.leader === sensor.name) {
        white_rabbit.imu.compass_offset_deg = sensor.offset_deg;
    }
    white_rabbit.logs.imu.log(white_rabbit,
        `${sensor.name}: jump absorbed — raw ${prev_raw.toFixed(1)}→${sensor.heading_raw.toFixed(1)}° but the gyro felt ${turned.toFixed(1)}°, heading held`);
}

async function read_sensor(white_rabbit, sensor) {
    const data = Buffer.alloc(12);
    const cal  = Buffer.alloc(1);
    if (sensor.failing_since && !await still_fusing(white_rabbit, sensor)) {
        const lost = new Error('answered, but it had restarted (lost power)');
        lost.restarted = true;
        throw lost;
    }
    await white_rabbit.bno055.bus.readI2cBlock(sensor.address, REG_GYR_DATA_X_LSB, 12, data);
    await white_rabbit.bno055.bus.readI2cBlock(sensor.address, REG_CALIB_STAT, 1, cal);

    const prev = { raw: sensor.heading_raw, gyro_z: sensor.gyro_z, timestamp: sensor.timestamp };
    sensor.gyro_z      = readInt16LE(data, 4) / 16.0;
    sensor.heading_raw = (readInt16LE(data, 6) / 16.0 + 360) % 360;
    if (sensor.synced && prev.timestamp !== null) absorb_jump(white_rabbit, sensor, prev.raw, prev.gyro_z, prev.timestamp);
    if (!sensor.synced) sync_to_leader(white_rabbit, sensor);
    sensor.heading     = (sensor.heading_raw + sensor.offset_deg + 360) % 360;
    // As mounted now, each chip's X axis points at Noah's nose, so his pitch is the chip's Euler
    // ROLL (front up = +) and his roll is its Euler PITCH (right side down = +). Measured on Noah
    // 2026-12-22, nose down: Pixhawk pitch −28.5°, chip roll −28.1° / −27.4°, chip pitch unmoved.
    // (On 2026-11-03 they sat a quarter turn differently: no swap, pitch negated.) Remounted → re-check.
    // The trims level each chip on its own mount (imu.bno055.level_trim), as offset_deg does for heading.
    sensor.pitch       = readInt16LE(data, 8) / 16.0 + sensor.pitch_trim_deg;
    sensor.roll        = readInt16LE(data, 10) / 16.0 + sensor.roll_trim_deg;

    const mag = cal[0] & 0x03;
    // A mag calibration change is the BNO055 re-deciding where north is — exactly the moment a
    // heading snap shows up, so it is logged as an event, not just carried in the 1 s summary.
    if (sensor.calibration.mag !== mag && sensor.timestamp !== null) {
        white_rabbit.logs.imu.log(white_rabbit, `${sensor.name}: mag calibration ${sensor.calibration.mag} → ${mag}`);
    }
    sensor.calibration = {
        system: (cal[0] >> 6) & 0x03,
        gyro:   (cal[0] >> 4) & 0x03,
        accel:  (cal[0] >> 2) & 0x03,
        mag:    mag
    };
    sensor.timestamp = Date.now();

    if (!sensor.calibration_saved && sensor.calibration.system === 3) {
        // The offsets are only readable in CONFIG mode. Read in NDOF they come back as zeros
        // (seen on Noah 2026-11-03: a zero file got saved, then restored every start, and a real
        // calibration was never saved again). Mode switches keep the calibration in RAM.
        const cal_data = Buffer.alloc(CAL_DATA_LENGTH);
        await white_rabbit.bno055.bus.writeByte(sensor.address, REG_OPR_MODE, MODE_CONFIG);
        await sleep(25);
        try {
            await white_rabbit.bno055.bus.readI2cBlock(sensor.address, REG_CAL_DATA_START, CAL_DATA_LENGTH, cal_data);
        } finally {
            await white_rabbit.bno055.bus.writeByte(sensor.address, REG_OPR_MODE, MODE_NDOF);
            await sleep(25);
        }
        if (save_calibration_to_disk(sensor, cal_data)) {
            sensor.calibration_saved = true;
            white_rabbit.logs.imu.log(white_rabbit, `${sensor.name}: saved calibration to ${cal_file_path(sensor)}`);
        }
    }
}

// The BNO055 as Noah's IMU. Fills white_rabbit.imu_data from one sensor, so everything downstream
// (get_heading, get_pitch, get_roll, compass_calibration, the Pixhawk yaw feed, the face) works
// unchanged. The same sensor keeps the lead until it drops; then the other takes over.
function lead(white_rabbit) {
    if (!white_rabbit.imu.enable_imu) return;
    const now = Date.now();

    if (white_rabbit.imu_data.source !== 'bno055') {
        if (white_rabbit.imu_data.connected && white_rabbit.imu_data.timestamp
            && now - white_rabbit.imu_data.timestamp <= white_rabbit.compass_watch.STALE_MS) {
            white_rabbit.bno055.hwt905_silent_since = null;
            return;
        }
        if (!white_rabbit.bno055.hwt905_silent_since) white_rabbit.bno055.hwt905_silent_since = now;
        if (now - white_rabbit.bno055.hwt905_silent_since < HWT905_WAIT_MS) return;
    }

    const is_ready = s => s.connected && s.timestamp && now - s.timestamp <= white_rabbit.compass_watch.STALE_MS;
    const sensor = white_rabbit.bno055.sensors.find(s => s.name === white_rabbit.bno055.leader && is_ready(s))
        || white_rabbit.bno055.sensors.find(s => s.synced && is_ready(s))
        || white_rabbit.bno055.sensors.find(is_ready);
    if (!sensor) {
        // Both are gone. connected=false brings the frown back and connect_to_devices retries.
        if (white_rabbit.imu_data.source === 'bno055') white_rabbit.imu_data.connected = false;
        return;
    }

    if (white_rabbit.imu_data.source !== 'bno055' || white_rabbit.bno055.leader !== sensor.name || !sensor.synced) {
        if (!sensor.synced) {
            // Carry on from the last heading Noah had; on boot, from the saved offset. Either is
            // only the starting guess — the GPS calibration (undock / mission start) sets it.
            sensor.offset_deg = white_rabbit.imu_data.timestamp
                ? ((white_rabbit.imu_data.heading - sensor.heading_raw + 540) % 360) - 180
                : white_rabbit.imu.compass_offset_deg;
            sensor.heading = (sensor.heading_raw + sensor.offset_deg + 360) % 360;
            sensor.synced = true;
            sensor.settle = null;
            delete white_rabbit.compass_watch_data.prev[sensor.name];
        }
        white_rabbit.imu.compass_offset_deg = sensor.offset_deg;
        const first = white_rabbit.imu_data.source !== 'bno055';
        white_rabbit.imu_data.source = 'bno055';
        white_rabbit.bno055.leader = sensor.name;
        // The WitMotion drivers start the Pixhawk yaw feed when they connect; here the BNO055 does.
        if (first) white_rabbit.send_imu_to_pixhawk(white_rabbit);
        const msg = `${sensor.name}: leading — Noah's IMU for heading, pitch and roll (heading ${sensor.heading.toFixed(1)}°)`;
        console.log(msg);
        white_rabbit.logs.imu.log(white_rabbit, msg);
    }

    white_rabbit.imu_data.heading_raw = sensor.heading_raw;
    white_rabbit.imu_data.heading     = sensor.heading;
    white_rabbit.imu_data.roll        = sensor.roll;
    white_rabbit.imu_data.pitch       = sensor.pitch;
    white_rabbit.imu_data.calibration = sensor.calibration;
    white_rabbit.imu_data.timestamp   = sensor.timestamp;
    white_rabbit.imu_data.connected   = true;

    if (now - white_rabbit.bno055.last_log_ts >= 1000) {
        white_rabbit.bno055.last_log_ts = now;
        white_rabbit.logs.imu.log(white_rabbit,
            `${sensor.name}: heading:${sensor.heading.toFixed(1)} raw:${sensor.heading_raw.toFixed(1)} pitch:${sensor.pitch.toFixed(1)} roll:${sensor.roll.toFixed(1)}`);
    }
}

async function poll(white_rabbit) {
    for (const sensor of white_rabbit.bno055.sensors) {
        if (!sensor.connected) continue;
        try {
            await read_sensor(white_rabbit, sensor);
            if (sensor.failing_since) {
                white_rabbit.logs.imu.log(white_rabbit, `${sensor.name}: answered again after ${Date.now() - sensor.failing_since}ms, heading kept`);
                sensor.failing_since = null;
            }
        } catch (err) {
            if (!sensor.failing_since || err.restarted) {
                console.log(`${sensor.name}: read error — ${err.message}`);
                white_rabbit.logs.imu.log(white_rabbit, `${sensor.name}: read error — ${err.message}`);
            }
            if (!sensor.failing_since) sensor.failing_since = Date.now();
            // Dropped for real: connect_to_devices retries it every 5 s.
            if (err.restarted || Date.now() - sensor.failing_since >= READ_RETRY_MS) sensor.connected = false;
        }
    }
    lead(white_rabbit);
    white_rabbit.compass_watch(white_rabbit);
}

var connect_to_bno055 = async function (white_rabbit) {
    if (white_rabbit.bno055.connecting) return;
    white_rabbit.bno055.connecting = true;

    try {
        if (!white_rabbit.bno055.bus) {
            white_rabbit.bno055.bus = await white_rabbit.i2c.openPromisified(1);
        }
        for (const sensor of white_rabbit.bno055.sensors) {
            if (sensor.connected) continue;
            try {
                await start_sensor(white_rabbit, sensor);
            } catch (err) {
                console.log(`${sensor.name}: connect error — ${err.message}`);
            }
        }

        if (!white_rabbit.bno055.poll_timer && white_rabbit.bno055.sensors.some(s => s.connected)) {
            const tick_fn = () => {
                poll(white_rabbit)
                    .catch(err => console.log('BNO055 poll error:', err.message))
                    .finally(() => {
                        white_rabbit.bno055.poll_timer = white_rabbit.bno055.sensors.some(s => s.connected)
                            ? setTimeout(tick_fn, white_rabbit.bno055.poll_interval_ms)
                            : null;
                    });
            };
            white_rabbit.bno055.poll_timer = setTimeout(tick_fn, white_rabbit.bno055.poll_interval_ms);
        }
    } catch (err) {
        console.log('BNO055: bus open error —', err.message);
    } finally {
        white_rabbit.bno055.connecting = false;
    }
};

module.exports = connect_to_bno055;
