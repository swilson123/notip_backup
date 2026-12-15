// Driver-level checks for the relative heading inputs — run with:  node --test test/relative_heading/
//   HWT905: real WitMotion packets through the real parser → gyro_heading_deg (tilt-compensated,
//           clockwise +, new epoch on a stream gap). Fake serial port, mocked clock.
//   BNO055: start in IMU mode (OPR_MODE 0x08), epoch bumps, and a chip that reads back CONFIG
//           mode mid-run is treated as reset. Fake I2C bus.

const test = require('node:test');
const assert = require('node:assert');
const { EventEmitter } = require('node:events');

const connect_to_witmotion_hwt905 = require('../../lib/imu/connect_to_witmotion_hwt905.js');
const connect_to_bno055 = require('../../lib/imu/connect_to_bno055.js');

function packet(type, a, b, c) {
    const buf = Buffer.alloc(11);
    buf[0] = 0x55; buf[1] = type;
    buf.writeInt16LE(a, 2); buf.writeInt16LE(b, 4); buf.writeInt16LE(c, 6); buf.writeInt16LE(0, 8);
    let sum = 0; for (let i = 0; i < 10; i++) sum += buf[i];
    buf[10] = sum & 0xFF;
    return buf;
}
const GYRO = dps => Math.round(dps / (2000 / 32768));
const ANGLE = deg => Math.round(deg / (180 / 32768));

function hwt_rover() {
    const port = new EventEmitter();
    port.write = () => {};
    let ticks = 0;
    const white_rabbit = {
        SerialPort: function () { return port; },
        imu: { compass_offset_deg: 0, witmotion_hwt905: { port_path: '/dev/fake', baud_rate: 9600, heading_invert: true, swap_roll_pitch: true, enforce_algorithm_on_connect: false } },
        imu_data: { connected: false },
        logs: { imu: { log: () => {} } },
        send_imu_to_pixhawk: () => {},
        relative_heading: () => { ticks++; }
    };
    connect_to_witmotion_hwt905(white_rabbit);
    port.emit('open');
    return { white_rabbit, port, ticks: () => ticks };
}

// Feed `seconds` of 10 Hz bursts: chip turning at yaw_rate_dps (chip frame, CCW +) with the given tilt.
function feed(port, now, seconds, yaw_rate_dps, roll_deg, pitch_deg) {
    for (let i = 0; i < seconds * 10; i++) {
        now.t += 100;
        port.emit('data', Buffer.concat([
            packet(0x52, 0, 0, GYRO(yaw_rate_dps)),
            packet(0x53, ANGLE(roll_deg || 0), ANGLE(pitch_deg || 0), 0)
        ]));
    }
}

test('HWT905: CCW chip rotation integrates to a clockwise-positive gyro heading (heading_invert)', (t) => {
    const now = { t: 1e6 };
    t.mock.method(Date, 'now', () => now.t);
    const { white_rabbit, port, ticks } = hwt_rover();
    feed(port, now, 0.1, 0);              // first packet starts epoch 1
    assert.strictEqual(white_rabbit.imu_data.gyro_heading_epoch, 1);
    feed(port, now, 3, 30);               // chip yaw +30°/s CCW for 3 s
    assert.ok(Math.abs(white_rabbit.imu_data.gyro_heading_deg - (-90)) < 2, `got ${white_rabbit.imu_data.gyro_heading_deg}`);
    assert.ok(ticks() >= 30, 'relative_heading runs on every angle packet');
});

test('HWT905: a tilted chip still reports turning about vertical', (t) => {
    const now = { t: 1e6 };
    t.mock.method(Date, 'now', () => now.t);
    const { white_rabbit, port } = hwt_rover();
    // Roll 30°: a pure vertical turn of 20°/s shows up as ωz = 20·cos30, ωy = 20·sin30.
    // Only ωz is fed here, so the reconstructed yaw rate is ωz·cos30 — below the raw ωz.
    feed(port, now, 0.1, 0, 30, 0);
    feed(port, now, 2, 20, 30, 0);
    const expected = -20 * Math.cos(30 * Math.PI / 180) * 2;
    assert.ok(Math.abs(white_rabbit.imu_data.gyro_heading_deg - expected) < 1.5, `got ${white_rabbit.imu_data.gyro_heading_deg}, expected ${expected}`);
});

test('HWT905: a gap in the stream starts a new gyro epoch', (t) => {
    const now = { t: 1e6 };
    t.mock.method(Date, 'now', () => now.t);
    const { white_rabbit, port } = hwt_rover();
    feed(port, now, 1, 10);
    const epoch = white_rabbit.imu_data.gyro_heading_epoch;
    now.t += 2000;                        // two seconds of silence
    feed(port, now, 0.1, 0);
    assert.strictEqual(white_rabbit.imu_data.gyro_heading_epoch, epoch + 1);
    assert.strictEqual(white_rabbit.imu_data.gyro_heading_deg, 0);
});

// --- BNO055 ----------------------------------------------------------------------------------

function fake_bus(chips) {
    return {
        writes: [],
        async readI2cBlock(addr, reg, len, buf) {
            const chip = chips[addr];
            if (!chip) throw new Error('Remote I/O error');
            for (let i = 0; i < len; i++) buf[i] = chip.regs[reg + i] || 0;
        },
        async writeByte(addr, reg, val) {
            this.writes.push([addr, reg, val]);
            const chip = chips[addr];
            if (!chip) throw new Error('Remote I/O error');
            if (reg === 0x3F && val === 0x20) chip.regs[0x3D] = 0x00; // reset → CONFIG mode
            else chip.regs[reg] = val;
        },
        async writeI2cBlock() {}
    };
}

function bno_chip(heading_deg) {
    const regs = new Array(0x80).fill(0);
    regs[0x00] = 0xA0;
    const h = Math.round(heading_deg * 16);
    regs[0x1A] = h & 0xFF; regs[0x1B] = (h >> 8) & 0xFF;
    return { regs };
}

function bno_rover(bus, mode) {
    const lines = [];
    return {
        lines,
        white_rabbit: {
            i2c: { openPromisified: async () => bus },
            logs: { imu: { log: (_w, m) => lines.push(m) } },
            compass_watch: () => {},
            relative_heading: () => {},
            bno055: {
                mode, poll_interval_ms: 5, bus: null, connecting: false, poll_timer: null,
                sensors: [0x28].map(address => ({
                    name: 'bno055_0x' + address.toString(16), address, connected: false, missing_logged: false,
                    synced: false, offset_deg: 0, heading_raw: null, heading: null, gyro_z: 0, roll: 0, pitch: 0,
                    fusing: false, epoch: 0, gyro_mag_dps: 0,
                    calibration: { system: 0, gyro: 0, accel: 0, mag: 0 }, calibration_saved: true, timestamp: null
                }))
            }
        }
    };
}

const sleep = ms => new Promise(r => setTimeout(r, ms));

test('BNO055: IMU mode writes OPR_MODE 0x08, never NDOF', { timeout: 5000 }, async () => {
    const chips = { 0x28: bno_chip(123.5) };
    const bus = fake_bus(chips);
    const { white_rabbit } = bno_rover(bus, 'imu');
    await connect_to_bno055(white_rabbit);
    const sensor = white_rabbit.bno055.sensors[0];
    assert.strictEqual(sensor.connected, true);
    assert.strictEqual(sensor.epoch, 1);
    const mode_writes = bus.writes.filter(w => w[1] === 0x3D).map(w => w[2]);
    assert.ok(mode_writes.includes(0x08) && !mode_writes.includes(0x0C), `mode writes ${mode_writes}`);
    await sleep(30);
    assert.strictEqual(sensor.heading_raw, 123.5);
    clearTimeout(white_rabbit.bno055.poll_timer);
});

test('BNO055: a chip that browns out (reads back CONFIG mode) is dropped, then restarts with a new epoch', { timeout: 5000 }, async () => {
    const chips = { 0x28: bno_chip(10) };
    const bus = fake_bus(chips);
    const { white_rabbit, lines } = bno_rover(bus, 'imu');
    await connect_to_bno055(white_rabbit);
    const sensor = white_rabbit.bno055.sensors[0];
    await sleep(20);
    chips[0x28].regs[0x3D] = 0x00;     // power glitch: chip back in CONFIG
    await sleep(30);
    assert.strictEqual(sensor.connected, false);
    assert.strictEqual(sensor.fusing, false);
    assert.ok(lines.some(l => l.includes('sensor reset, reconnecting')));
    await connect_to_bno055(white_rabbit); // what connect_to_devices does every 5 s
    assert.strictEqual(sensor.connected, true);
    assert.strictEqual(sensor.epoch, 2);
    clearTimeout(white_rabbit.bno055.poll_timer);
    await sleep(20);
    clearTimeout(white_rabbit.bno055.poll_timer);
});

test('BNO055: NDOF mode (default) is unchanged', { timeout: 5000 }, async () => {
    const chips = { 0x28: bno_chip(0) };
    const bus = fake_bus(chips);
    const { white_rabbit } = bno_rover(bus, 'ndof');
    await connect_to_bno055(white_rabbit);
    assert.ok(bus.writes.some(w => w[1] === 0x3D && w[2] === 0x0C));
    await sleep(20);
    assert.strictEqual(white_rabbit.bno055.sensors[0].connected, true, 'NDOF readback keeps it connected');
    clearTimeout(white_rabbit.bno055.poll_timer);
});
