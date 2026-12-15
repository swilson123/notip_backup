// Tests for lib/imu/relative_heading.js — run with:  node --test test/relative_heading/
//
// Simulated sensors, simulated clock: every call passes `now`, every sample carries its own ts.
// The BNO055s report an Euler heading that wraps 0..360 from an arbitrary power-on zero; the HWT905
// reports an unbounded integrated gyro heading. Both grow clockwise.

const test = require('node:test');
const assert = require('node:assert');

const relative_heading = require('../../lib/imu/relative_heading.js');
const get_heading = require('../../lib/navigation/get_heading.js');

function signed_diff(a, b) { return ((a - b + 540) % 360) - 180; }
function close(actual, expected, tol, msg) {
    assert.ok(Math.abs(signed_diff(actual, expected)) <= tol, `${msg || ''} expected ${expected}±${tol}, got ${actual}`);
}

// A rover with three IMUs. bno_zero_* is each BNO055's arbitrary power-on reference.
function make_rover(overrides) {
    const lines = [];
    const white_rabbit = {
        logs: { relative_heading: { log: (_wr, msg) => lines.push(msg) } },
        imu: {
            compass_type: 'witmotion_hwt905',
            relative_heading: Object.assign({
                enabled: true, use_for_navigation: false, use_hwt905_gyro: true, hwt905_bias_learning: true,
                stale_ms: 500, disagree_deg: 10, discontinuity_deg: 5, init_wait_ms: 3000,
                undock_anchor_max_age_ms: 120000, stationary_rate_dps: 2,
                weights: { hwt905: 0.5, bno055: 1.0 }, signs: {}
            }, overrides || {})
        },
        imu_data: { connected: true, heading: 0, gyro_heading_deg: 0, gyro_heading_ts: 0, gyro_heading_epoch: 1, heading_rate_dps: 0 },
        bno055: {
            enabled: true, mode: 'imu',
            sensors: ['bno055_0x28', 'bno055_0x29'].map(name => ({
                name, connected: true, fusing: true, epoch: 1, heading_raw: null, timestamp: null, gyro_mag_dps: 0
            }))
        },
        zling: { actual_rpm_by_id: { 1: 0, 2: 0, 3: 0, 4: 0 } },
        relative_heading_data: {
            status: 'not_started', heading: null, anchor_heading: null, anchor_source: null, anchor_ts: 0,
            sources: [], sources_used: 0, hwt905_bias_dps: 0, reset_count: 0, discontinuity_count: 0,
            last_tick_ts: 0, last_log_ts: 0, nav_fallback_logged: null
        },
        relative_heading
    };
    // Simulation state: true rotation felt by each sensor (degrees, clockwise +).
    const sim = {
        t: 1000,
        felt: { hwt905: 0, bno055_0x28: 0, bno055_0x29: 0 },
        zero: { bno055_0x28: 200, bno055_0x29: 37 }, // power-on references, deliberately unrelated
        rate: 0,
        hwt_bias_dps: 0,
        frozen: {},  // sensor name → true: stops delivering samples
        lines
    };
    sim.publish = function () {
        if (!sim.frozen.hwt905) {
            white_rabbit.imu_data.gyro_heading_deg = sim.felt.hwt905;
            white_rabbit.imu_data.gyro_heading_ts = sim.t;
            white_rabbit.imu_data.heading_rate_dps = sim.rate + sim.hwt_bias_dps;
        }
        for (const sensor of white_rabbit.bno055.sensors) {
            if (sim.frozen[sensor.name]) continue;
            sensor.heading_raw = ((sim.zero[sensor.name] + sim.felt[sensor.name]) % 360 + 360) % 360;
            sensor.timestamp = sim.t;
            sensor.gyro_mag_dps = Math.abs(sim.rate);
        }
    };
    // Advance time in 50 ms ticks, turning at `rate_dps` (scale per sensor lets one lie).
    sim.run = function (ms, rate_dps, scale) {
        scale = scale || {};
        for (let elapsed = 0; elapsed < ms; elapsed += 50) {
            sim.t += 50;
            sim.rate = rate_dps || 0;
            for (const name of Object.keys(sim.felt)) {
                const s = scale[name] === undefined ? 1 : scale[name];
                sim.felt[name] += sim.rate * s * 0.05;
            }
            sim.felt.hwt905 += sim.hwt_bias_dps * 0.05;
            sim.publish();
            relative_heading(white_rabbit, sim.t);
        }
        sim.rate = 0;
    };
    sim.turn = function (deg, ms, scale) { sim.run(ms || 3000, deg / ((ms || 3000) / 1000), scale); };
    sim.publish();
    return { white_rabbit, sim };
}

function started(car_heading, overrides) {
    const rover = make_rover(overrides);
    relative_heading.start(rover.white_rabbit, car_heading, 'car_undock', rover.sim.t);
    return rover;
}

// --- initialization ------------------------------------------------------------------------

test('init: anchors to the car heading whatever the sensors read', () => {
    const { white_rabbit } = started(90);
    assert.strictEqual(white_rabbit.relative_heading_data.status, 'ok');
    assert.strictEqual(white_rabbit.relative_heading_data.heading, 90);
    assert.deepStrictEqual(white_rabbit.relative_heading_data.sources.map(s => s.name), ['hwt905', 'bno055_0x28', 'bno055_0x29']);
    assert.ok(white_rabbit.relative_heading_data.sources.every(s => s.baselined));
});

test('init: a sensor not ready at start joins within init_wait_ms at the car heading', () => {
    const rover = make_rover();
    rover.white_rabbit.imu_data.connected = false;
    for (const s of rover.white_rabbit.bno055.sensors) s.connected = false;
    relative_heading.start(rover.white_rabbit, 45, 'car_undock', rover.sim.t);
    assert.strictEqual(rover.white_rabbit.relative_heading_data.status, 'waiting');
    rover.sim.run(1000, 0);
    rover.white_rabbit.bno055.sensors[0].connected = true;
    rover.sim.run(200, 0);
    assert.strictEqual(rover.white_rabbit.relative_heading_data.status, 'degraded');
    close(rover.white_rabbit.relative_heading_data.heading, 45, 0.01);
});

test('init: nothing ready within init_wait_ms → lost (never guesses)', () => {
    const rover = make_rover();
    rover.white_rabbit.imu_data.connected = false;
    for (const s of rover.white_rabbit.bno055.sensors) s.connected = false;
    relative_heading.start(rover.white_rabbit, 45, 'car_undock', rover.sim.t);
    rover.sim.run(3500, 0);
    rover.white_rabbit.bno055.sensors[0].connected = true;
    rover.sim.run(200, 0);
    assert.strictEqual(rover.white_rabbit.relative_heading_data.status, 'lost');
});

test('init: warns when Noah is turning at the moment of the anchor', () => {
    const rover = make_rover();
    rover.sim.rate = 20; rover.sim.publish();
    relative_heading.start(rover.white_rabbit, 10, 'car_undock', rover.sim.t);
    assert.ok(rover.sim.lines.some(l => l.includes('WARNING Noah was turning')));
});

test('init: disabled estimator does nothing', () => {
    const rover = make_rover({ enabled: false });
    assert.strictEqual(relative_heading.start(rover.white_rabbit, 10, 'car_undock', rover.sim.t), false);
    rover.sim.run(500, 10);
    assert.strictEqual(rover.white_rabbit.relative_heading_data.status, 'not_started');
});

// --- stationary drift ----------------------------------------------------------------------

test('stationary: two minutes still → heading does not move', () => {
    const { white_rabbit, sim } = started(123.4);
    sim.run(120000, 0);
    close(white_rabbit.relative_heading_data.heading, 123.4, 1e-9);
    assert.strictEqual(white_rabbit.relative_heading_data.status, 'ok');
});

test('stationary: HWT905 gyro bias is learned while the wheels are still', () => {
    const { white_rabbit, sim } = started(200);
    sim.hwt_bias_dps = 0.2;
    sim.run(60000, 0);
    close(white_rabbit.relative_heading_data.hwt905_bias_dps, 0.2, 0.02, 'learned bias');
    close(white_rabbit.relative_heading_data.heading, 200, 1.0, 'fused heading');
    const hwt = white_rabbit.relative_heading_data.sources.find(s => s.name === 'hwt905');
    assert.ok(Math.abs(hwt.total_deg) < 2, `hwt drift ${hwt.total_deg} should be well under the 12° raw bias would give`);
});

test('stationary: no bias learning while the wheels turn', () => {
    const { white_rabbit, sim } = started(200);
    white_rabbit.zling.actual_rpm_by_id[1] = 30;
    sim.hwt_bias_dps = 0.2;
    sim.run(10000, 0);
    assert.strictEqual(white_rabbit.relative_heading_data.hwt905_bias_dps, 0);
});

// --- known-angle rotations -----------------------------------------------------------------

test('rotation: +90° then −135° lands where it should', () => {
    const { white_rabbit, sim } = started(90);
    sim.turn(90);
    close(white_rabbit.relative_heading_data.heading, 180, 0.01);
    sim.turn(-135);
    close(white_rabbit.relative_heading_data.heading, 45, 0.01);
});

test('rotation: fast spin (180°/s) still tracked', () => {
    const { white_rabbit, sim } = started(0);
    sim.turn(270, 1500);
    close(white_rabbit.relative_heading_data.heading, 270, 0.01);
    assert.strictEqual(white_rabbit.relative_heading_data.discontinuity_count, 0);
});

test('rotation: a sensor mounted backwards is flipped by its sign', () => {
    const rover = make_rover({ signs: { bno055_0x29: -1 } });
    relative_heading.start(rover.white_rabbit, 10, 'car_undock', rover.sim.t);
    rover.sim.turn(60, 3000, { bno055_0x29: -1 }); // it sees the turn the other way
    close(rover.white_rabbit.relative_heading_data.heading, 70, 0.01);
    assert.strictEqual(rover.white_rabbit.relative_heading_data.status, 'ok');
});

// --- wraparound ----------------------------------------------------------------------------

test('wraparound: through north both ways', () => {
    const { white_rabbit, sim } = started(350);
    sim.turn(20);
    close(white_rabbit.relative_heading_data.heading, 10, 0.01);
    sim.turn(-30);
    close(white_rabbit.relative_heading_data.heading, 340, 0.01);
});

test('wraparound: two full turns come back to the start', () => {
    const { white_rabbit, sim } = started(77);
    sim.turn(720, 8000);
    close(white_rabbit.relative_heading_data.heading, 77, 0.01);
    const bno = white_rabbit.relative_heading_data.sources.find(s => s.name === 'bno055_0x28');
    close(bno.total_deg, 720, 0.01, 'unwrapped total');
    assert.ok(bno.total_deg > 700, 'total keeps counting past 360');
});

// --- disagreement --------------------------------------------------------------------------

test('disagreement: a lying BNO055 is set aside by the other two', () => {
    const { white_rabbit, sim } = started(0);
    sim.turn(90, 3000, { bno055_0x29: 0.5 }); // feels only half the turn
    close(white_rabbit.relative_heading_data.heading, 90, 0.5);
    const liar = white_rabbit.relative_heading_data.sources.find(s => s.name === 'bno055_0x29');
    assert.strictEqual(liar.suspect, true);
    assert.ok(sim.lines.some(l => l.includes('bno055_0x29 SUSPECT')));
});

test('disagreement: two sources apart by more than disagree_deg → degraded, not guessed', () => {
    const rover = make_rover({ use_hwt905_gyro: false });
    relative_heading.start(rover.white_rabbit, 0, 'car_undock', rover.sim.t);
    rover.sim.turn(60, 3000, { bno055_0x29: 0.5 });
    assert.strictEqual(rover.white_rabbit.relative_heading_data.status, 'degraded');
    close(rover.white_rabbit.relative_heading_data.heading, 45, 0.5, 'weighted middle of 60 and 30');
});

test('disagreement: small sensor noise does not trigger suspects', () => {
    const { white_rabbit, sim } = started(0);
    sim.turn(90, 3000, { bno055_0x28: 1.02, bno055_0x29: 0.98 });
    assert.ok(white_rabbit.relative_heading_data.sources.every(s => !s.suspect));
    close(white_rabbit.relative_heading_data.heading, 90, 1);
});

// --- sensor resets and discontinuities -----------------------------------------------------

test('reset: a BNO055 that restarts (new epoch, heading back to 0) rejoins without moving Noah', () => {
    const { white_rabbit, sim } = started(30);
    sim.turn(60);
    const sensor = white_rabbit.bno055.sensors[0];
    sensor.epoch++;
    sim.zero.bno055_0x28 = -sim.felt.bno055_0x28; // its new zero is wherever it is now
    sim.run(100, 0);
    close(white_rabbit.relative_heading_data.heading, 90, 0.01);
    assert.strictEqual(white_rabbit.relative_heading_data.reset_count, 1);
    sim.turn(45);
    close(white_rabbit.relative_heading_data.heading, 135, 0.01);
});

test('reset: HWT905 stream gap (new gyro epoch) rejoins cleanly', () => {
    const { white_rabbit, sim } = started(0);
    sim.turn(40);
    white_rabbit.imu_data.gyro_heading_epoch++;
    sim.felt.hwt905 = 0; // integration restarted
    sim.run(100, 0);
    sim.turn(40);
    close(white_rabbit.relative_heading_data.heading, 80, 0.01);
});

test('discontinuity: a heading step the gyro did not feel is rejected', () => {
    const { white_rabbit, sim } = started(100);
    sim.run(500, 0);
    sim.zero.bno055_0x29 += 40; // reference jumps, gyro felt nothing
    sim.run(200, 0);
    close(white_rabbit.relative_heading_data.heading, 100, 0.01);
    assert.strictEqual(white_rabbit.relative_heading_data.discontinuity_count, 1);
});

// --- sensor failures -----------------------------------------------------------------------

test('failure: one BNO055 goes silent — the others carry on', () => {
    const { white_rabbit, sim } = started(10);
    sim.frozen.bno055_0x28 = true;
    sim.turn(80);
    close(white_rabbit.relative_heading_data.heading, 90, 0.01);
    assert.strictEqual(white_rabbit.relative_heading_data.status, 'ok');
    assert.strictEqual(white_rabbit.relative_heading_data.sources_used, 2);
});

test('failure: a silenced sensor returns and rejoins at the fused heading', () => {
    const { white_rabbit, sim } = started(10);
    sim.frozen.bno055_0x28 = true;
    sim.turn(80);
    sim.frozen.bno055_0x28 = false;
    sim.run(100, 0);
    sim.turn(-50);
    close(white_rabbit.relative_heading_data.heading, 40, 0.01);
    assert.ok(white_rabbit.relative_heading_data.sources.every(s => s.baselined));
});

test('failure: every IMU lost → lost for good, get_heading falls back to the existing heading', () => {
    const { white_rabbit, sim } = started(10, { use_for_navigation: true });
    white_rabbit.imu_data.heading = 222;
    sim.turn(30);
    white_rabbit.relative_heading_data.last_tick_ts = Date.now(); // usable() reads the real clock
    close(get_heading(white_rabbit), 40, 0.01);
    sim.frozen = { hwt905: true, bno055_0x28: true, bno055_0x29: true };
    sim.run(1000, 0);
    assert.strictEqual(white_rabbit.relative_heading_data.status, 'lost');
    sim.frozen = {};
    sim.run(500, 0);
    assert.strictEqual(white_rabbit.relative_heading_data.status, 'lost', 'no magnetic re-anchor');
    // usable() also checks the tick clock against real time — pin it.
    white_rabbit.relative_heading_data.last_tick_ts = Date.now();
    assert.strictEqual(get_heading(white_rabbit), 222);
    assert.ok(sim.lines.some(l => l.includes('FELL BACK')));
});

test('failure: an NDOF (magnetic) BNO055 is never read', () => {
    const rover = make_rover();
    rover.white_rabbit.bno055.mode = 'ndof';
    relative_heading.start(rover.white_rabbit, 0, 'car_undock', rover.sim.t);
    assert.deepStrictEqual(rover.white_rabbit.relative_heading_data.sources.map(s => s.name), ['hwt905']);
});

test('failure: a BNO055 whose fusion stopped is dropped', () => {
    const { white_rabbit, sim } = started(0);
    white_rabbit.bno055.sensors[1].fusing = false;
    sim.turn(30);
    assert.strictEqual(white_rabbit.relative_heading_data.sources.find(s => s.name === 'bno055_0x29').baselined, false);
    close(white_rabbit.relative_heading_data.heading, 30, 0.01);
});

// --- navigation switch and mission lifecycle -----------------------------------------------

test('navigation: get_heading ignores the estimator unless use_for_navigation', () => {
    const { white_rabbit, sim } = started(10);
    white_rabbit.imu_data.heading = 300;
    sim.turn(20);
    assert.strictEqual(get_heading(white_rabbit), 300);
    white_rabbit.imu.relative_heading.use_for_navigation = true;
    white_rabbit.relative_heading_data.last_tick_ts = Date.now();
    close(get_heading(white_rabbit), 30, 0.01);
});

test('mission: start right after undock keeps the car anchor', () => {
    const { white_rabbit, sim } = started(90);
    sim.turn(15);
    relative_heading.mission_start(white_rabbit, sim.t);
    close(white_rabbit.relative_heading_data.heading, 105, 0.01);
    assert.strictEqual(white_rabbit.relative_heading_data.anchor_source, 'car_undock');
});

test('mission: start without an undock re-anchors from the existing heading, and says so', () => {
    const rover = make_rover();
    rover.white_rabbit.imu_data.heading = 250;
    relative_heading.mission_start(rover.white_rabbit, rover.sim.t);
    assert.strictEqual(rover.white_rabbit.relative_heading_data.anchor_source, 'existing_heading_no_undock');
    close(rover.white_rabbit.relative_heading_data.heading, 250, 0.01);
});

test('mission: a stale undock anchor is replaced at the next mission', () => {
    const { white_rabbit, sim } = started(90);
    sim.run(130000, 0);
    white_rabbit.imu_data.heading = 12;
    relative_heading.mission_start(white_rabbit, sim.t);
    assert.strictEqual(white_rabbit.relative_heading_data.anchor_source, 'existing_heading_no_undock');
});

test('logging: one comparison line per second with both estimators', () => {
    const { white_rabbit, sim } = started(90);
    white_rabbit.imu_data.heading = 95;
    sim.run(3100, 0);
    const summaries = sim.lines.filter(l => l.startsWith('relative heading: fused='));
    assert.ok(summaries.length >= 3 && summaries.length <= 4, `got ${summaries.length}`);
    assert.match(summaries[0], /fused=90\.0 existing=95\.0 diff=-5\.0 status=ok nav=off/);
});
