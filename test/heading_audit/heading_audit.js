'use strict';
// Heading pipeline audit — isolated, hardware-free.
//
// Feeds synthetic compass readings, GPS positions and waypoints into Noah's REAL production
// functions (required directly, or lifted verbatim out of the source when the math is inline)
// and compares every answer against an independently derived reference.
//
// Run:   node test/heading_audit/heading_audit.js
// Out:   test/heading_audit/results/summary.json + results.csv (one row per test case)
//
// Safety: compass_calibration persists offsets to setup.json / setup_example.json. Those writes
// are intercepted here, and both files are hashed before and after — the run aborts loudly if
// either one changed. No serial port, I2C bus or Pixhawk is opened.

const fs     = require('fs');
const path   = require('path');
const vm     = require('vm');
const crypto = require('crypto');

const ROOT    = path.resolve(__dirname, '../..');
const LIB     = (p) => path.join(ROOT, 'lib', p);
const OUT_DIR = path.join(__dirname, 'results');

// ---------------------------------------------------------------------------------------------
// Safety net: never let the audit touch the real config files.
// ---------------------------------------------------------------------------------------------
const SETUP_FILES = [path.join(ROOT, 'setup.json'), path.join(ROOT, 'setup_example.json')];
const sha = (f) => crypto.createHash('sha256').update(fs.readFileSync(f)).digest('hex');
const setup_hash_before = SETUP_FILES.map(sha);
const real_write  = fs.writeFileSync;
const real_rename = fs.renameSync;
const intercepted_writes = [];
const is_setup_path = (p) => /setup(_example)?\.json(\.tmp)?$/.test(String(p));
fs.writeFileSync = function (p, ...rest) {
    if (is_setup_path(p)) { intercepted_writes.push(String(p)); return; }
    return real_write.call(fs, p, ...rest);
};
fs.renameSync = function (a, b) {
    if (is_setup_path(a) || is_setup_path(b)) { intercepted_writes.push(String(b)); return; }
    return real_rename.call(fs, a, b);
};

const SETUP = JSON.parse(fs.readFileSync(path.join(ROOT, 'setup.json'), 'utf8'));
const NAV   = SETUP.nav_tuning;

// ---------------------------------------------------------------------------------------------
// Independent reference math — derived here, never borrowed from the code under test.
// ---------------------------------------------------------------------------------------------
const D2R = Math.PI / 180;
const R_EARTH = 6371008.8;                     // IUGG mean radius (m)
const HOME = { lat: 39.3836653, lng: -84.2500228 };   // first Atlas waypoint of today's dispatch

// Signed shortest rotation a→b... expressed as wrap(x) into [-180, 180).
const wrap180 = (x) => ((((x + 180) % 360) + 360) % 360) - 180;
const wrap360 = (x) => ((x % 360) + 360) % 360;
// Circular absolute error |actual - expected|, so 359.9 vs 0.1 counts as 0.2°, not 359.8°.
const cerr = (actual, expected) => Math.abs(wrap180(actual - expected));
// Two signed rotations agree if equal, or both are the ambiguous half-turn (±180).
const same_rotation = (a, b, tol = 1e-6) =>
    Math.abs(a - b) <= tol || (Math.abs(Math.abs(a) - 180) <= tol && Math.abs(Math.abs(b) - 180) <= tol);

// Local tangent plane (ENU). A compass bearing θ (clockwise from true north) points along
// east = sin θ, north = cos θ. Bearing from a displacement = atan2(east, north) — east FIRST.
function enu_destination(lat, lng, bearing_deg, dist_m) {
    const north = Math.cos(bearing_deg * D2R) * dist_m;
    const east  = Math.sin(bearing_deg * D2R) * dist_m;
    return {
        lat: lat + (north / R_EARTH) / D2R,
        lng: lng + (east / (R_EARTH * Math.cos(lat * D2R))) / D2R
    };
}
function enu_vector(lat1, lng1, lat2, lng2) {
    const mid = ((lat1 + lat2) / 2) * D2R;
    return {
        east:  (lng2 - lng1) * D2R * R_EARTH * Math.cos(mid),
        north: (lat2 - lat1) * D2R * R_EARTH
    };
}
const enu_bearing = (v) => wrap360(Math.atan2(v.east, v.north) / D2R);

// Yaw of a NED body quaternion (ZYX / Tait-Bryan): ψ = atan2(2(wz + xy), 1 − 2(y² + z²)).
const quat_yaw_deg = (q) => wrap360(Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) / D2R);

// ---------------------------------------------------------------------------------------------
// Source extraction — lift inline math out of production files verbatim, so the audit tests
// the code as written. A snippet that no longer exists fails the run rather than going stale.
// ---------------------------------------------------------------------------------------------
const source_cache = {};
const src = (file) => (source_cache[file] = source_cache[file] || fs.readFileSync(LIB(file), 'utf8'));

function extract_lines(file, first_line_snippet, count) {
    const lines = src(file).split('\n');
    const i = lines.findIndex((l) => l.includes(first_line_snippet));
    if (i < 0) throw new Error(`audit: snippet not found in lib/${file}: ${first_line_snippet}`);
    return { file: `lib/${file}`, line: i + 1, text: lines.slice(i, i + count).join('\n') };
}

function extract_function(file, header) {
    const s = src(file);
    const i = s.indexOf(header);
    if (i < 0) throw new Error(`audit: function not found in lib/${file}: ${header}`);
    let depth = 0, k = s.indexOf('{', i);
    for (; k < s.length; k++) {
        if (s[k] === '{') depth++;
        else if (s[k] === '}' && --depth === 0) break;
    }
    return { file: `lib/${file}`, line: s.slice(0, i).split('\n').length, text: s.slice(i, k + 1) };
}

// Build a function from extracted statements: params in, `ret` out.
function lift(extracted, params, ret) {
    // eslint-disable-next-line no-new-func
    const fn = new Function(...params, `${extracted.text}\nreturn ${ret};`);
    fn.where = `${extracted.file}:${extracted.line}`;
    return fn;
}

// ---------------------------------------------------------------------------------------------
// Result collection
// ---------------------------------------------------------------------------------------------
const results = [];
function record(suite, name, expected, actual, error_deg, pass, fn, status) {
    results.push({
        suite, case: name,
        expected: typeof expected === 'number' ? +expected.toFixed(6) : expected,
        actual:   typeof actual   === 'number' ? +actual.toFixed(6)   : actual,
        error_deg: typeof error_deg === 'number' ? +error_deg.toFixed(6) : error_deg,
        status: status || (pass ? 'PASS' : 'FAIL'),
        fn
    });
}

// =============================================================================================
// S1 — Bearing functions vs ENU reference, every integer bearing + boundary fractions
// =============================================================================================
function suite_bearings() {
    const get_bearing = require(LIB('mission/get_bearing.js'));
    const calculate_bearing = require(LIB('navigation/calculate_bearing.js'));
    const wr = { calculate_bearing };

    const bearings = [];
    for (let b = 0; b < 360; b++) bearings.push(b);
    bearings.push(0.001, 0.1, 89.999, 90.001, 179.9, 180.1, 269.999, 359.9, 359.999);

    for (const dist of [2, 10, 100]) {
        for (const b of bearings) {
            const t = enu_destination(HOME.lat, HOME.lng, b, dist);
            const a1 = get_bearing(HOME.lat, HOME.lng, t.lat, t.lng);
            const e1 = cerr(a1, b);
            record('S1 bearing', `get_bearing ${dist}m @${b}°`, b, a1, e1, e1 < 0.01 && a1 >= 0 && a1 < 360,
                'lib/mission/get_bearing.js:1 get_bearing');
            const a2 = calculate_bearing.bearing(wr, HOME.lat, HOME.lng, t.lat, t.lng);
            const e2 = cerr(a2, b);
            record('S1 bearing', `calculate_bearing ${dist}m @${b}°`, b, a2, e2, e2 < 0.01 && a2 >= 0 && a2 < 360,
                'lib/navigation/calculate_bearing.js:11 calculate_bearing.bearing');
        }
    }
    // radians mode returns (-π, π] — documented contract check
    const t = enu_destination(HOME.lat, HOME.lng, 270, 10);
    const rad = calculate_bearing.bearing(wr, HOME.lat, HOME.lng, t.lat, t.lng, 'radians');
    record('S1 bearing', 'calculate_bearing radians @270° returns -π/2 (not 3π/2)', -90, rad / D2R,
        cerr(rad / D2R, -90), Math.abs(rad / D2R + 90) < 0.01, 'lib/navigation/calculate_bearing.js:21', 'INFO');

    // Implicit globals: y, x, brng are assigned without var/let.
    const leaked = ['x', 'y', 'brng'].filter((k) => Object.prototype.hasOwnProperty.call(globalThis, k));
    record('S1 bearing', 'calculate_bearing leaks no globals', 'none', leaked.join(',') || 'none', null,
        leaked.length === 0, 'lib/navigation/calculate_bearing.js:17-19');
    for (const k of leaked) delete globalThis[k];
}

// =============================================================================================
// S2 — Static scan: every get_bearing / gps_distance call passes (lat, lng, lat, lng)
// =============================================================================================
function suite_argument_order() {
    const files = [];
    (function walk(d) {
        for (const e of fs.readdirSync(d, { withFileTypes: true })) {
            const p = path.join(d, e.name);
            if (e.isDirectory()) walk(p);
            else if (e.name.endsWith('.js') && !/mavlink/.test(e.name)) files.push(p);
        }
    })(path.join(ROOT, 'lib'));

    const call_rx = /\b(get_bearing|gps_distance)\(\s*([^;]*?)\)\s*[;*)]/gs;
    for (const f of files) {
        const s = fs.readFileSync(f, 'utf8');
        let m;
        while ((m = call_rx.exec(s))) {
            if (/function\s*$/.test(s.slice(Math.max(0, m.index - 20), m.index))) continue; // definitions
            const args = m[2].split(/,(?![^(]*\))/).map((a) => a.trim().replace(/\s+/g, ' '));
            if (args.length !== 4) continue;
            const lat_like = (a) => /lat/i.test(a) && !/lng|lon/i.test(a.replace(/.*\./, ''));
            const lng_like = (a) => /lng|lon/i.test(a.replace(/.*\./, ''));
            const ok = lat_like(args[0]) && lng_like(args[1]) && lat_like(args[2]) && lng_like(args[3]);
            const line = s.slice(0, m.index).split('\n').length;
            record('S2 lat/lng order', `${m[1]}(${args.map((a) => a.replace(/.*\./, '')).join(', ')})`,
                '(lat, lng, lat, lng)', ok ? '(lat, lng, lat, lng)' : `(${args.join(', ')})`, null, ok,
                `${path.relative(ROOT, f)}:${line}`);
        }
    }
}

// =============================================================================================
// S3 — coordinates_offset (GPS antenna → rover centre lever arm) vs ENU reference
// =============================================================================================
function suite_coordinates_offset() {
    const coordinates_offset = require(LIB('navigation/coordinates_offset.js'));
    for (const dist of [NAV.gps_forward_offset_m, 10]) {
        for (let b = 0; b < 360; b++) {
            const [lat, lng] = coordinates_offset(dist, HOME.lat, HOME.lng, b);
            const v = enu_vector(HOME.lat, HOME.lng, lat, lng);
            const got_b = enu_bearing(v), got_d = Math.hypot(v.east, v.north);
            const e = cerr(got_b, b);
            record('S3 lever arm', `coordinates_offset ${dist}m @${b}°`, b, got_b, e,
                e < 0.01 && Math.abs(got_d - dist) < 1e-3 * dist, 'lib/navigation/coordinates_offset.js:1');
        }
    }
    // Inputs > 360 (pixhawk_message_handler passes get_heading()+180, up to 539.9°)
    const [a1, b1] = coordinates_offset(1, HOME.lat, HOME.lng, 450);
    const [a2, b2] = coordinates_offset(1, HOME.lat, HOME.lng, 90);
    const e = Math.hypot(...Object.values(enu_vector(a1, b1, a2, b2)));
    record('S3 lever arm', 'heading+180 > 360 accepted (450° ≡ 90°)', 0, e, null, e < 1e-6,
        'lib/pixhawk/pixhawk_message_handler.js:218');
}

// =============================================================================================
// S4 — HWT905 driver end to end: synthetic 0x55 packets → imu_data.heading → get_heading
// =============================================================================================
function witmotion_packet(type, words) {
    const b = Buffer.alloc(11);
    b[0] = 0x55; b[1] = type;
    words.forEach((w, i) => b.writeInt16LE(w, 2 + 2 * i));
    let s = 0;
    for (let i = 0; i < 10; i++) s += b[i];
    b[10] = s & 0xff;
    return b;
}
// WitMotion yaw register: degrees CCW-positive (right-hand, Z up), scaled 180/32768, int16.
function yaw_word_for_compass_heading(h_deg) {
    const yaw_ccw = wrap180(-h_deg);                 // compass heading (CW) → sensor yaw (CCW)
    return Math.max(-32768, Math.min(32767, Math.round(yaw_ccw * 32768 / 180)));
}

function make_hwt905_rig(offset_deg) {
    const ports = [];
    class FakeSerialPort {
        constructor(opts) { this.opts = opts; this.handlers = {}; this.writes = []; ports.push(this); }
        on(evt, fn) { this.handlers[evt] = fn; return this; }
        write(buf) { this.writes.push(Buffer.from(buf)); }
        emit(evt, ...a) { if (this.handlers[evt]) this.handlers[evt](...a); }
    }
    const wr = {
        SerialPort: FakeSerialPort,
        imu: {
            compass_offset_deg: offset_deg,
            witmotion_hwt905: Object.assign({ port_path: '/dev/fake' }, SETUP.imu.witmotion_hwt905)
        },
        imu_data: { connected: false },
        logs: { imu: { log() {} } },
        send_imu_to_pixhawk() {},
        get_heading: require(LIB('navigation/get_heading.js'))
    };
    const log = console.log; console.log = () => {};
    require(LIB('imu/connect_to_witmotion_hwt905.js'))(wr);
    ports[0].emit('open');
    console.log = log;
    return { wr, port: ports[0] };
}

async function suite_hwt905() {
    const FN = 'lib/imu/connect_to_witmotion_hwt905.js:184-187';
    for (const offset of [0, SETUP.imu.compass_offset_deg, -140.1, 179.5, -179.5]) {
        const { wr, port } = make_hwt905_rig(offset);
        const headings = [];
        for (let h = 0; h < 360; h++) headings.push(h);
        headings.push(0.004, 179.99, 180, 180.01, 359.99);
        for (const h of headings) {
            port.emit('data', witmotion_packet(0x53, [0, 0, yaw_word_for_compass_heading(h), 2000]));
            const expected = wrap360(h + offset);
            const raw_e = cerr(wr.imu_data.heading_raw, h);
            const e = cerr(wr.get_heading(wr), expected);
            const in_range = wr.imu_data.heading >= 0 && wr.imu_data.heading < 360;
            record('S4 HWT905→get_heading', `offset ${offset}° raw ${h}°`, expected, wr.get_heading(wr), e,
                e < 0.011 && raw_e < 0.011 && in_range, FN);
        }
    }

    // Framing: one packet split byte-by-byte, preceded by garbage and a corrupted packet.
    {
        const { wr, port } = make_hwt905_rig(0);
        const bad = witmotion_packet(0x53, [0, 0, yaw_word_for_compass_heading(10), 0]); bad[10] ^= 0xff;
        const good = witmotion_packet(0x53, [0, 0, yaw_word_for_compass_heading(123.4), 0]);
        const stream = Buffer.concat([Buffer.from([0x00, 0x55, 0x13]), bad, good]);
        for (const byte of stream) port.emit('data', Buffer.from([byte]));
        const e = cerr(wr.imu_data.heading, 123.4);
        record('S4 HWT905→get_heading', 'framing: garbage + bad checksum + byte-split packet', 123.4,
            wr.imu_data.heading, e, e < 0.011, 'lib/imu/connect_to_witmotion_hwt905.js:141-219');
    }

    // Gyro z sign vs heading sign. Turn clockwise at +30°/s compass-rate: sensor gyro reports −30 (CCW+).
    {
        const { wr, port } = make_hwt905_rig(0);
        const w = Math.round(-30 * 32768 / 2000);
        port.emit('data', witmotion_packet(0x52, [0, 0, w, 0]));
        port.emit('data', witmotion_packet(0x53, [0, 0, yaw_word_for_compass_heading(45), 0]));
        const gz = wr.imu_data.angular_velocity.z;
        record('S4 HWT905→get_heading', 'gyro z sign matches heading sign (CW turn → +rate)', 30, gz,
            Math.abs(gz - 30), Math.abs(gz - 30) < 0.1, 'lib/imu/connect_to_witmotion_hwt905.js:170,196', 'LATENT');
    }

    // The algorithm register writes sent on connect (WitMotion standard protocol, FF AA reg lo hi).
    {
        const { port } = make_hwt905_rig(0);
        await new Promise((r) => setTimeout(r, 500));
        const got = port.writes.map((b) => b.toString('hex')).join(' ');
        const want = 'ffaa6988b5 ffaa240000 ffaa000000';
        record('S4 HWT905→get_heading', '9-axis assert bytes: unlock, AXIS6=0, save', want, got, null, got === want,
            'lib/imu/connect_to_witmotion_hwt905.js:65-75');
    }
}

// =============================================================================================
// S5 — get_heading robustness: missing / stale / disconnected data
// =============================================================================================
function suite_get_heading() {
    const get_heading = require(LIB('navigation/get_heading.js'));
    const FN = 'lib/navigation/get_heading.js:4-6';
    let wr = { imu_data: { heading: 123.4, connected: true, timestamp: Date.now() } };
    record('S5 get_heading', 'fresh reading', 123.4, get_heading(wr), cerr(get_heading(wr), 123.4), get_heading(wr) === 123.4, FN);
    wr = { imu_data: { heading: 0, connected: true, timestamp: Date.now() } };
    record('S5 get_heading', 'true north (0°) is not treated as missing', 0, get_heading(wr), 0, get_heading(wr) === 0, FN);
    wr = { imu_data: { connected: false } };
    const missing = get_heading(wr);
    record('S5 get_heading', 'no heading yet → should be null/NaN, not 0° (north)', 'null', missing, null,
        missing === null || Number.isNaN(missing), FN);
    wr = { imu_data: { heading: 250, connected: false, timestamp: Date.now() - 10000 } };
    const stale = get_heading(wr);
    record('S5 get_heading', 'sensor disconnected 10 s ago → should be null, not the frozen value', 'null', stale, null,
        stale === null || Number.isNaN(stale), FN);
}

// =============================================================================================
// S6 — Every shortest-angle / heading-error implementation, all 129,600 integer (h, b) pairs
// =============================================================================================
function suite_shortest_angle() {
    const rm = 'navigation/run_mission.js';
    const helpers = ['function clamp', 'function wrap_deg_180', 'function blend_bearing_shortest']
        .map((h) => extract_function(rm, h).text).join('\n');
    const H = vm.runInNewContext(`${helpers};({ wrap_deg_180, blend_bearing_shortest })`, { Math });

    const signed_diff_cal = vm.runInNewContext(
        `${extract_function('imu/compass_calibration.js', 'function signed_diff').text};signed_diff`, {});
    const signed_diff_watch = vm.runInNewContext(
        `${extract_function('imu/compass_watch.js', 'function signed_diff').text};signed_diff`, {});
    const normalize_rel = vm.runInNewContext(
        `${extract_function('mission/avoid_object.js', 'function normalize_relative_angle').text};normalize_relative_angle`, {});
    const { signed_angle_delta_rad } = require(LIB('dance_moves/dance_utils.js'));

    const impls = [
        { name: 'run_mission yaw_to_waypoint (main heading error)',
          f: lift(extract_lines(rm, 'let yaw_to_waypoint = (waypoint_bearing - white_rabbit_heading + 360) % 360;', 2),
                  ['waypoint_bearing', 'white_rabbit_heading'], 'yaw_to_waypoint'), args: (h, b) => [b, h] },
        { name: 'run_mission nav_yaw (2-wheel steering)',
          f: lift(extract_lines(rm, 'let nav_yaw = (nav_bearing - white_rabbit_heading + 360) % 360;', 2),
                  ['nav_bearing', 'white_rabbit_heading'], 'nav_yaw'), args: (h, b) => [b, h] },
        { name: 'run_mission next_yaw_error',
          f: lift(extract_lines(rm, 'let next_yaw_error = (next_bearing - white_rabbit_heading + 360) % 360;', 2),
                  ['next_bearing', 'white_rabbit_heading'], 'next_yaw_error'), args: (h, b) => [b, h] },
        { name: 'run_mission dock _hdg_err',
          f: lift(extract_lines(rm, 'let _hdg_err = (_undock_hdg - _cur_hdg + 360) % 360;', 2),
                  ['_undock_hdg', '_cur_hdg'], '_hdg_err'), args: (h, b) => [b, h] },
        { name: 'run_mission wrap_deg_180(b-h)', f: (b, h) => H.wrap_deg_180(b - h), args: (h, b) => [b, h],
          where: `lib/${rm}:${extract_function(rm, 'function wrap_deg_180').line}` },
        { name: 'yaw_for_package_delivery yaw_error',
          f: lift(extract_lines('navigation/yaw_white_rabbit_for_package_delivery.js',
                  'let yaw_error = (white_rabbit.mission.package_delivery_yaw - white_rabbit_heading + 360) % 360;', 2),
                  ['white_rabbit', 'white_rabbit_heading'], 'yaw_error'),
          args: (h, b) => [{ mission: { package_delivery_yaw: b } }, h] },
        { name: 'follow_the_yellow_brick_road fallback _yaw_error',
          f: lift(extract_lines('yellow_brick_road/follow_the_yellow_brick_road.js',
                  'var _yaw_error = ((_bearing - white_rabbit.get_heading(white_rabbit) + 540) % 360) - 180;', 1),
                  ['_bearing', 'white_rabbit'], '_yaw_error'),
          args: (h, b) => [b, { get_heading: () => h }] },
        { name: 'preform_turn heading_diff',
          f: lift(extract_lines('mission/preform_turn.js', 'var heading_diff = target_heading - current_heading;', 3),
                  ['target_heading', 'current_heading'], 'heading_diff'), args: (h, b) => [b, h] },
        { name: 'avoid_object normalize_relative_angle(b-h)', f: (b, h) => normalize_rel(b - h), args: (h, b) => [b, h],
          where: `lib/mission/avoid_object.js:${extract_function('mission/avoid_object.js', 'function normalize_relative_angle').line}` },
        { name: 'compass_calibration signed_diff(b,h)', f: (b, h) => signed_diff_cal(b, h), args: (h, b) => [b, h],
          where: `lib/imu/compass_calibration.js:${extract_function('imu/compass_calibration.js', 'function signed_diff').line}` },
        { name: 'compass_watch signed_diff(b,h)', f: (b, h) => signed_diff_watch(b, h), args: (h, b) => [b, h],
          where: `lib/imu/compass_watch.js:${extract_function('imu/compass_watch.js', 'function signed_diff').line}` },
        { name: 'journey diff',
          f: lift(extract_lines('journey/white_rabbit_journey.js', 'let diff = ((bearing - prev_bearing + 540) % 360) - 180;', 1),
                  ['bearing', 'prev_bearing'], 'diff'), args: (h, b) => [b, h] },
        { name: 'dance_utils signed_angle_delta_rad', f: (h, b) => signed_angle_delta_rad(h * D2R, b * D2R) / D2R,
          args: (h, b) => [h, b], where: 'lib/dance_moves/dance_utils.js:12' },
    ];

    const fractional = [[359.9, 0.1], [0.1, 359.9], [180, 0], [0, 180], [179.999, 0], [0, 180.001], [270.5, 89.5], [90, 270.0001]];
    for (const impl of impls) {
        const where = impl.where || impl.f.where;
        let worst = { e: 0 }, fails = 0, n = 0;
        const pairs = [];
        for (let h = 0; h < 360; h++) for (let b = 0; b < 360; b++) pairs.push([h, b]);
        pairs.push(...fractional);
        for (const [h, b] of pairs) {
            const got = impl.f(...impl.args(h, b));
            const ref = wrap180(b - h);
            n++;
            if (!same_rotation(got, ref, 1e-9)) {
                fails++;
                const e = Math.abs(got - ref);
                if (e > worst.e) worst = { e, h, b, got, ref };
            }
        }
        record('S6 shortest angle', `${impl.name}: ${n} (heading, bearing) pairs`, 'wrap180(b − h) for all',
            fails ? `${fails} wrong, e.g. h=${worst.h} b=${worst.b} → ${worst.got} (want ${worst.ref})` : 'all correct',
            fails ? worst.e : 0, fails === 0, where);
    }

    // Out-of-range input robustness (values outside [0,360) do reach some of these from config/Atlas).
    const main = impls[0];
    for (const [h, b] of [[-5, 10], [365, 10], [10, 725], [720.5, 0], [1000, 0]]) {
        const got = main.f(...main.args(h, b));
        const ref = wrap180(b - h);
        record('S6 shortest angle', `run_mission yaw_to_waypoint, out-of-range h=${h} b=${b}`, ref, got,
            Math.abs(got - ref), same_rotation(got, ref, 1e-9), main.f.where,
            same_rotation(got, ref, 1e-9) ? 'PASS' : 'LATENT');
    }

    // blend_bearing_shortest crosses north the short way.
    for (const [from, to, t, want] of [[350, 10, 0.5, 0], [10, 350, 0.5, 0], [170, 190, 0.5, 180], [90, 270.1, 0.5, 0.05], [90, 269.9, 0.5, 179.95]]) {
        const got = H.blend_bearing_shortest(from, to, t);
        record('S6 shortest angle', `blend_bearing_shortest(${from}, ${to}, ${t})`, want, got, cerr(got, want),
            cerr(got, want) < 1e-6, `lib/${rm}:${extract_function(rm, 'function blend_bearing_shortest').line}`);
    }

    // Delivery alignment check (absolute circular distance).
    const abs_diff = lift(extract_lines('navigation/yaw_white_rabbit_for_package_delivery.js',
        'const diff = Math.abs(white_rabbit_heading - white_rabbit.mission.package_delivery_yaw);', 2),
        ['white_rabbit', 'white_rabbit_heading'], 'angleDifference');
    let bad = 0;
    for (let h = 0; h < 360; h++) for (const y of [360, 0, 1, 179, 180, 359]) {
        if (Math.abs(abs_diff({ mission: { package_delivery_yaw: y } }, h) - Math.abs(wrap180(y - h))) > 1e-9) bad++;
    }
    record('S6 shortest angle', 'yaw_for_package_delivery angleDifference (incl. target 360)', 0, bad, null, bad === 0, abs_diff.where);
}

// =============================================================================================
// S7 — Compass calibration: offset algebra, wraparound, guards, and GPS-bearing noise
// =============================================================================================
function make_cal_rig(offset) {
    const gps_distance = require(path.join(ROOT, 'node_modules/gps-distance'));
    const logs = [];
    return {
        imu: { compass_offset_deg: offset, auto_calibrate: true },
        imu_data: { heading_raw: 0 },
        robot_data: { robot_latitude: HOME.lat, robot_longitude: HOME.lng },
        bno055: { sensors: [] },
        compass_watch_data: { prev: {} },
        gps_distance,
        get_bearing: require(LIB('mission/get_bearing.js')),
        logs: { run_mission: { log: (m) => logs.push(m) } },
        _logs: logs
    };
}

function suite_calibration() {
    const cal = require(LIB('imu/compass_calibration.js'));

    // a) set_heading: after a manual/car sync, raw + offset must equal the declared heading.
    let fails = 0, worst = 0;
    for (let target = 0; target < 360; target += 1) for (const raw of [0, 0.5, 90, 179.9, 180, 270, 359.9]) {
        const wr = make_cal_rig(0); wr.imu_data.heading_raw = raw;
        cal.set_heading(wr, target);
        const e = cerr(raw + wr.imu.compass_offset_deg, target);
        if (e > 1e-9) fails++; worst = Math.max(worst, e);
    }
    record('S7 calibration', 'set_heading: raw + offset == target (360 targets × 7 raws)', 0, worst, worst, fails === 0,
        'lib/imu/compass_calibration.js:254-288');
    {
        const wr = make_cal_rig(0); wr.imu_data.heading_raw = 10;
        cal.set_heading(wr, 125.8 + 90);    // exactly what the undock car sync passes
        record('S7 calibration', 'car sync set_heading(car + 90) with car=125.8', 215.8, wrap360(10 + wr.imu.compass_offset_deg),
            cerr(10 + wr.imu.compass_offset_deg, 215.8), cerr(10 + wr.imu.compass_offset_deg, 215.8) < 1e-9,
            'lib/dock/down_the_rabbit_hole.js:44-50');
    }

    // b) apply_segment, noiseless: drive 2 m straight at true heading T with raw = T − O_true.
    const step = (cur, ideal) => {
        const ch = Math.max(-3, Math.min(3, 0.3 * wrap180(ideal - cur)));
        return wrap180(cur + ch);
    };
    const cases = [];
    for (const T of [0, 45, 90, 135, 180, 225, 270, 315, 359.5]) cases.push({ T, O_true: 7.09, O_cur: 5 });
    cases.push({ T: 90, O_true: -179, O_cur: 179 }, { T: 270, O_true: 179, O_cur: -179 },
        { T: 0, O_true: 0, O_cur: 90 }, { T: 0, O_true: 90, O_cur: -90 });
    for (const c of cases) {
        const wr = make_cal_rig(c.O_cur);
        const end = enu_destination(HOME.lat, HOME.lng, c.T, 2);
        const raw = wrap360(c.T - c.O_true);
        wr.robot_data.robot_latitude = end.lat; wr.robot_data.robot_longitude = end.lng; wr.imu_data.heading_raw = raw;
        const ok = cal.calibrate_undock_segment(wr, { lat: HOME.lat, lng: HOME.lng, raw_heading: raw }, 2);
        const want = step(c.O_cur, c.O_true);
        const e = cerr(wr.imu.compass_offset_deg, want);
        record('S7 calibration', `segment T=${c.T}° true_offset=${c.O_true} cur=${c.O_cur}`, want, wr.imu.compass_offset_deg,
            e, ok && e < 0.01, 'lib/imu/compass_calibration.js:101-166 apply_segment');
    }

    // c) Guards.
    {
        const wr = make_cal_rig(0);
        const end = enu_destination(HOME.lat, HOME.lng, 90, 2);
        wr.robot_data.robot_latitude = end.lat; wr.robot_data.robot_longitude = end.lng; wr.imu_data.heading_raw = 100;
        const ok = cal.calibrate_undock_segment(wr, { lat: HOME.lat, lng: HOME.lng, raw_heading: 80 }, 2);
        record('S7 calibration', 'rejects a curved segment (raw swung 20°)', 'rejected', ok ? 'accepted' : 'rejected', null, !ok,
            'lib/imu/compass_calibration.js:110-115');
    }
    {
        const wr = make_cal_rig(0);
        const end = enu_destination(HOME.lat, HOME.lng, 90, 2.96);
        wr.robot_data.robot_latitude = end.lat; wr.robot_data.robot_longitude = end.lng; wr.imu_data.heading_raw = 90;
        const ok = cal.calibrate_undock_segment(wr, { lat: HOME.lat, lng: HOME.lng, raw_heading: 90 }, 1.03);
        record('S7 calibration', 'rejects odo 1.03 m vs GPS 2.96 m (today run 3)', 'rejected', ok ? 'accepted' : 'rejected', null, !ok,
            'lib/imu/compass_calibration.js:118-123');
    }
    {
        const wr = make_cal_rig(0);
        const end = enu_destination(HOME.lat, HOME.lng, 90, 1.0);
        wr.robot_data.robot_latitude = end.lat; wr.robot_data.robot_longitude = end.lng; wr.imu_data.heading_raw = 90;
        const ok = cal.calibrate_undock_segment(wr, { lat: HOME.lat, lng: HOME.lng, raw_heading: 90 }, 1.0);
        record('S7 calibration', `undock segment shorter than SEGMENT_DISTANCE_M (2 m) → should be rejected (setup irlock.post_ramp_drive_distance_m=${SETUP.irlock.post_ramp_drive_distance_m} m)`,
            'rejected', ok ? 'accepted' : 'rejected', null, !ok, 'lib/imu/compass_calibration.js:234-245 calibrate_undock_segment');
    }

    // d) GPS bearing noise over a segment. Independent theory: both endpoints carry independent
    //    horizontal noise σ per axis, so the cross-track component of the difference has σ·√2 and
    //    σ_bearing ≈ atan(σ·√2 / L).
    const get_bearing = require(LIB('mission/get_bearing.js'));
    let seed = 12345;
    const rand = () => ((seed = (seed * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
    const gauss = () => Math.sqrt(-2 * Math.log(rand() + 1e-12)) * Math.cos(2 * Math.PI * rand());
    for (const [sigma, label] of [[0.10, 'RTK float (h_acc 0.10 m, today)'], [0.014, 'RTK fixed (~0.014 m)']]) {
        for (const L of [1, 2]) {
            const errs = [];
            for (let i = 0; i < 4000; i++) {
                const p0 = enu_destination(HOME.lat, HOME.lng, 0, 0);
                const n0 = enu_destination(p0.lat, p0.lng, 0, sigma * gauss()); const s0 = enu_destination(n0.lat, n0.lng, 90, sigma * gauss());
                const p1 = enu_destination(HOME.lat, HOME.lng, 90, L);
                const n1 = enu_destination(p1.lat, p1.lng, 0, sigma * gauss()); const s1 = enu_destination(n1.lat, n1.lng, 90, sigma * gauss());
                errs.push(wrap180(get_bearing(s0.lat, s0.lng, s1.lat, s1.lng) - 90));
            }
            const sd = Math.sqrt(errs.reduce((a, e) => a + e * e, 0) / errs.length);
            const theory = Math.atan(sigma * Math.SQRT2 / L) / D2R;
            record('S7 calibration', `GPS-bearing 1σ error, ${label}, ${L} m segment`, +theory.toFixed(2), +sd.toFixed(2),
                +sd.toFixed(2), true, 'lib/imu/compass_calibration.js:125 (measurement noise)', 'INFO');
        }
    }
}

// =============================================================================================
// S8 — compass_watch: circular median, outlier vote, jump detector (stationary + spinning)
// =============================================================================================
function make_watch_rig(hwt_heading, bno_headings) {
    const logs = [];
    const now = Date.now();
    return {
        imu_data: { connected: true, timestamp: now, heading: hwt_heading, angular_velocity: { z: 0 } },
        bno055: {
            jump_threshold_deg: SETUP.imu.bno055.jump_threshold_deg,
            disagree_threshold_deg: SETUP.imu.bno055.disagree_threshold_deg,
            sensors: bno_headings.map((h, i) => ({ name: `bno055_${i}`, connected: true, synced: true, timestamp: now,
                heading: h, gyro_z: 0, calibration: { mag: 3 } }))
        },
        zling: { actual_rpm_by_id: { 1: 0, 2: 0, 3: 0, 4: 0 } },
        compass_watch_data: { prev: {}, jump_count: 0, last_jump: null, median_heading: null, spread_deg: 0, outlier: null, last_log_ts: 0 },
        logs: { imu: { log: (m) => logs.push(m) } },
        _logs: logs
    };
}

function suite_compass_watch() {
    const watch = require(LIB('imu/compass_watch.js'));
    const FN = 'lib/imu/compass_watch.js:50-108';

    let wr = make_watch_rig(359, [1, 2]);
    watch(wr);
    record('S8 compass_watch', 'circular median of 359/1/2 is 1 (not 2)', 1, wr.compass_watch_data.median_heading,
        cerr(wr.compass_watch_data.median_heading, 1), wr.compass_watch_data.median_heading === 1, FN);
    record('S8 compass_watch', 'spread of 359/1/2 is 2° (not 357°)', 2, wr.compass_watch_data.spread_deg,
        Math.abs(wr.compass_watch_data.spread_deg - 2), Math.abs(wr.compass_watch_data.spread_deg - 2) < 1e-9, FN);

    wr = make_watch_rig(5.6, [101.2, 101.5]);
    watch(wr);
    record('S8 compass_watch', '3 compasses, HWT905 dragged 95° → outlier hwt905', 'hwt905', wr.compass_watch_data.outlier,
        null, wr.compass_watch_data.outlier === 'hwt905', FN);

    wr = make_watch_rig(5.6, [101.2]);     // today's real configuration: 0x28 absent
    watch(wr);
    record('S8 compass_watch', '2 compasses (0x28 absent, as today), HWT905 dragged 95° → no outlier can be named',
        'disagreement acted on', `outlier=${wr.compass_watch_data.outlier}, spread=${wr.compass_watch_data.spread_deg.toFixed(1)}° — nothing acts on it`,
        wr.compass_watch_data.spread_deg, false, `${FN} (and get_heading never reads it)`);

    // Jump detector — stationary magnetic drag (gyro felt nothing).
    wr = make_watch_rig(100.6, [101.2]);
    watch(wr);
    wr.imu_data.heading = 5.6; wr.imu_data.timestamp += 100;
    watch(wr);
    record('S8 compass_watch', 'stationary 95° step, gyro 0 → JUMP logged', 'JUMP', wr.compass_watch_data.jump_count ? 'JUMP' : 'none',
        null, wr.compass_watch_data.jump_count === 1, FN);

    // Stationary rotation (spin in place) at 30°/s through north, 10 Hz, two full turns: no false jumps.
    wr = make_watch_rig(350, [350]);
    let h = 350;
    for (let i = 0; i < 240; i++) {
        h = wrap360(h + 3);
        wr.imu_data.heading = h; wr.imu_data.timestamp += 100; wr.imu_data.angular_velocity.z = 30;
        wr.bno055.sensors[0].heading = h; wr.bno055.sensors[0].timestamp += 100; wr.bno055.sensors[0].gyro_z = 30;
        watch(wr);
    }
    record('S8 compass_watch', 'spin 720° at 30°/s across north → 0 false jumps', 0, wr.compass_watch_data.jump_count, null,
        wr.compass_watch_data.jump_count === 0, FN);
}

// =============================================================================================
// S9 — ATT_POS_MOCAP quaternion sent to the Pixhawk: yaw(q) must equal get_heading
// =============================================================================================
function suite_quaternion() {
    let captured = null;
    const real_si = global.setInterval, real_ci = global.clearInterval;
    global.setInterval = (fn) => { captured = fn; return 1; };
    global.clearInterval = () => {};
    let att = { roll: 0, pitch: 0 }, hdg = 0, last_q = null;
    function AttPosMocap(t, q) { last_q = q; }
    AttPosMocap.prototype = {};
    const wr = {
        mavlink: { messages: { att_pos_mocap: AttPosMocap }, message: { prototype: { pack() {} } } },
        imu_data: { connected: true },
        get_roll: () => att.roll, get_pitch: () => att.pitch, get_heading: () => hdg,
        send_pixhawk_command() {}
    };
    require(LIB('imu/send_imu_to_pixhawk.js'))(wr);
    global.setInterval = real_si; global.clearInterval = real_ci;

    for (const a of [{ roll: 0, pitch: 0 }, { roll: 0.10, pitch: -0.05 }, { roll: -0.20, pitch: 0.15 }]) {
        att = a;
        let worst = 0, fails = 0;
        for (let h = 0; h < 360; h += 1) {
            hdg = h; captured();
            const q = { w: last_q[0], x: last_q[1], y: last_q[2], z: last_q[3] };
            const e = cerr(quat_yaw_deg(q), h);
            const norm = Math.hypot(q.w, q.x, q.y, q.z);
            if (e > 1e-6 || Math.abs(norm - 1) > 1e-9) fails++;
            worst = Math.max(worst, e);
        }
        record('S9 Pixhawk quaternion', `yaw(q) == heading, 0..359°, roll=${a.roll} pitch=${a.pitch} rad`, 0, worst, worst,
            fails === 0, 'lib/imu/send_imu_to_pixhawk.js:20-28');
    }
}

// =============================================================================================
// S10 — Actuator sign conventions (spin + steering)
// =============================================================================================
function suite_actuators() {
    const yaw = require(LIB('navigation/yaw_white_rabbit.js'));
    const calc = require(LIB('navigation/calc_steering_and_rpm.js'));
    const cmds = {};
    const wr = {
        motor: {},
        servos: { motor_front_driver: { set_pwm: 1750 }, motor_back_driver: { set_pwm: 1750 },
                  motor_front_passenger: { set_pwm: 1750 }, motor_back_passenger: { set_pwm: 1750 } },
        servo_send_command() {},
        move_white_rabbit: (w, id, v) => { cmds[id] = v; }
    };
    // Motor convention (voice_manager.js:299): M1/M2 passenger (right) NEGATIVE = forward,
    // M3/M4 driver (left) POSITIVE = forward. Body yaw rate (CW+) ∝ left_forward − right_forward.
    for (const err of [-170, -30, -0.5, 0, 0.5, 30, 170]) {
        yaw(wr, err, 20);
        const left_fwd = (cmds[3] + cmds[4]) / 2, right_fwd = -(cmds[1] + cmds[2]) / 2;
        const rot = Math.sign(left_fwd - right_fwd);
        record('S10 actuators', `yaw_white_rabbit(${err}°) spins ${err > 0 ? 'clockwise' : err < 0 ? 'counter-clockwise' : 'not at all'}`,
            Math.sign(err), rot, null, rot === Math.sign(err), 'lib/navigation/yaw_white_rabbit.js:14-34');
    }

    // calc_steering_and_rpm: RPM split and wheel-angle split must describe the SAME turn.
    // Wheels on the inside of a turn need the LARGER steer angle and the LOWER speed.
    for (const a of [10, 30]) {
        const r = calc(null, a, 100);
        const left_speed = Math.abs(r.motor_rpm.front_driver), right_speed = Math.abs(r.motor_rpm.front_passenger);
        const rpm_says = left_speed > right_speed ? 'right turn (left faster)' : 'left turn (right faster)';
        const ang_says = Math.abs(r.servo_angles_deg.front_driver) > Math.abs(r.servo_angles_deg.front_passenger)
            ? 'left turn (left wheel steers more)' : 'right turn (right wheel steers more)';
        const consistent = rpm_says.split(' ')[0] === ang_says.split(' ')[0];
        record('S10 actuators', `calc_steering_and_rpm(+${a}°): wheel angles and wheel speeds agree on turn direction`,
            rpm_says, ang_says, null, consistent, 'lib/navigation/calc_steering_and_rpm.js:27-64');
    }
}

// =============================================================================================
// S11 — Waypoint navigation in every direction: 360 headings × 360 waypoint bearings
// =============================================================================================
function suite_navigation() {
    const get_bearing = require(LIB('mission/get_bearing.js'));
    const rm = 'navigation/run_mission.js';
    const yaw_err = lift(extract_lines(rm, 'let yaw_to_waypoint = (waypoint_bearing - white_rabbit_heading + 360) % 360;', 2),
        ['waypoint_bearing', 'white_rabbit_heading'], 'yaw_to_waypoint');
    const steer_block = extract_lines(rm, 'let steering_target_deg = (nav_yaw * effective_steering_gain) + crosstrack_term;', 14);
    if (!steer_block.text.trim().endsWith('white_rabbit.mission.nav_control.last_two_wheel_steering_deg = commanded_steering_deg;'))
        throw new Error('audit: steering block extraction no longer lines up with run_mission.js');
    const steer = lift(steer_block, ['nav_yaw', 'effective_steering_gain', 'crosstrack_term', 'effective_steering_deadband',
        'nav_tuning', 'white_rabbit'], 'commanded_steering_deg');

    // Cardinal / intercardinal headings in detail, then the full 360×360 sweep as a summary.
    const sweep = (headings) => {
        const tally = { spin_ok: 0, spin_bad: 0, steer_ok: 0, steer_bad: 0, deadzone: 0 };
        const dead = [];
        for (const H of headings) for (let B = 0; B < 360; B++) {
            const t = enu_destination(HOME.lat, HOME.lng, B, 15);
            const ref = wrap180(B - H);
            const y = yaw_err(get_bearing(HOME.lat, HOME.lng, t.lat, t.lng), H);
            if (Math.abs(y) > NAV.mission_yaw_start_deg) {
                const dir = Math.sign(y);                     // yaw_white_rabbit spins by sign (S10 verified)
                if (dir === Math.sign(ref) || Math.abs(Math.abs(ref) - 180) < 1e-6) tally.spin_ok++; else tally.spin_bad++;
            } else {
                // Fresh waypoint: slew starts from 0, so a single tick is limited to ±max_delta — sign is what matters.
                const wr = { mission: { nav_control: { last_two_wheel_steering_deg: 0 } } };
                const s = steer(y, NAV.two_wheel_steering_gain, 0, NAV.two_wheel_steering_deadband_deg, NAV, wr);
                if (s === 0 && Math.abs(ref) > 0.01) { tally.deadzone++; dead.push(ref); }
                else if (Math.sign(s) === Math.sign(ref) || Math.abs(ref) <= 0.01) tally.steer_ok++;
                else tally.steer_bad++;
            }
        }
        return { tally, dead };
    };
    for (const H of [0, 45, 90, 135, 180, 225, 270, 315]) {
        const { tally } = sweep([H]);
        record('S11 waypoint nav', `heading ${H}°: 360 waypoints → turns the short way`, 'all correct',
            `spin ok ${tally.spin_ok}, steer ok ${tally.steer_ok}, wrong ${tally.spin_bad + tally.steer_bad}, deadband ${tally.deadzone}`,
            null, tally.spin_bad + tally.steer_bad === 0, `lib/${rm}:${yaw_err.where.split(':')[1]} + :${steer_block.line}`);
    }
    const all = [];
    for (let H = 0; H < 360; H++) all.push(H);
    const { tally, dead } = sweep(all);
    record('S11 waypoint nav', 'all 129,600 (heading, waypoint) combinations: rotation direction', 'all correct',
        `wrong direction: ${tally.spin_bad + tally.steer_bad}`, null, tally.spin_bad + tally.steer_bad === 0,
        `lib/${rm}:${yaw_err.where.split(':')[1]}`);
    const dz = Math.max(...dead.map(Math.abs));
    record('S11 waypoint nav', 'heading errors that produce ZERO steering (2-wheel GPS mode, no cross-track)',
        'any error > 0 corrected', `${tally.deadzone} combos; |error| up to ${dz.toFixed(1)}° gets 0° steering`,
        dz, false, `lib/${rm}:${steer_block.line}-${steer_block.line + 6} (gain ${NAV.two_wheel_steering_gain}, deadband ${NAV.two_wheel_steering_deadband_deg}°)`, 'DESIGN');
}

// =============================================================================================
// S12 — Closed loop: a 25 m GPS leg driven by the real steering code with a biased compass
// =============================================================================================
function suite_closed_loop() {
    const get_bearing = require(LIB('mission/get_bearing.js'));
    const gps_distance = require(path.join(ROOT, 'node_modules/gps-distance'));
    const rm = 'navigation/run_mission.js';
    const helpers = ['function clamp', 'function get_gps_crosstrack_bias_deg'].map((h) => extract_function(rm, h).text).join('\n');
    const { get_gps_crosstrack_bias_deg } = vm.runInNewContext(`${helpers};({ get_gps_crosstrack_bias_deg })`, { Math });
    const nav_yaw_fn = lift(extract_lines(rm, 'let nav_yaw = (nav_bearing - white_rabbit_heading + 360) % 360;', 2),
        ['nav_bearing', 'white_rabbit_heading'], 'nav_yaw');
    const steer = lift(extract_lines(rm, 'let steering_target_deg = (nav_yaw * effective_steering_gain) + crosstrack_term;', 14),
        ['nav_yaw', 'effective_steering_gain', 'crosstrack_term', 'effective_steering_deadband', 'nav_tuning', 'white_rabbit'],
        'commanded_steering_deg');

    const HALF_WB_M = (13 / 2) * 0.0254;     // calc_steering_and_rpm.js wheelbase 13 in
    const LEG_BEARING = 90, LEG_M = 25, V = 0.8, DT = 0.25;
    const start = HOME, goal = enu_destination(HOME.lat, HOME.lng, LEG_BEARING, LEG_M);

    for (const bias of [0, 2, 4, 6, 10]) {
        for (const pull of [0, 1]) {
            const wr = {
                robot_data: { robot_latitude: start.lat, robot_longitude: start.lng },
                mission: { package_delivered: false, current_mission_seq: 2, nav_control: { last_two_wheel_steering_deg: 0 },
                    waypoints: [{ seq: 1, lat: start.lat, lng: start.lng }, { seq: 2, lat: goal.lat, lng: goal.lng }] },
                get_bearing, gps_distance
            };
            // Noah starts the leg the way the 4-wheel spin leaves it: with its COMPASS pointing at the
            // waypoint, so its true heading is off by the compass bias.
            let true_hdg = wrap360(LEG_BEARING - bias), max_xt = 0, t = 0, arrived = false;
            while (t < 120) {
                const pos = { lat: wr.robot_data.robot_latitude, lng: wr.robot_data.robot_longitude };
                const dist = gps_distance(pos.lat, pos.lng, goal.lat, goal.lng) * 1000;
                const v = enu_vector(start.lat, start.lng, pos.lat, pos.lng);
                const xt = v.east * Math.cos(LEG_BEARING * D2R) - v.north * Math.sin(LEG_BEARING * D2R); // + = right of track
                max_xt = Math.max(max_xt, Math.abs(xt));
                if (dist <= NAV.arrival_radius_waypoint_m) { arrived = true; break; }
                const measured = wrap360(true_hdg + bias);
                const ny = nav_yaw_fn(get_bearing(pos.lat, pos.lng, goal.lat, goal.lng), measured);
                const xb = get_gps_crosstrack_bias_deg(wr, goal.lat, goal.lng) * (dist < 1 ? Math.max(0, Math.min(1, dist)) : 1);
                const s = steer(ny, NAV.two_wheel_steering_gain, xb, NAV.two_wheel_steering_deadband_deg, NAV, wr) + pull;
                // Positive steering turns clockwise (S10): yaw rate = v / R, R = half_wb / tan(steer).
                true_hdg = wrap360(true_hdg + (V * Math.tan(s * D2R) / HALF_WB_M) * DT / D2R);
                const nxt = enu_destination(pos.lat, pos.lng, true_hdg, V * DT);
                wr.robot_data.robot_latitude = nxt.lat; wr.robot_data.robot_longitude = nxt.lng;
                t += DT;
            }
            record('S12 closed loop', `25 m leg, compass bias ${bias}°, steering pull ${pull}°`, '≤ 0.30 m off the line',
                `max ${max_xt.toFixed(2)} m off line, ${arrived ? 'arrived' : 'did NOT arrive'} in ${t.toFixed(1)} s`,
                max_xt, arrived && max_xt <= 0.30, `lib/${rm} two-wheel GPS steering`, 'SIM');
        }
    }
}

// =============================================================================================
// Run
// =============================================================================================
(async () => {
    const quiet = console.log;
    try {
        suite_bearings();
        suite_argument_order();
        suite_coordinates_offset();
        console.log = () => {};
        await suite_hwt905();
        console.log = quiet;
        suite_get_heading();
        suite_shortest_angle();
        console.log = () => {};
        suite_calibration();
        console.log = quiet;
        suite_compass_watch();
        suite_quaternion();
        suite_actuators();
        suite_navigation();
        suite_closed_loop();
    } finally {
        console.log = quiet;
        fs.writeFileSync = real_write;
        fs.renameSync = real_rename;
    }

    const changed = SETUP_FILES.filter((f, i) => sha(f) !== setup_hash_before[i]);
    if (changed.length) {
        console.error('AUDIT SAFETY FAILURE: config files changed during the run:', changed);
        process.exit(2);
    }

    fs.mkdirSync(OUT_DIR, { recursive: true });
    const csv_cell = (v) => `"${String(v === null || v === undefined ? '' : v).replace(/"/g, '""')}"`;
    const cols = ['suite', 'case', 'expected', 'actual', 'error_deg', 'status', 'fn'];
    fs.writeFileSync(path.join(OUT_DIR, 'results.csv'),
        [cols.join(','), ...results.map((r) => cols.map((c) => csv_cell(r[c])).join(','))].join('\n') + '\n');

    const by_suite = {};
    for (const r of results) {
        const s = (by_suite[r.suite] = by_suite[r.suite] || { PASS: 0, FAIL: 0, other: 0 });
        if (r.status === 'PASS') s.PASS++; else if (r.status === 'FAIL') s.FAIL++; else s.other++;
    }
    const notable = results.filter((r) => r.status !== 'PASS');
    fs.writeFileSync(path.join(OUT_DIR, 'summary.json'), JSON.stringify({
        ran_at: new Date().toISOString(), total: results.length, by_suite, intercepted_config_writes: intercepted_writes.length, notable
    }, null, 2));

    console.log(`\nHeading audit — ${results.length} checks\n`);
    for (const [s, c] of Object.entries(by_suite)) console.log(`  ${s.padEnd(26)} pass ${String(c.PASS).padStart(5)}  fail ${String(c.FAIL).padStart(3)}  info/design/sim ${c.other}`);
    console.log(`\nNon-passing and informational results (${notable.length}):\n`);
    for (const r of notable) {
        console.log(`  [${r.status}] ${r.suite} — ${r.case}`);
        console.log(`      expected: ${r.expected}\n      actual:   ${r.actual}${r.error_deg !== null && r.error_deg !== undefined ? `\n      error:    ${r.error_deg}` : ''}\n      where:    ${r.fn}`);
    }
    console.log(`\nConfig writes intercepted (not written): ${intercepted_writes.length}. setup.json / setup_example.json unchanged.`);
    console.log(`Full table: ${path.relative(ROOT, path.join(OUT_DIR, 'results.csv'))}`);
    process.exitCode = results.some((r) => r.status === 'FAIL') ? 1 : 0;
})().catch((e) => { console.log = console.log; console.error(e); process.exit(3); });
