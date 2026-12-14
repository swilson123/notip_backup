var send_imu_to_pixhawk = function (white_rabbit) {
    // ArduPilot fuses this as the EKF yaw (ExternalNav) instead of the Here4 compass:
    //   VISO_TYPE = 1 (MAVLink), EK3_SRC1_YAW = 6 (ExternalNav), COMPASS_USE/USE2/USE3 = 0
    // jspack._PackSeries reads values as a flat array, so the q float[4] must be
    // spread rather than passed as a nested array.
    // jspack 'Q' (uint64) takes [low32, high32] — a plain number packs as 0, which froze
    // time_usec at 0 and left ArduPilot's jitter correction stamping every heading stale.
    white_rabbit.mavlink.messages.att_pos_mocap.prototype.pack = function(mav) {
        return white_rabbit.mavlink.message.prototype.pack.call(this, mav, this.crc_extra,
            jspack.Pack(this.format, [[this.time_usec % 0x100000000, Math.floor(this.time_usec / 0x100000000)], this.q[0], this.q[1], this.q[2], this.q[3], this.x, this.y, this.z, ...new Array(21).fill(0)])
        );
    };

    clearInterval(white_rabbit.imu_send_to_pixhawk_interval);
    white_rabbit.imu_send_to_pixhawk_interval = setInterval(() => {
        if (!white_rabbit.imu_data || !white_rabbit.imu_data.connected) return;

        // Yaw is white_rabbit.get_heading() — the one heading Noah navigates by (offset already in).
        // ZYX Euler → quaternion; ArduPilot takes only the yaw when EK3_SRC1_YAW = 6.
        const cr = Math.cos(white_rabbit.get_roll(white_rabbit) / 2),  sr = Math.sin(white_rabbit.get_roll(white_rabbit) / 2);
        const cp = Math.cos(white_rabbit.get_pitch(white_rabbit) / 2), sp = Math.sin(white_rabbit.get_pitch(white_rabbit) / 2);
        const cy = Math.cos(white_rabbit.get_heading(white_rabbit) * Math.PI / 360), sy = Math.sin(white_rabbit.get_heading(white_rabbit) * Math.PI / 360);
        const q = {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        };

        const msg = new white_rabbit.mavlink.messages.att_pos_mocap(
            Date.now() * 1000,
            [q.w, q.x, q.y, q.z],
            0, 0, 0
        );

        white_rabbit.send_pixhawk_command(white_rabbit, 'att_pos_mocap', msg);
    }, 100);
};

module.exports = send_imu_to_pixhawk;
