// Single source of truth for pitch (radians).
// A BNO055 is Noah's IMU (connect_to_bno055.js lead) → use its pitch.
// Otherwise, or if its reading goes stale        → use the Pixhawk ATTITUDE pitch.
var get_pitch = function (white_rabbit) {
    if (white_rabbit.imu_data.source === 'bno055' && white_rabbit.imu_data.connected
        && Date.now() - white_rabbit.imu_data.timestamp <= white_rabbit.compass_watch.STALE_MS) {
        return white_rabbit.imu_data.pitch * (Math.PI / 180); // deg → rad to match ATTITUDE.pitch units
    }
    return (white_rabbit.robot_data.ATTITUDE && white_rabbit.robot_data.ATTITUDE.pitch) || 0;
};

module.exports = get_pitch;
