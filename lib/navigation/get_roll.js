// Single source of truth for roll (radians).
// A BNO055 is Noah's IMU (connect_to_bno055.js lead) → use its roll.
// Otherwise, or if its reading goes stale        → use the Pixhawk ATTITUDE roll.
var get_roll = function (white_rabbit) {
    if (white_rabbit.imu_data.source === 'bno055' && white_rabbit.imu_data.connected
        && Date.now() - white_rabbit.imu_data.timestamp <= white_rabbit.compass_watch.STALE_MS) {
        return white_rabbit.imu_data.roll * (Math.PI / 180); // deg → rad to match ATTITUDE.roll units
    }
    return (white_rabbit.robot_data.ATTITUDE && white_rabbit.robot_data.ATTITUDE.roll) || 0;
};

module.exports = get_roll;
