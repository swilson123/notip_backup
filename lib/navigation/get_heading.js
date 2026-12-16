// Single source of truth for heading — the car-synced compass (offset already baked in
// by the compass driver). The Pixhawk compass is NEVER used: it sits in Noah's own
// magnetic field and reads ~90° off. Every module that needs a heading calls this.
var get_heading = function (white_rabbit) {
    return (white_rabbit.imu_data && white_rabbit.imu_data.heading) || 0;
};

module.exports = get_heading;
