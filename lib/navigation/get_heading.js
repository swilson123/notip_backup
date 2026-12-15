// Single source of truth for heading — the car-synced compass (offset already baked in
// by the compass driver). The Pixhawk compass is NEVER used: it sits in Noah's own
// magnetic field and reads ~90° off. Every module that needs a heading calls this.
//
// EXPERIMENTAL: with imu.relative_heading.use_for_navigation, the relative heading (car anchor +
// rotation the IMUs felt — lib/imu/relative_heading.js) steers instead, whenever it is healthy.
// The moment it is not, this falls straight back to the existing heading below.
var get_heading = function (white_rabbit) {
    if (white_rabbit.imu && white_rabbit.imu.relative_heading && white_rabbit.imu.relative_heading.use_for_navigation
        && white_rabbit.relative_heading.usable(white_rabbit)) {
        return white_rabbit.relative_heading_data.heading;
    }
    return (white_rabbit.imu_data && white_rabbit.imu_data.heading) || 0;
};

module.exports = get_heading;
