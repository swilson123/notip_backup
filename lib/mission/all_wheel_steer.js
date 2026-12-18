//turn all wheels in the same direction to turn the vehicle towards the next waypoint. This is a simple implementation of all wheel steering, which can be improved upon in the future.
//
// All four wheels point the same way, so Noah slides diagonally toward the
// waypoint while his nose keeps pointing where it already points — no yaw.
//
// Steering angle = white_rabbit.robot_data.yaw_to_waypoint (set every tick in
// run_mission: signed, positive = waypoint is clockwise / right), clamped to
// +/- ALL_WHEEL_STEER_MAX_DEG. Same sign convention the 2-wheel steering uses.
//
// Servo mapping: the front pair matches calc_steering_and_rpm's front wheels
// (11 = servo1, 13 = servo2). The back pair is the OPPOSITE of the Ackermann
// back mapping (12 = servo2, 14 = servo1 of the SAME angle, not the negated
// one), which turns the back wheels in phase with the front instead of
// counter-phase. Wheels are parallel, so all four motors run the same speed —
// passenger side negated, same as straight driving.
//
// One-shot per tick, same contract as yaw_white_rabbit / crab_white_rabbit:
// the caller re-issues it every tick and owns the closed loop.
var ALL_WHEEL_STEER_MAX_DEG = 45;

var all_wheel_steer = function (white_rabbit, motor_speed_cmd) {

	// On white_rabbit so compass_calibration can take the wheel angle off the GPS bearing.
	white_rabbit.motor.all_wheel_steer_deg = Math.max(-ALL_WHEEL_STEER_MAX_DEG, Math.min(ALL_WHEEL_STEER_MAX_DEG, white_rabbit.robot_data.yaw_to_waypoint));

	white_rabbit.servo_send_command(white_rabbit, 11, white_rabbit.angle_to_pwm(white_rabbit.motor.all_wheel_steer_deg).servo1, true);
	white_rabbit.servo_send_command(white_rabbit, 13, white_rabbit.angle_to_pwm(white_rabbit.motor.all_wheel_steer_deg).servo2, true);
	white_rabbit.servo_send_command(white_rabbit, 12, white_rabbit.angle_to_pwm(white_rabbit.motor.all_wheel_steer_deg).servo2, true);
	white_rabbit.servo_send_command(white_rabbit, 14, white_rabbit.angle_to_pwm(white_rabbit.motor.all_wheel_steer_deg).servo1, true);

	white_rabbit.move_white_rabbit(white_rabbit, 1, motor_speed_cmd * -1, "all_wheel_steer");
	white_rabbit.move_white_rabbit(white_rabbit, 2, motor_speed_cmd * -1, "all_wheel_steer");
	white_rabbit.move_white_rabbit(white_rabbit, 3, motor_speed_cmd, "all_wheel_steer");
	white_rabbit.move_white_rabbit(white_rabbit, 4, motor_speed_cmd, "all_wheel_steer");
};


module.exports = all_wheel_steer;
