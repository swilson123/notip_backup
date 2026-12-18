// Gap between consecutive DO_SET_SERVO messages to the Pixhawk. Callers fire all four
// steering servos in the same instant (yaw_white_rabbit, all_wheel_steer, ...), so without
// this the four COMMAND_LONGs hit the wire back to back and one servo would sometimes miss
// its update — servo 14 once, servo 13 stuck at yaw's 1750 under all_wheel_steer.
var SERVO_SEND_GAP_MS = 20;

// Queue one DO_SET_SERVO onto white_rabbit.servo_send_queue. Resolves once it is sent and
// the gap has passed, so every servo send in the program is serialized and spaced.
var send_set_servo = function (white_rabbit, servo_id, pwm) {

    white_rabbit.servo_send_queue = white_rabbit.servo_send_queue.then(async function () {

        const data = {
            param1: servo_id,         // Servo number (e.g., 10 = SERVO10)
            param2: pwm, // 1000 = unlocked, 2000 = locked
            param3: 0,
            param4: 0,
            param5: 0,
            param6: 0,
            param7: 0
        };

        // Build MAVLink message
        const mav_response = white_rabbit.mavlink_messages.MAV_CMD_DO_SET_SERVO(white_rabbit, data);
        // console.log("Sending servo command:", mav_response);
        // Send to Pixhawk
        white_rabbit.send_pixhawk_command(white_rabbit, mav_response[0], mav_response[1], null);

        await new Promise(resolve => setTimeout(resolve, SERVO_SEND_GAP_MS));

    }).catch(function (e) {
        console.log("servo_send_command: send error", e);
    });

    return white_rabbit.servo_send_queue;
};

var servo_send_command = async function (white_rabbit, servo_id, pwm_value, step_delay_on) {

    if (servo_id) {


        var servo_found = false;

        for (const servo of Object.values(white_rabbit.servos)) {
            if (servo.servo_id == servo_id) {
                servo.commanded_pwm = pwm_value;
                servo_found = servo;
                break;
            }
        }


        if (servo_found) {

            if (step_delay_on) {

                // One ramp per servo, chasing the LATEST commanded_pwm. Callers re-issue every
                // 250 ms tick and a ramp lasts longer than that; when each call ran its own ramp,
                // 3–4 ran at once per servo, each stepping toward its own stale target, and the
                // last to write won — servo 14 (sent last, swung hardest by yaw's 1750) sometimes
                // ended at an old angle under all_wheel_steer. Now a new call only moves the target.
                if (servo_found.ramping) return;
                servo_found.ramping = true;

                if (!Number.isFinite(Number(servo_found.set_pwm))) {
                    servo_found.set_pwm = Number(servo_found.commanded_pwm);
                }

                try {
                    while (true) {
                        const target_pwm = Number(servo_found.commanded_pwm);
                        let current_pwm = Number(servo_found.set_pwm);
                        // An immediate (step_delay_on false) command already put it there.
                        if (current_pwm === target_pwm) break;

                        current_pwm += target_pwm > current_pwm
                            ? Math.min(25, target_pwm - current_pwm)
                            : -Math.min(25, current_pwm - target_pwm);

                        servo_found.set_pwm = current_pwm;

                        await send_set_servo(white_rabbit, servo_id, current_pwm);

                        // Wait 100ms before next step
                        await new Promise(resolve => setTimeout(resolve, 100));
                    }
                } finally {
                    servo_found.ramping = false;
                }

            } else {

                servo_found.set_pwm = servo_found.commanded_pwm;
                send_set_servo(white_rabbit, servo_id, servo_found.commanded_pwm);
            }
        }
        else {
            console.log("Servo ID " + servo_id + " not found in white_rabbit.servos");
        }




    }
    else {
        console.log("servo_id is required to send a servo command.");
    }

};


module.exports = servo_send_command;
