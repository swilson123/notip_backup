var follow_the_yellow_brick_road = function (white_rabbit) {

    var _log = white_rabbit.logs && white_rabbit.logs.follow_the_yelow_bick_road;

    // Detect RC takeover and log it once per transition
    var _rc_active = !!(white_rabbit.flight_data &&
        (white_rabbit.flight_data.manual_intervention ||
            white_rabbit.flight_data.control_type === 'manual'));
    if (_rc_active && !follow_the_yellow_brick_road._last_rc) {
        if (_log) _log.log(white_rabbit, {
            event: 'RC_TAKEOVER',
            lat: white_rabbit.robot_data && white_rabbit.robot_data.robot_latitude,
            lng: white_rabbit.robot_data && white_rabbit.robot_data.robot_longitude,
            heading: white_rabbit.get_heading(white_rabbit),
            seq: white_rabbit.mission.current_mission_seq
        });
    }
    follow_the_yellow_brick_road._last_rc = _rc_active;




    //get the steering degree angle of the carrot, which noah will follow........
    white_rabbit.motor.steering_angle_deg = white_rabbit.carrot(white_rabbit);

    if (white_rabbit.motor.steering_angle_deg) {



        if (!white_rabbit.motor.moving) {
            //reset servos.................
            white_rabbit.servo_send_command(white_rabbit, 11, 1500, true);
            white_rabbit.servo_send_command(white_rabbit, 13, 1500, true);
            white_rabbit.servo_send_command(white_rabbit, 12, 1500, true);
            white_rabbit.servo_send_command(white_rabbit, 14, 1500, true);

            white_rabbit.motor.moving = true;

            white_rabbit.mission.pause_mission = true;
            setTimeout(() => {
                white_rabbit.mission.pause_mission = false;

            }, 1000);

        }



        if (!white_rabbit.mission.pause_mission) {

            //Motor speed -- scaled by sidewalk_vision's edge-detection confidence (0-1), same
            //as the old per-edge-average formula this replaced: low confidence = slow down
            //to allow more time to (re)detect the path.
            var motor_speed_cmd = white_rabbit.realsense.path_detection.confidence * 100;



            // Noah's actual heading vs. the heading the carrot wants him pointed at, side by
            // side so it's directly visible whether one is tracking the other tick to tick.
            // steering_angle_deg is relative (offset from wherever Noah currently faces);
            // carrot_target_hdg converts that to the same absolute 0-360 frame as hdg.
            var _carrot_target_hdg = ((white_rabbit.get_heading(white_rabbit) + white_rabbit.motor.steering_angle_deg) % 360 + 360) % 360;

            // Remembered so the NO EDGES DETECTED fallback below can try to yaw back to
            // where the sidewalk actually was, instead of jumping straight to the (possibly
            // very different, especially mid-curve) GPS bearing to the next waypoint.
            white_rabbit.motor.last_known_carrot_target_hdg = _carrot_target_hdg;
            white_rabbit.motor.last_known_carrot_target_hdg_ts = Date.now();

            if (_log) _log.log(white_rabbit, {
                event: 'steer',
                lat: white_rabbit.robot_data && white_rabbit.robot_data.robot_latitude,
                lng: white_rabbit.robot_data && white_rabbit.robot_data.robot_longitude,
                hdg: white_rabbit.get_heading(white_rabbit),
                x_angle_deg: white_rabbit.realsense.path_detection.x_angle_deg,
                angle: Math.round(white_rabbit.motor.steering_angle_deg * 10) / 10,
                spd: Math.round(motor_speed_cmd),
                seq: white_rabbit.mission.current_mission_seq,
                rc: _rc_active
            });

            //Steering and RPM........................................
            if (Math.abs(white_rabbit.realsense.path_detection.x_angle_deg) > 20) {
                white_rabbit.motor.steering_angle_deg = white_rabbit.carrot(white_rabbit) / 6;
                var steering_and_rpm = white_rabbit.calc_steering_and_rpm(white_rabbit, white_rabbit.motor.steering_angle_deg, motor_speed_cmd);

                // Reported back so the RC edge-capture logger (radio_commands.js) can record what
                // Noah actually commanded during an autonomous (mission_mode) pass, instead of the
                // idle RC stick position.
                white_rabbit.motor.servo_angles_deg = steering_and_rpm.servo_angles_deg;
                white_rabbit.motor.speed_cmd = motor_speed_cmd;

                //Send steer command to Noah..............................
                white_rabbit.servo_send_command(white_rabbit, 11, white_rabbit.angle_to_pwm(steering_and_rpm.servo_angles_deg.front_driver).servo1, true);
                white_rabbit.servo_send_command(white_rabbit, 13, white_rabbit.angle_to_pwm(steering_and_rpm.servo_angles_deg.front_passenger).servo2, true);
                white_rabbit.servo_send_command(white_rabbit, 12, white_rabbit.angle_to_pwm(steering_and_rpm.servo_angles_deg.back_driver).servo2, true);
                white_rabbit.servo_send_command(white_rabbit, 14, white_rabbit.angle_to_pwm(steering_and_rpm.servo_angles_deg.back_passenger).servo1, true);


                //MOTOR SPEED...................................................................
                //motor speed command is based on confidence of path detection.  If confidence is low, the speed is reduced to allow for more time to detect the path.
                white_rabbit.motor.moving = true;
                white_rabbit.move_white_rabbit(white_rabbit, 1, steering_and_rpm.motor_rpm.front_passenger, "follow_the_yellow_brick_road");
                white_rabbit.move_white_rabbit(white_rabbit, 2, steering_and_rpm.motor_rpm.back_passenger, "follow_the_yellow_brick_road");
                white_rabbit.move_white_rabbit(white_rabbit, 3, steering_and_rpm.motor_rpm.front_driver, "follow_the_yellow_brick_road");
                white_rabbit.move_white_rabbit(white_rabbit, 4, steering_and_rpm.motor_rpm.back_driver, "follow_the_yellow_brick_road");
            }
            else {
                white_rabbit.motor.steering_angle_deg = white_rabbit.carrot(white_rabbit) / 3;
                //front 2 wheel steering only.................................................
                white_rabbit.servo_send_command(white_rabbit, 11, white_rabbit.angle_to_pwm(white_rabbit.motor.steering_angle_deg).servo1, true);
                white_rabbit.servo_send_command(white_rabbit, 13, white_rabbit.angle_to_pwm(white_rabbit.motor.steering_angle_deg).servo2, true);
                white_rabbit.servo_send_command(white_rabbit, 12, 1500, false);
                white_rabbit.servo_send_command(white_rabbit, 14, 1500, false);

                //MOTOR SPEED...................................................................
                //motor speed command is based on confidence of path detection.  If confidence is low, the speed is reduced to allow for more time to detect the path.
                white_rabbit.motor.moving = true;
                white_rabbit.move_white_rabbit(white_rabbit, 1, motor_speed_cmd * -1, "follow_the_yellow_brick_road");
                white_rabbit.move_white_rabbit(white_rabbit, 2, motor_speed_cmd * -1, "follow_the_yellow_brick_road");
                white_rabbit.move_white_rabbit(white_rabbit, 3, motor_speed_cmd, "follow_the_yellow_brick_road");
                white_rabbit.move_white_rabbit(white_rabbit, 4, motor_speed_cmd, "follow_the_yellow_brick_road");
            }
        }
    } else if (white_rabbit.motor.moving) {
        if (_log) _log.log(white_rabbit, {
            event: 'steering_angle_deg lost',
            lat: white_rabbit.robot_data && white_rabbit.robot_data.robot_latitude,
            lng: white_rabbit.robot_data && white_rabbit.robot_data.robot_longitude,
            hdg: white_rabbit.get_heading(white_rabbit),
            seq: white_rabbit.mission.current_mission_seq,
            rc: _rc_active
        });

        //stop the motors.............
        white_rabbit.motor.moving = false;
        white_rabbit.move_white_rabbit(white_rabbit, 1, 0, "follow_the_yellow_brick_road");
        white_rabbit.move_white_rabbit(white_rabbit, 2, 0, "follow_the_yellow_brick_road");
        white_rabbit.move_white_rabbit(white_rabbit, 3, 0, "follow_the_yellow_brick_road");
        white_rabbit.move_white_rabbit(white_rabbit, 4, 0, "follow_the_yellow_brick_road");

        white_rabbit.mission.pause_mission = true;
        setTimeout(() => {
            white_rabbit.mission.pause_mission = false;

        }, 1000);
    }


    //NO steering_angle_deg.........................................................
    if (!white_rabbit.motor.moving) {

        if (!white_rabbit.mission.pause_mission) {

            // Yaw Noah towards the next waypoint to scan for edges again.
            var _wp = null;

            for (var i = 0; i < white_rabbit.mission.waypoints.length; i++) {
                if (white_rabbit.mission.waypoints[i].seq === white_rabbit.mission.current_mission_seq &&
                    white_rabbit.mission.waypoints[i].lat &&
                    white_rabbit.mission.waypoints[i].lng) {
                    _wp = white_rabbit.mission.waypoints[i];
                    break;
                }
            }

            if (_wp && white_rabbit.robot_data.robot_latitude && white_rabbit.robot_data.robot_longitude
                && typeof white_rabbit.get_heading(white_rabbit) === 'number') {
                var _bearing = white_rabbit.get_bearing(white_rabbit.robot_data.robot_latitude, white_rabbit.robot_data.robot_longitude, _wp.lat, _wp.lng);
                var _yaw_error = ((_bearing - white_rabbit.get_heading(white_rabbit) + 540) % 360) - 180;
                if (Math.abs(_yaw_error) > 5) {
                    white_rabbit.yaw_white_rabbit(white_rabbit, _yaw_error, 20);
                }
            }
        }
    }


    //Waypoint Reached.........................................................
    if (white_rabbit.mission.current_mission_seq && white_rabbit.mission.waypoints.length > 0) {
        var _current_wp = white_rabbit.mission.waypoints.find(wp => wp.seq === white_rabbit.mission.current_mission_seq);
        if (white_rabbit.mission.package_delivered) {

            if (_current_wp && _current_wp.lat && _current_wp.lng) {

                if (white_rabbit.robot_data.robot_latitude && white_rabbit.robot_data.robot_longitude) {
                    var _distance_to_wp = white_rabbit.gps_distance(white_rabbit.robot_data.robot_latitude, white_rabbit.robot_data.robot_longitude, _current_wp.lat, _current_wp.lng) * 1000;
                    if (_distance_to_wp < 2.0) { // 2 meter threshold for waypoint reached
                        // Return trip: the waypoint that opened the gate outbound closes it
                        // here, so GPS waypoint nav takes over at the end of the sidewalk.
                        // Without this, the edges vanish as the sidewalk ends, confidence (and
                        // so speed) falls to 0, and Noah parks just short of the backstop below.
                        // The gate waypoint is NOT passed here: GPS nav drives the last 2 m to it
                        // at arrival_radius_waypoint_m — the same precision that opened the gate
                        // outbound — then steps past it. Skipping it here cut the corner ~1-2 m short.
                        if (white_rabbit.is_sidewalk_gate_waypoint(white_rabbit, white_rabbit.mission.current_mission_seq)) {
                            white_rabbit.mission.sidewalk_follow_active = false;
                            white_rabbit.logs.run_mission.log(white_rabbit, 'sidewalk gate: within 2 m of gate waypoint '
                                + white_rabbit.mission.current_mission_seq + ' on return — sidewalk following OFF, GPS nav finishes it');
                            if (white_rabbit.voice) white_rabbit.voice.say_event('sidewalk_off');
                        }
                        else {
                            white_rabbit.mission.current_mission_seq--;
                        }
                    }
                }
            }

        } else {

            if (_current_wp && _current_wp.lat && _current_wp.lng) {

                if (white_rabbit.robot_data.robot_latitude && white_rabbit.robot_data.robot_longitude) {
                    var _distance_to_wp = white_rabbit.gps_distance(white_rabbit.robot_data.robot_latitude, white_rabbit.robot_data.robot_longitude, _current_wp.lat, _current_wp.lng) * 1000;
                    if (_distance_to_wp < 2.0) { // 2 meter threshold for waypoint reached
                        white_rabbit.mission.current_mission_seq++;
                    }
                }
            }
        }
    }


    //Return trip, approaching the sidewalk gate.............................................
    //The sidewalk ends at the gate, so the edges vanish and confidence falls to 0 -- and since
    //speed = confidence * 100, Noah parks short of the gate waypoint. If confidence holds at ~0
    //for sidewalk_gate_low_conf_timeout_ms while Noah is within sidewalk_gate_low_conf_radius_m
    //of the gate waypoint he's heading for, close the gate and let GPS waypoint nav finish it.
    var _gate_wp = white_rabbit.mission.package_delivered && white_rabbit.mission.sidewalk_follow_active
        && white_rabbit.is_sidewalk_gate_waypoint(white_rabbit, white_rabbit.mission.current_mission_seq)
        ? white_rabbit.mission.waypoints.find(wp => wp.seq === white_rabbit.mission.current_mission_seq)
        : null;
    if (_gate_wp && white_rabbit.robot_data.robot_latitude && white_rabbit.robot_data.robot_longitude
        && white_rabbit.gps_distance(white_rabbit.robot_data.robot_latitude, white_rabbit.robot_data.robot_longitude, _gate_wp.lat, _gate_wp.lng) * 1000 <= white_rabbit.nav_tuning.sidewalk_gate_low_conf_radius_m
        && white_rabbit.realsense.path_detection.confidence < 0.05) {

        if (!white_rabbit.mission.sidewalk_gate_low_conf_since) {
            white_rabbit.mission.sidewalk_gate_low_conf_since = Date.now();
        }
        else if (Date.now() - white_rabbit.mission.sidewalk_gate_low_conf_since >= white_rabbit.nav_tuning.sidewalk_gate_low_conf_timeout_ms) {
            white_rabbit.mission.sidewalk_follow_active = false;
            white_rabbit.mission.sidewalk_gate_low_conf_since = null;
            white_rabbit.logs.run_mission.log(white_rabbit, 'sidewalk gate: confidence 0 for '
                + white_rabbit.nav_tuning.sidewalk_gate_low_conf_timeout_ms + 'ms approaching gate waypoint '
                + white_rabbit.mission.current_mission_seq + ' on return — sidewalk following OFF, GPS nav takes over');
            if (white_rabbit.voice) white_rabbit.voice.say_event('sidewalk_off');
        }
    }
    else {
        white_rabbit.mission.sidewalk_gate_low_conf_since = null;
    }


    //record sidewalk start lat/lng if not already set, so we can return to it after sidewalk-following is done
    if (!white_rabbit.mission.sidewalk_start_lat || !white_rabbit.mission.sidewalk_start_lng) {
        white_rabbit.mission.sidewalk_start_lat = white_rabbit.robot_data.robot_latitude;
        white_rabbit.mission.sidewalk_start_lng = white_rabbit.robot_data.robot_longitude;
    }
    else if (white_rabbit.mission.package_delivered) {

        //turn off follow the yellow brick road if we are back at the sidewalk start lat/lng
        if (white_rabbit.robot_data.robot_latitude && white_rabbit.robot_data.robot_longitude) {
            var _distance_to_wp = white_rabbit.gps_distance(white_rabbit.robot_data.robot_latitude, white_rabbit.robot_data.robot_longitude, white_rabbit.mission.sidewalk_start_lat, white_rabbit.mission.sidewalk_start_lng) * 1000;
            if (_distance_to_wp < 2.0) { // 2 meter threshold for waypoint reached
                white_rabbit.mission.sidewalk_follow_active = false;
                if (white_rabbit.voice) white_rabbit.voice.say_event('sidewalk_off');
            }
        }
    }



};
module.exports = follow_the_yellow_brick_road;