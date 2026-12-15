/*
#========================================================================================================================================== #
..................................................................Global Variables.........................................................
#========================================================================================================================================== #
*/

var notip_init = function (config) {
    //NTRIP login lives outside setup.json so the password never gets committed (ntrip_credentials.json is in .gitignore)
    var ntrip_credentials = {};
    try {
        ntrip_credentials = JSON.parse(require('fs').readFileSync('./ntrip_credentials.json'));
    } catch (err) {
        console.log('No ntrip_credentials.json - NTRIP on Noah will not connect');
    }

    const white_rabbit = {
        motor: {
            motor_type: config.motor_type,
            motor_steering: config.motor_steering,
            throttle_percentage: config.throttle_percentage ? config.throttle_percentage / 100 : .25,
            motor_speed_cmd: 0,
            last_motor_speed_cmd: 0,
            current_steering_type: "two_wheels",
            steering_angle_deg: 0,
            moving: false,
        },
        nav_tuning: {
            two_wheel_steering_gain: config.nav_tuning && typeof config.nav_tuning.two_wheel_steering_gain === 'number' ? config.nav_tuning.two_wheel_steering_gain : 0.3,
            two_wheel_steering_deadband_deg: config.nav_tuning && typeof config.nav_tuning.two_wheel_steering_deadband_deg === 'number' ? config.nav_tuning.two_wheel_steering_deadband_deg : 3,
            two_wheel_max_steering_deg: config.nav_tuning && typeof config.nav_tuning.two_wheel_max_steering_deg === 'number' ? config.nav_tuning.two_wheel_max_steering_deg : 8,
            two_wheel_max_steering_delta_deg: config.nav_tuning && typeof config.nav_tuning.two_wheel_max_steering_delta_deg === 'number' ? config.nav_tuning.two_wheel_max_steering_delta_deg : 2,
            two_wheel_slowdown_yaw_low_deg: config.nav_tuning && typeof config.nav_tuning.two_wheel_slowdown_yaw_low_deg === 'number' ? config.nav_tuning.two_wheel_slowdown_yaw_low_deg : 6,
            two_wheel_slowdown_yaw_medium_deg: config.nav_tuning && typeof config.nav_tuning.two_wheel_slowdown_yaw_medium_deg === 'number' ? config.nav_tuning.two_wheel_slowdown_yaw_medium_deg : 10,
            two_wheel_slowdown_yaw_high_deg: config.nav_tuning && typeof config.nav_tuning.two_wheel_slowdown_yaw_high_deg === 'number' ? config.nav_tuning.two_wheel_slowdown_yaw_high_deg : 15,
            two_wheel_speed_limit_low: config.nav_tuning && typeof config.nav_tuning.two_wheel_speed_limit_low === 'number' ? config.nav_tuning.two_wheel_speed_limit_low : 130,
            two_wheel_speed_limit_medium: config.nav_tuning && typeof config.nav_tuning.two_wheel_speed_limit_medium === 'number' ? config.nav_tuning.two_wheel_speed_limit_medium : 95,
            two_wheel_speed_limit_high: config.nav_tuning && typeof config.nav_tuning.two_wheel_speed_limit_high === 'number' ? config.nav_tuning.two_wheel_speed_limit_high : 70,
            mission_yaw_start_deg: config.nav_tuning && typeof config.nav_tuning.mission_yaw_start_deg === 'number' ? config.nav_tuning.mission_yaw_start_deg : 20,
            mission_yaw_stop_deg: config.nav_tuning && typeof config.nav_tuning.mission_yaw_stop_deg === 'number' ? config.nav_tuning.mission_yaw_stop_deg : 6,
            mission_yaw_stable_cycles: config.nav_tuning && typeof config.nav_tuning.mission_yaw_stable_cycles === 'number' ? config.nav_tuning.mission_yaw_stable_cycles : 3,
            mission_yaw_gain: config.nav_tuning && typeof config.nav_tuning.mission_yaw_gain === 'number' ? config.nav_tuning.mission_yaw_gain : 1.1,
            mission_yaw_min_speed: config.nav_tuning && typeof config.nav_tuning.mission_yaw_min_speed === 'number' ? config.nav_tuning.mission_yaw_min_speed : 18,
            mission_yaw_max_speed: config.nav_tuning && typeof config.nav_tuning.mission_yaw_max_speed === 'number' ? config.nav_tuning.mission_yaw_max_speed : 40,
            mission_yaw_brake_window_deg: config.nav_tuning && typeof config.nav_tuning.mission_yaw_brake_window_deg === 'number' ? config.nav_tuning.mission_yaw_brake_window_deg : 15,
            rs_block_persistence_ticks: config.nav_tuning && typeof config.nav_tuning.rs_block_persistence_ticks === 'number' ? config.nav_tuning.rs_block_persistence_ticks : 3,
            delivery_timeout_ms: config.nav_tuning && typeof config.nav_tuning.delivery_timeout_ms === 'number' ? config.nav_tuning.delivery_timeout_ms : 45000,
            // Max time Noah holds at the drop-off waiting for the arm to come up before re-anchoring the compass.
            delivery_arm_wait_ms: config.nav_tuning && typeof config.nav_tuning.delivery_arm_wait_ms === 'number' ? config.nav_tuning.delivery_arm_wait_ms : 30000,
            // After the arm is up, let the HWT905 settle this long before re-anchoring.
            delivery_compass_settle_ms: config.nav_tuning && typeof config.nav_tuning.delivery_compass_settle_ms === 'number' ? config.nav_tuning.delivery_compass_settle_ms : 5000,
            breadcrumb_sample_distance_m: config.nav_tuning && typeof config.nav_tuning.breadcrumb_sample_distance_m === 'number' ? config.nav_tuning.breadcrumb_sample_distance_m : 0.5,
            breadcrumb_sample_hz: config.nav_tuning && typeof config.nav_tuning.breadcrumb_sample_hz === 'number' ? config.nav_tuning.breadcrumb_sample_hz : 1.0,
            roll_through_enabled: !(config.nav_tuning && config.nav_tuning.roll_through_enabled === false),
            roll_through_turn_radius_m: config.nav_tuning && typeof config.nav_tuning.roll_through_turn_radius_m === 'number' ? config.nav_tuning.roll_through_turn_radius_m : 0.9,
            roll_through_min_entry_m: config.nav_tuning && typeof config.nav_tuning.roll_through_min_entry_m === 'number' ? config.nav_tuning.roll_through_min_entry_m : 0.4,
            roll_through_max_entry_m: config.nav_tuning && typeof config.nav_tuning.roll_through_max_entry_m === 'number' ? config.nav_tuning.roll_through_max_entry_m : 2.0,
            roll_through_min_turn_deg: config.nav_tuning && typeof config.nav_tuning.roll_through_min_turn_deg === 'number' ? config.nav_tuning.roll_through_min_turn_deg : 20,
            arrival_radius_dock_m: config.nav_tuning && typeof config.nav_tuning.arrival_radius_dock_m === 'number' ? config.nav_tuning.arrival_radius_dock_m : 0.1,
            arrival_radius_delivery_m: config.nav_tuning && typeof config.nav_tuning.arrival_radius_delivery_m === 'number' ? config.nav_tuning.arrival_radius_delivery_m : 0.1,
            arrival_radius_waypoint_m: config.nav_tuning && typeof config.nav_tuning.arrival_radius_waypoint_m === 'number' ? config.nav_tuning.arrival_radius_waypoint_m : 0.5,
            overshoot_capture_m: config.nav_tuning && typeof config.nav_tuning.overshoot_capture_m === 'number' ? config.nav_tuning.overshoot_capture_m : 1.0,
            // Distance (m) the GPS antenna sits ahead of Noah's center. pixhawk_message_handler
            // shifts every fix back by this much so robot_latitude/longitude are always the center.
            gps_forward_offset_m: config.nav_tuning && typeof config.nav_tuning.gps_forward_offset_m === 'number' ? config.nav_tuning.gps_forward_offset_m : 0.3556,
            // Bypasses the gate-waypoint requirement in follow_sidewalk_enabled() so sidewalk
            // steering is on from the start of the mission — useful for testing without needing
            // to reach a gate waypoint first. Defaults false so old setups behave exactly as before.
            sidewalk_gate_always_open: !!(config.nav_tuning && config.nav_tuning.sidewalk_gate_always_open === true),
            // Two waypoints within this distance (m) of each other form the sidewalk gate.
            sidewalk_gate_pair_distance_m: config.nav_tuning && typeof config.nav_tuning.sidewalk_gate_pair_distance_m === 'number' ? config.nav_tuning.sidewalk_gate_pair_distance_m : 1.0,
            // Return trip: when Noah is within sidewalk_gate_low_conf_radius_m of the gate waypoint
            // and sidewalk confidence holds at ~0 for sidewalk_gate_low_conf_timeout_ms, the gate
            // closes and GPS waypoint nav takes over (the sidewalk ends at the gate, so the edges vanish).
            sidewalk_gate_low_conf_radius_m: config.nav_tuning && typeof config.nav_tuning.sidewalk_gate_low_conf_radius_m === 'number' ? config.nav_tuning.sidewalk_gate_low_conf_radius_m : 5.0,
            sidewalk_gate_low_conf_timeout_ms: config.nav_tuning && typeof config.nav_tuning.sidewalk_gate_low_conf_timeout_ms === 'number' ? config.nav_tuning.sidewalk_gate_low_conf_timeout_ms : 3000,
            // System-wide steering bias correction (degrees), applied once in angle_to_pwm
            // to every steering angle before it's mapped to servo PWM -- sidewalk-following,
            // docking/undocking, manual RC, and voice nudges all funnel through angle_to_pwm,
            // so a single mechanical pull (e.g. Noah hugging the left side of the sidewalk AND
            // the dock ramps) is corrected in one place instead of duplicated per caller.
            steering_trim_deg: config.nav_tuning && typeof config.nav_tuning.steering_trim_deg === 'number' ? config.nav_tuning.steering_trim_deg : 0,
            // Width (PWM us) of the dead zone around chan4_raw's 1500 center that radio_commands.js
            // requires before treating the stick as an intentional yaw (spin-in-place) command.
            // chan3 (throttle) and chan4 (yaw) sit on the same physical gimbal, so pushing straight
            // forward/back on throttle can bleed enough into chan4 to cross a narrow band and fire
            // yaw_white_rabbit when the operator only meant to move forward/reverse. Wider than the
            // old hardcoded +/-50 to absorb that cross-axis drift before it's read as real yaw intent.
            rc_yaw_deadband_pwm: config.nav_tuning && typeof config.nav_tuning.rc_yaw_deadband_pwm === 'number' ? config.nav_tuning.rc_yaw_deadband_pwm : 150,
            // Dock policy: when true, Noah never auto-docks on the return. After GPS +
            // heading alignment brings the IRLock beacon into view he parks in
            // await_dock_command and waits for an explicit trigger — the RC dock command
            // OR the hook limit switch — before running follow_the_light. run_mission
            // seeds the mutable white_rabbit.dock.manual_dock_required from this policy
            // when the dock-return begins (reset_white_rabbit clears the runtime flag, so
            // the lasting policy lives here on nav_tuning). Defaults false = auto-dock,
            // preserving the old behavior when the key is absent.
            manual_dock_required: !!(config.nav_tuning && config.nav_tuning.manual_dock_required === true)
        },
        imu: {
            // When true, get_heading/get_pitch/get_roll use the IMU; when false they use the Pixhawk.
            enable_imu: !!(config.imu && config.imu.enable_imu === true),
            // Which compass driver to use:
            //   "witmotion"        → connect_to_witmotion.js (WitMotion HWT906, I2C bus 1 SDA/SCL)
            //   "witmotion_hwt905" → connect_to_witmotion_hwt905.js (WitMotion HWT905-TTL, UART TX/RX)
            //   "bno055"           → connect_to_imu.js (original Bosch BNO055, I2C — rollback path)
            // Defaults to "bno055" when the key is absent, so old setups behave exactly as before.
            compass_type: (config.imu && (config.imu.compass_type === 'witmotion' || config.imu.compass_type === 'witmotion_hwt905'))
                ? config.imu.compass_type
                : 'bno055',
            compass_offset_deg: config.imu && typeof config.imu.compass_offset_deg === 'number' ? config.imu.compass_offset_deg : 0,
            // Degrees added to white_rabbit.car.heading to get Noah's heading on undock (Noah sits ~90° off the car's nose).
            car_compass_offset: config.imu && typeof config.imu.car_compass_offset === 'number' ? config.imu.car_compass_offset : 0,
            auto_calibrate: !(config.imu && config.imu.auto_calibrate === false),
            // HWT906 orientation knobs (X=fwd/back, Y=left/right mount). Only used when compass_type==="witmotion".
            witmotion: {
                i2c_address: config.imu && config.imu.witmotion && typeof config.imu.witmotion.i2c_address === 'number' ? config.imu.witmotion.i2c_address : 0x50,
                heading_invert: !(config.imu && config.imu.witmotion && config.imu.witmotion.heading_invert === false), // default true: CCW yaw → CW compass
                swap_roll_pitch: !!(config.imu && config.imu.witmotion && config.imu.witmotion.swap_roll_pitch === true),
                invert_roll: !!(config.imu && config.imu.witmotion && config.imu.witmotion.invert_roll === true),
                invert_pitch: !!(config.imu && config.imu.witmotion && config.imu.witmotion.invert_pitch === true)
            },
            // HWT905-TTL orientation + serial knobs. Only used when compass_type==="witmotion_hwt905".
            witmotion_hwt905: {
                port_path: config.witmotion_hwt905_comName,
                baud_rate: config.imu && config.imu.witmotion_hwt905 && typeof config.imu.witmotion_hwt905.baud_rate === 'number' ? config.imu.witmotion_hwt905.baud_rate : 9600,
                heading_invert: !(config.imu && config.imu.witmotion_hwt905 && config.imu.witmotion_hwt905.heading_invert === false), // default true: CCW yaw → CW compass
                swap_roll_pitch: !!(config.imu && config.imu.witmotion_hwt905 && config.imu.witmotion_hwt905.swap_roll_pitch === true),
                invert_roll: !!(config.imu && config.imu.witmotion_hwt905 && config.imu.witmotion_hwt905.invert_roll === true),
                invert_pitch: !!(config.imu && config.imu.witmotion_hwt905 && config.imu.witmotion_hwt905.invert_pitch === true),
                // Z-axis (yaw) algorithm re-asserted on every connect — see assert_algorithm() in
                // connect_to_witmotion_hwt905.js. "9-axis" (default) is magnetometer-fused and absolute
                // across power cycles; "6-axis" is gyro-only and resets to 0 every boot (WitMotion's own
                // documented tradeoff for dodging magnetic interference near the motors).
                algorithm: (config.imu && config.imu.witmotion_hwt905 && config.imu.witmotion_hwt905.algorithm === '6-axis') ? '6-axis' : '9-axis',
                enforce_algorithm_on_connect: !(config.imu && config.imu.witmotion_hwt905 && config.imu.witmotion_hwt905.enforce_algorithm_on_connect === false),
                serial: null
            },
            // EXPERIMENTAL relative heading — see lib/imu/relative_heading.js. Absent block = off.
            relative_heading: {
                // Compute and log next to the existing heading.
                enabled: !!(config.imu && config.imu.relative_heading && config.imu.relative_heading.enabled === true),
                // Steer by it. Keep false until Noah has been physically tested.
                use_for_navigation: !!(config.imu && config.imu.relative_heading && config.imu.relative_heading.use_for_navigation === true),
                use_hwt905_gyro: !(config.imu && config.imu.relative_heading && config.imu.relative_heading.use_hwt905_gyro === false),
                hwt905_bias_learning: !(config.imu && config.imu.relative_heading && config.imu.relative_heading.hwt905_bias_learning === false),
                stale_ms: config.imu && config.imu.relative_heading && typeof config.imu.relative_heading.stale_ms === 'number' ? config.imu.relative_heading.stale_ms : 500,
                // Three sources: one this far from the median is set aside. Two: logged as disagreeing.
                disagree_deg: config.imu && config.imu.relative_heading && typeof config.imu.relative_heading.disagree_deg === 'number' ? config.imu.relative_heading.disagree_deg : 10,
                // A step bigger than this + 1.5·|ω|·dt is a reference jump, not a turn.
                discontinuity_deg: config.imu && config.imu.relative_heading && typeof config.imu.relative_heading.discontinuity_deg === 'number' ? config.imu.relative_heading.discontinuity_deg : 5,
                init_wait_ms: config.imu && config.imu.relative_heading && typeof config.imu.relative_heading.init_wait_ms === 'number' ? config.imu.relative_heading.init_wait_ms : 3000,
                undock_anchor_max_age_ms: config.imu && config.imu.relative_heading && typeof config.imu.relative_heading.undock_anchor_max_age_ms === 'number' ? config.imu.relative_heading.undock_anchor_max_age_ms : 120000,
                stationary_rate_dps: config.imu && config.imu.relative_heading && typeof config.imu.relative_heading.stationary_rate_dps === 'number' ? config.imu.relative_heading.stationary_rate_dps : 2,
                weights: {
                    hwt905: config.imu && config.imu.relative_heading && config.imu.relative_heading.weights && typeof config.imu.relative_heading.weights.hwt905 === 'number' ? config.imu.relative_heading.weights.hwt905 : 0.5,
                    bno055: config.imu && config.imu.relative_heading && config.imu.relative_heading.weights && typeof config.imu.relative_heading.weights.bno055 === 'number' ? config.imu.relative_heading.weights.bno055 : 1.0
                },
                // +1 = the source's angle already grows clockwise; -1 flips a source mounted the other way.
                signs: (config.imu && config.imu.relative_heading && config.imu.relative_heading.signs) || {}
            }
        },
        zling: {
            comName1: config.motor_driver1_comName,
            comName1_connected: false,
            comName2: config.motor_driver2_comName,
            comName2_connected: false,
            baudrate: 115200,
            slave1_Id: 1,
            slave2_Id: 1,
            REG_CONTROL_WORD: 0x200E,
            REG_OP_MODE: 0x200D,
            REG_L_TARGET_RPM: 0x2088,
            REG_R_TARGET_RPM: 0x2089,
            // Cumulative encoder position, signed 32-bit across two 16-bit
            // registers (HI then LO). Use these for accurate odometry —
            // RPM-integration drifts with sample timing jitter.
            REG_L_POS_HI: 0x20A7,
            REG_L_POS_LO: 0x20A8,
            REG_R_POS_HI: 0x20A9,
            REG_R_POS_LO: 0x20AA,
            REG_L_FEEDBACK: 0x20AB,
            REG_R_FEEDBACK: 0x20AC,
        },
        gps: null,
        pixhawk_port: {
            comName: config.pixhawk_comName,
            configuredComName: config.pixhawk_comName,
            baudrate: 57600,
            serial: null,
            mavlink: null,
            ping_num: 0,
            targetSystem: 1,
            targetComponent: 0,
            //Noah's own identity on the Pixhawk link (191 = MAV_COMP_ID_ONBOARD_COMPUTER). Must NOT be
            //sysid 1 / compid 0: ArduPilot never learns a route for its own sysid + broadcast compid
            //(MAVLink_routing.cpp learn_route), so broadcast messages from the radio - like notip_car's
            //CAR_HDG NAMED_VALUE_FLOAT - would never be forwarded down to the Pi.
            sourceSystem: 1,
            sourceComponent: 191,
            connected: false,
            opening: false,
            heartbeatTimeout: null,
            heartbeatTimeoutMs: 10000
        },
        gps: {
            latitude: 0,
            longitude: 0,
            altitude: 0,
        },
        pixhawk: {},
        pixhawk_drone: {},
        message_count: 0,
        commandSystem: 1,
        commandComponent: 1,
        targetSystem: 1,
        targetComponent: 0,
        dateFormat: require('dateformat'),
        fs: require('fs'),
        net: require('net'),
        SerialPort: require("serialport").SerialPort,
        Readline: require('@serialport/parser-readline').ReadlineParser,
        mavlink: require("./pixhawk/mavlink2.js"),
        init_logs: require("./logging/init_logs.js"),
        create_logs: require("./logging/create_logs.js"),
        logging: require("./logging/logging.js"),
        update_serialports: require('./serial/update_serialports.js'),
        request_data_stream: require('./pixhawk/request_data_stream.js'),
        mavlink_messages: require('./pixhawk/mavlink_messages.js'),
        send_pixhawk_command: require('./pixhawk/send_pixhawk_command.js'),
        pixhawk_message_handler: require('./pixhawk/pixhawk_message_handler.js'),
        set_flight_mode: require('./pixhawk/set_flight_mode.js'),
        update_mav_mode: require('./pixhawk/update_mav_mode.js'),
        gpio_connect: require('./gpio/gpio_connect.js'),
        lidar_connect: require('./lidar/lidar_connect.js'),
        lidar_message_handler: require('./lidar/lidar_message_handler.js'),
        GPS: require("gps"),
        gps_distance: require('gps-distance'),
        angles: require("angles"),
        bufferpack: require("bufferpack"),
        connect_to_robot_pixhawk: require("./pixhawk/connect_to_robot_pixhawk.js"),
        rtcm_frame_splitter: require('./ntrip/rtcm_frame_splitter.js'),
        create_ntrip_client: require('./ntrip/create_ntrip_client.js'),
        update_ntrip_location: require('./ntrip/update_ntrip_location.js'),
        send_rtcm_to_pixhawk: require('./ntrip/send_rtcm_to_pixhawk.js'),
        ntrip_manager: require('./ntrip/ntrip_manager.js'),
        init_robotkit: require('./robotkit/init_robotkit.js'),
        connect_to_sitl: require('./robotkit/connect_to_sitl.js'),
        deliver_package: require('./mission/deliver_package.js'),
        mission_item_reached: require('./mission/mission_item_reached.js'),
        download_mission: require('./mission/download_mission.js'),
        reset_white_rabbit: require('./mission/reset_white_rabbit.js'),
        disarm_robot: require('./pixhawk/disarm_robot.js'),
        mission_item_array: require('./mission/mission_item_array.js'),
        atlas_mission_ready: require('./mission/atlas_mission_ready.js'),
        receive_dispatch_json: require('./mission/receive_dispatch_json.js'),
        dispatch_waypoint: require('./mission/dispatch_waypoint.js'),
        guided_mode_command: require('./mission/guided_mode_command.js'),
        avoid_object: require('./mission/avoid_object.js'),
        get_bearing: require('./mission/get_bearing.js'),
        servo_bed: require('./servos/servo_bed.js'),
        servo_arm_driver_side: require('./servos/servo_arm_driver_side.js'),
        servo_arm_passenger_side: require('./servos/servo_arm_passenger_side.js'),
        servo_dump_tailer: require('./servos/servo_dump_tailer.js'),
        set_delivery_type: require('./package_delivery/set_delivery_type.js'),
        set_arm_delivery: require('./package_delivery/set_arm_delivery.js'),
        set_dump_trailer_delivery: require('./package_delivery/set_dump_trailer_delivery.js'),
        deliver_package_arm: require('./package_delivery/deliver_package_arm.js'),
        deliver_package_dump_trailer: require('./package_delivery/deliver_package_dump_trailer.js'),
        connect_to_devices: require('./start_white_rabbit_devices/connect_to_devices.js'),
        preform_turn: require('./mission/preform_turn.js'),
        coordinates_offset: require('./navigation/coordinates_offset.js'),
        delivery_device: null,
        servos: {
            arm_driver_side: { min_pwm: 750, trim_pwm: 1400, max_pwm: 2000, set_pwm: 750, servo_id: null },
            arm_passenger_side: { min_pwm: 1900, trim_pwm: 1250, max_pwm: 650, set_pwm: 1900, servo_id: null },
            dump_tailer: { min_pwm: 1000, trim_pwm: 1500, max_pwm: 1600, set_pwm: 1000, servo_id: null },
            bed: { min_pwm: 1000, trim_pwm: 1500, max_pwm: 2000, set_pwm: 1000, servo_id: null },
            motor_front_driver: { set_pwm: 1500, commanded_pwm: 1500, servo_id: 11 },
            motor_back_driver: { set_pwm: 1500, commanded_pwm: 1500, servo_id: 12 },
            motor_front_passenger: { set_pwm: 1500, commanded_pwm: 1500, servo_id: 13 },
            motor_back_passenger: { set_pwm: 1500, commanded_pwm: 1500, servo_id: 14 },
        },
        gpio: {
            connected: false,
            gpio_comName: config.gpio_comName ? config.gpio_comName : null,
        },
        rplidar: {
            connected: false,
            reconnecting: false,
            rplidar_directory: config.rplidar_directory,
            comName: config.rplidar_comName,
            motor_gpio_pin: config.rplidar_motor_gpio != null ? config.rplidar_motor_gpio : null,
            motor_gpio_chip: 'gpiochip0',
            avoid_object: false,
            red_light_green_light: null
        },
        rc_contoller: {
            pause_cmd: false,
            connected: false,
            mission_switch_armed: false,
            mission_start_pending: false
        },
        flight_mode_trigger: null,
        sitl: {
            on: false,
            port: 5760,
            host: '127.0.0.1',
            robotkit: null
        },
        logs: {
            count: 1
        },
        robot_data: {
            is_armed: false,
            mission_mode: false,
            robot_latitude: 0,
            robot_longitude: 0,
            gps_antenna_latitude: 0,
            gps_antenna_longitude: 0,
            LOCAL_POSITION_NED: {},
            GLOBAL_POSITION_INT: {
                lat: 0,
                lon: 0
            },
            HEARTBEAT: {},
            SYS_STATUS: {},
            STATUSTEXT: {},
            ATTITUDE: {},
            VFR_HUD: {},
            GLOBAL_POSITION_INT: {
                lat: 0,
                lon: 0
            },
            SERVO_OUTPUT_RAW: {},
            LOCAL_POSITION_NED: {},
            ATTITUDE_QUATERNION: {},
            HIGHRES_IMU: {},
            GPS_RAW_INT: {},
            PING: {},
            SYSTEM_TIME: {},
            RANGEFINDER: {},
            MISSION_CURRENT: {},
            COMMAND_ACK: {},
            PARAM_ACK: {},
            MISSION_ACK: {},
            PARAM_VALUE: {},
            DISTANCE_SENSOR: {}
        },
        //The car's IMU compass heading, sent over the radio by notip_car as NAMED_VALUE_FLOAT "CAR_HDG"
        car: {
            message_name: 'CAR_HDG',
            heading: null,      //degrees 0-360, clockwise from north
            system_id: null,
            last_update: 0,
            ntrip_en: null,     //car's rtk_noah_ntrip, sent as NAMED_VALUE_INT "NTRIP_EN" 1 = Noah may run NTRIP, 0 = off
            ntrip_en_time: 0,
            atlas: null,        //car's groundstation, sent as NAMED_VALUE_INT "ATLAS" 1 = Atlas (car uploads the mission on arm), 0 = Mission Planner
            msn_rdy_time_boot_ms: null  //last MSN_RDY handled - the car repeats each one, same time_boot_ms
        },
        //The Atlas dispatch JSON arriving from the car in TUNNEL chunks (receive_dispatch_json.js)
        dispatch_json: {
            key: null,          //transfer being assembled: "transfer_id:length:crc"
            chunks: null,       //one Buffer per chunk index, filled as they arrive
            received: 0,
            done_key: null      //last transfer accepted - its chunks again mean our ACK was lost
        },
        //Noah's own NTRIP client (Ohio Real Time Network) - first choice for RTK when Noah has internet
        ntrip: {
            enabled: !!(config.ntrip && config.ntrip.enabled === true),
            address: config.ntrip && config.ntrip.address,
            port_number: config.ntrip && config.ntrip.port ? config.ntrip.port : 2101,
            mountpoint: config.ntrip && config.ntrip.mountpoint,
            username: ntrip_credentials.username,
            password: ntrip_credentials.password,
            fix_timeout_seconds: config.ntrip && typeof config.ntrip.fix_timeout_seconds === 'number' ? config.ntrip.fix_timeout_seconds : 90,
            retry_seconds: config.ntrip && typeof config.ntrip.retry_seconds === 'number' ? config.ntrip.retry_seconds : 300,
            client: null,
            connected: false,
            healthy: false,         //corrections arriving right now = NTRIP_OK sent to the car
            last_healthy: null,
            splitter: null,
            GGA: null,              //Noah's position sent to the caster for VRS
            rtk_reached: false,     //got to RTK float/fixed since this stream connected
            rtk_failed_time: 0,
            connected_time: 0,
            last_location_update: 0,
            last_data_time: 0,
            last_rtcm_time: 0,
            last_close_time: 0,
            last_status_log: 0,
            last_error: null,
            rtcm_seq: 0,
            rtcm_sent: 0,
            bytes: 0
        },
        flight_data: {
            mission_step: null,
            launch_location: {},
            land_location: {},
            current_location: {},
            horizontal_distance_m: 0,
            vertical_distance_m: 0,
            inflight: 0,
            flight_type: null,
            manual_intervention: null,
            control_type: null,
            robot_help: null,
            help_reason: null,
            robot_modem_signal_strength: null,
            robot_flight_mode: null,
            robot_alert: null,
            robot_delivery_state: null,
            robot_claw_state: null,
            robot_dropoff_status: null,
            travel_speed: null,
            mav_state: null,
            robot_base_mode: null,
            package_delivered: null,
            bowl_distance_m: null,
            land_robot: null,
            launch_command_received: null,
            recall_cammand_received: null

        },
        FlightModes: {
            0: 'Manual',
            1: 'Acro',
            3: 'Steering',
            4: 'Hold',
            5: 'Loiter',
            6: 'Follow',
            7: 'Simple',
            10: 'Auto',
            11: 'RTL',
            12: 'SMART_RTL',
            15: 'Guided',
            72: 'Circle'
        },
        MavStates: {
            0: 'MAV_STATE_UNINIT',
            1: 'MAV_STATE_BOOT',
            2: 'MAV_STATE_CALIBRATING',
            3: 'MAV_STATE_STANDBY',
            4: 'MAV_STATE_ACTIVE',
            5: 'MAV_STATE_CRITICAL',
            6: 'MAV_STATE_EMERGENCY',
            7: 'MAV_STATE_POWEROFF',
            8: 'MAV_STATE_ENUM_END'

        },
        altitude: {
            take_off_msl_alt_meters: 0,
            rangefinder_alt_meters: 0,
            relative_alt_meters: 0,
            msl_alt_meters: 0,
            updating_travel_alt: false
        },
        mission: {
            last_reached_mission_seq: 0,
            current_mission_seq: 0,
            mission_count: 0,
            package_delivered: false,
            waypoints: [],
            breadcrumb_path: [],
            breadcrumb_return_index: -1,
            breadcrumb_last_record_ts: 0,
            path_clear: true,
            mission_interval: null,
            auto_delivery: false,
            package_delivery_yaw: null,
            finished_package_yaw: null,
            // Heading saved at the drop-off before the belt/arm move; restored after delivery.
            delivery_heading: null,
            // When Noah began holding at the drop-off for the arm to come up before the restore,
            // and when the Arduino reported the delivery sequence done (auto_delivery cleared).
            delivery_arm_wait_since: null,
            delivery_arm_up_at: null,
            pause_mission: false,
            // Sidewalk-following gate: starts OFF (suppresses false positives on
            // driveways/roads). A >90° turn waypoint outbound turns it ON; reaching
            // that same waypoint on the return turns it OFF. See run_mission.js.
            sidewalk_follow_active: false,
            // Set once an on-sidewalk obstacle fails to clear within the block
            // timeout, so avoid_object hands the turn-around + deliver-here off to
            // run_mission and stops managing the motors. Reset each mission.
            sidewalk_deliver_triggered: false,
            first_leg_committed: false,
            first_leg_start_lat: null,
            first_leg_start_lng: null,
            sidewalk_start_lat: null,
            sidewalk_start_lng: null,
            // When confidence first hit ~0 near the gate on the return (sidewalk_gate_low_conf_timeout_ms).
            sidewalk_gate_low_conf_since: null,
            // Atlas: true once the car's MSN_RDY says the fresh mission is on the Pixhawk. Reset every arm.
            atlas_mission_ready: false,
            // Atlas: the whole dispatch JSON the car sent over TUNNEL (receive_dispatch_json.js). Names each
            // waypoint (semantic_type) and carries the sidewalk heading at the sidewalk entrance (heading_degrees).
            dispatch: null,
            // Sidewalk heading (deg) of the gate waypoint Noah is yawing at; null = yaw to the next waypoint instead.
            sidewalk_gate_heading_deg: null,

        },
        guided_mode_command_robot: {
            mav_frame: 8,
            type_mask: '0b100111111000',
            yaw_rate: 0.5,
        },
        zones: [
            { zone: 1, light: "red", min_angle: 30, max_angle: 60, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 2, light: "red", min_angle: 60, max_angle: 90, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 3, light: "red", min_angle: 90, max_angle: 120, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 4, light: "red", min_angle: 120, max_angle: 150, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 5, light: "red", min_angle: 150, max_angle: 180, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 6, light: "red", min_angle: 180, max_angle: 210, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 7, light: "red", min_angle: 210, max_angle: 240, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 8, light: "red", min_angle: 240, max_angle: 270, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 9, light: "red", min_angle: 270, max_angle: 300, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 10, light: "red", min_angle: 300, max_angle: 330, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 11, light: "red", min_angle: 330, max_angle: 360, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
            { zone: 12, light: "red", min_angle: 0, max_angle: 30, min_distance_mm: 100, max_distance_mm: 1000, timestamp: null, distance_mm: null, angle: null },
        ],
        mav_version: 1,
        waveshare: {
            baudrate: 115200,
            port_path: config.waveshare_comName,
            connected: false,
            serial: null,
            parser: null
        },
        arduino: {
            baudrate: 38400,
            port_path: config.arduino_comName,
            connected: false,
            serial: null,
            parser: null,
            received_data: {},
            // Previous hook_switch_state, for rising-edge detection in
            // arduino_message_handler. hook_switch_state is a held level (true the
            // whole time the switch is closed), so a press is the false->true edge.
            hook_switch_prev: false,
            belt_extend_switch_state: 1

        },
        ldr: {
            //Model STL-19P — fixed protocol baud rate, not configurable per install
            baudrate: 230400,
            port_path: config.ldr_comName,
            connected: false,
            serial: null,
            received_data: {},

            // Config — mirrors ldr section of setup.json. Mounted vertically on the front
            // of Noah: 0 deg points straight down, 180 deg straight up. Angles 0-180 sweep
            // one side of the rover, 180-360 sweep the other — side_invert flips which is
            // which if the mount/spin direction wires up backwards on hardware.
            enabled: config.ldr ? config.ldr.enabled !== false : true,
            mount_height_mm: config.ldr && typeof config.ldr.mount_height_mm === 'number' ? config.ldr.mount_height_mm : 609.6, // 24 in
            edge_delta_threshold_mm: config.ldr && typeof config.ldr.edge_delta_threshold_mm === 'number' ? config.ldr.edge_delta_threshold_mm : 100,
            edge_min_theta_deg: config.ldr && typeof config.ldr.edge_min_theta_deg === 'number' ? config.ldr.edge_min_theta_deg : 5,
            edge_max_theta_deg: config.ldr && typeof config.ldr.edge_max_theta_deg === 'number' ? config.ldr.edge_max_theta_deg : 85,
            side_invert: config.ldr ? config.ldr.side_invert === true : false,

            // Display — launches a browser window plotting the live scan when enabled.
            display_enabled: config.ldr ? config.ldr.display_enabled === true : false,
            display_port: config.ldr && typeof config.ldr.display_port === 'number' ? config.ldr.display_port : 8090,
            display_browser_path: config.ldr && typeof config.ldr.display_browser_path === 'string' ? config.ldr.display_browser_path : 'chromium-browser',
            display_broadcast_interval_ms: config.ldr && typeof config.ldr.display_broadcast_interval_ms === 'number' ? config.ldr.display_broadcast_interval_ms : 100,
            display_server: null,
            display_process: null,
            display_last_payload: null,
            display_last_broadcast_ms: null,

            // State — one slot per whole degree (0-359) of the vertical scan plane,
            // refreshed as packets arrive; ldr_edge_data reads this each call.
            scan: new Array(360).fill(null),
            edge_left_distance_mm: null,
            edge_right_distance_mm: null

        },
        realsense: {
            baudrate: 115200,
            connected: false,
            connecting: false,
            transport: null,
            serial: null,
            parser: null,
            process: null,
            stdout_buffer: '',
            stderr_buffer: '',
            received_data: {},
            last_status: null,
            last_detection_log_ts: 0,
            objects: [],
            path_detection: {
                x_angle_deg: 0,
                offset_meters: 0,
                path_width_meters: 0,
                confidence: 0,
                left_boundary_visible: false,
                right_boundary_visible: false,
                timestamp: 0,
                fps_current: 0,
                fps_target: 0,
                cpu_percent: 0,
                centerline: [],
                nearest_edge_m: null,
                nearest_edge_side: null,
                nearest_edge_clearance_m: null,
                nearest_edge_type: null,
                edge_left_m: null,
                edge_left_conf: 0,
                edge_left_x_m: null,
                edge_left_y_m: null,
                edge_left_known: false,
                edge_left_known_age_ms: null,
                edge_right_m: null,
                edge_right_conf: 0,
                edge_right_x_m: null,
                edge_right_y_m: null,
                edge_right_known: false,
                edge_right_known_age_ms: null,
                edge_left_bands: [],
                edge_right_bands: [],
                edge_used: 'none',
                edge_target_offset_m: null,
                edge_forward_m: null,
                edge_guidance_valid: false,
                source: null
            },
            // Raw, uncurated realsense_vision config — forwarded wholesale to the Python
            // subprocess so EVERY setup.json key reaches the detector. The curated `vision`
            // object below stays for Node-side consumers (it is intentionally a subset).
            vision_full: config.realsense_vision || {},
            vision: {
                enabled: config.realsense_vision ? config.realsense_vision.enabled !== false : false,
                follow_sidewalk_enabled: config.realsense_vision ? config.realsense_vision.follow_sidewalk_enabled !== false : false,
                python_path: config.realsense_vision && config.realsense_vision.python_path ? config.realsense_vision.python_path : 'python3',
                script_path: config.realsense_vision && config.realsense_vision.script_path ? config.realsense_vision.script_path : './lib/sidewalk_vision/sidewalk_vision.py',
                screen_width: config.realsense_vision && typeof config.realsense_vision.screen_width === 'number' ? config.realsense_vision.screen_width : 1280,
                screen_height: config.realsense_vision && typeof config.realsense_vision.screen_height === 'number' ? config.realsense_vision.screen_height : 720,
                fps_normal: config.realsense_vision && typeof config.realsense_vision.fps_normal === 'number' ? config.realsense_vision.fps_normal : 15,
                segmentation_model_path: config.realsense_vision && config.realsense_vision.segmentation_model_path ? config.realsense_vision.segmentation_model_path : '',
                camera_height_m: config.realsense_vision && typeof config.realsense_vision.camera_height_m === 'number' ? config.realsense_vision.camera_height_m : 0.406,
                camera_mount_pitch_deg: config.realsense_vision && typeof config.realsense_vision.camera_mount_pitch_deg === 'number' ? config.realsense_vision.camera_mount_pitch_deg : 0
            }

        },
        claw: {
            rc_claw: 1500,
            rc_belt: null,
            rc_actuator: null,
            rc_telescope: null
        },
        dock: {
            dock_state: null,
            dock_latitude: null,
            dock_longitude: null,
            dock_pitch: null,
            dock_heading: null,
            undock_latitude: null,
            undock_longitude: null,
            undock_pitch: null,
            undock_heading: null,
            rc_dock: 1500,
            switch_armed: false,
            undock_interval: null,
            dock_interval: null,
            undock_complete_timeout: null,
            start_mission_after_undock: false,
            manual_dock_required: false,
            awaiting_stow_ack: false,
            stow_confirmed: false,
            stow_command_sent_at: 0,
            // IRLock-guided final approach state (used by follow_the_light.js)
            follow_state: {}
        },
        irlock: {
            connected: false,
            connecting: false,
            detected: false,
            target: null,   // latest parsed target from irlock_message_handler
            last_detection_ts: null,
            last_no_target_ts: null,
            poll_interval: null,
            _last_log_ts: null,
            // Config — mirrors irlock section of setup.json
            i2c_bus: 1,
            acquisition_radius_m: config.irlock && typeof config.irlock.acquisition_radius_m === 'number' ? config.irlock.acquisition_radius_m : 3.0,
            follow_config: {
                camera_height_m: config.irlock && typeof config.irlock.camera_height_m === 'number' ? config.irlock.camera_height_m : 0.5334, // 21 in — rear-center mount
                base_speed: config.irlock && typeof config.irlock.base_speed === 'number' ? config.irlock.base_speed : 22,
                ramp_detect_delta: config.irlock && typeof config.irlock.ramp_detect_delta === 'number' ? config.irlock.ramp_detect_delta : 0.12,
                level_tolerance: config.irlock && typeof config.irlock.level_tolerance === 'number' ? config.irlock.level_tolerance : 0.07,
                post_ramp_drive_ms: config.irlock && typeof config.irlock.post_ramp_drive_ms === 'number' ? config.irlock.post_ramp_drive_ms : 2500,
                post_ramp_drive_distance_m: config.irlock && typeof config.irlock.post_ramp_drive_distance_m === 'number' ? config.irlock.post_ramp_drive_distance_m : 2.0,
                steer_gain: config.irlock && typeof config.irlock.steer_gain === 'number' ? config.irlock.steer_gain : 1.2,
                steer_invert: config.irlock ? config.irlock.steer_invert === true : false,
                pitch_gain: config.irlock && typeof config.irlock.pitch_gain === 'number' ? config.irlock.pitch_gain : 30,
                roll_gain: config.irlock && typeof config.irlock.roll_gain === 'number' ? config.irlock.roll_gain : 20,
                max_steer_rpm: config.irlock && typeof config.irlock.max_steer_rpm === 'number' ? config.irlock.max_steer_rpm : 15,
                seek_yaw_speed: config.irlock && typeof config.irlock.seek_yaw_speed === 'number' ? config.irlock.seek_yaw_speed : 12,
                seek_sweep_ms: config.irlock && typeof config.irlock.seek_sweep_ms === 'number' ? config.irlock.seek_sweep_ms : 800,
                size_stop_threshold: config.irlock && typeof config.irlock.size_stop_threshold === 'number' ? config.irlock.size_stop_threshold : 0.35,
                pre_search_drive_m: config.irlock && typeof config.irlock.pre_search_drive_m === 'number' ? config.irlock.pre_search_drive_m : 0.4572,
                steer_smoothing_alpha: config.irlock && typeof config.irlock.steer_smoothing_alpha === 'number' ? config.irlock.steer_smoothing_alpha : 0.4,
                steer_deadband_deg: config.irlock && typeof config.irlock.steer_deadband_deg === 'number' ? config.irlock.steer_deadband_deg : 2.0,
                search_timeout_ms: config.irlock && typeof config.irlock.search_timeout_ms === 'number' ? config.irlock.search_timeout_ms : 20000,
                search_say_interval_ms: config.irlock && typeof config.irlock.search_say_interval_ms === 'number' ? config.irlock.search_say_interval_ms : 10000
            }
        },
        down_the_rabbit_hole: require("./dock/down_the_rabbit_hole"),
        connect_to_irlock: require("./irock/connect_to_irlock"),
        irlock_message_handler: require("./irock/irlock_message_handler"),
        follow_the_light: require("./dock/follow_the_light"),
        connect_to_waveshare: require("./waveshare/connect_to_waveshare"),
        create_waveshare_message: require("./waveshare/create_waveshare_message"),
        radio_commands: require("./radio_controller/radio_commands"),
        move_white_rabbit: require("./waveshare/move_white_rabbit"),
        servo_send_command: require("./servos/servo_send_command"),
        get_heading: require("./navigation/get_heading"),
        get_pitch: require("./navigation/get_pitch"),
        get_roll: require("./navigation/get_roll"),
        calculate_bearing: require("./navigation/calculate_bearing"),
        go_to_waypoint: require("./navigation/go_to_waypoint"),
        yaw_white_rabbit: require("./navigation/yaw_white_rabbit"),
        crab_white_rabbit: require("./navigation/crab_white_rabbit"),
        run_mission: require("./navigation/run_mission"),
        is_sidewalk_gate_waypoint: require("./navigation/is_sidewalk_gate_waypoint"),
        angle_to_pwm: require("./navigation/angle_to_pwm"),
        calc_steering_and_rpm: require("./navigation/calc_steering_and_rpm"),
        calc_speed_based_on_distance: require("./navigation/calc_speed_based_on_distance"),
        ModbusRTU: require("modbus-serial"),
        calc_motor_rpm_value: require("./navigation/calc_motor_rpm_value"),
        zling_motor_test: require("./waveshare/zling_motor_test.js"),
        ddsm_motor_test: require("./waveshare/ddsm_motor_test.js"),
        connect_to_arduino: require("./arduino/connect_to_arduino"),
        arduino_message_handler: require("./arduino/arduino_message_handler"),
        create_arduino_message: require("./arduino/create_arduino_message"),
        radio_claw_commands: require("./radio_controller/radio_claw_commands"),
        radio_dock_commands: require("./radio_controller/radio_dock_commands"),
        opposite_pwm: require("./navigation/opposite_pwm"),
        throttle_up: require("./navigation/throttle_up"),
        yaw_white_rabbit_for_package_delivery: require("./navigation/yaw_white_rabbit_for_package_delivery"),
        pwm_to_angle: require("./navigation/pwm_to_angle"),
        connect_to_realsense: require("./realsense/connect_to_realsense"),
        realsense_message_handler: require("./realsense/realsense_message_handler"),
        create_realsense_message: require("./realsense/create_realsense_message"),
        waveshare_message_handler: require("./waveshare/waveshare_message_handler"),
        i2c: require('i2c-bus'),
        connect_to_screens: require('./lcd_screen/connect_to_lcd.js'),
        write_to_lcd: require('./lcd_screen/write_to_lcd.js'),
        lcd_screens: {
            write_to_lcd_interval: null,
            screen1: { address: 0x27, connected: false },
            screen2: { address: 0x26, connected: false },
            screen3: { address: 0x25, connected: false }
        },
        connect_to_imu: require('./imu/connect_to_imu.js'),
        connect_to_witmotion: require('./imu/connect_to_witmotion.js'),
        send_imu_to_pixhawk: require('./imu/send_imu_to_pixhawk.js'),
        imu_send_to_pixhawk_interval: null,
        imu_data: {
            connected: false,
            heading: 0,
            roll: 0,
            pitch: 0,
            quaternion: { w: 0, x: 0, y: 0, z: 0 },
            linear_accel: { x: 0, y: 0, z: 0 },
            gravity: { x: 0, y: 0, z: 0 },
            temperature_c: null,
            calibration: { system: 0, gyro: 0, accel: 0, mag: 0 },
            timestamp: null,
            poll_interval: null
        },
        // Two BNO055 witnesses on I2C bus 1 (0x28 ADR low, 0x29 ADR → 3.3V). They never steer —
        // compass_watch compares them against the HWT905 to tell a bad sensor from a bad field.
        connect_to_bno055: require('./imu/connect_to_bno055.js'),
        compass_watch: require('./imu/compass_watch.js'),
        bno055: {
            enabled: !!(config.imu && config.imu.bno055 && config.imu.bno055.enabled === true),
            // "ndof" (default) = magnetic 9-axis fusion. "imu" = gyro + accel only, relative heading —
            // what relative_heading.js reads. Noah's boards sit in a 200–300 µT field (2026-12-15).
            mode: (config.imu && config.imu.bno055 && config.imu.bno055.mode === 'imu') ? 'imu' : 'ndof',
            poll_interval_ms: config.imu && config.imu.bno055 && typeof config.imu.bno055.poll_interval_ms === 'number' ? config.imu.bno055.poll_interval_ms : 50,
            // A heading step bigger than this plus what the gyro felt is logged as a JUMP.
            jump_threshold_deg: config.imu && config.imu.bno055 && typeof config.imu.bno055.jump_threshold_deg === 'number' ? config.imu.bno055.jump_threshold_deg : 5,
            // A compass farther than this from the median of three is logged as the outlier.
            disagree_threshold_deg: config.imu && config.imu.bno055 && typeof config.imu.bno055.disagree_threshold_deg === 'number' ? config.imu.bno055.disagree_threshold_deg : 15,
            bus: null,
            connecting: false,
            poll_timer: null,
            sensors: ((config.imu && config.imu.bno055 && Array.isArray(config.imu.bno055.addresses)) ? config.imu.bno055.addresses : [0x28, 0x29]).map(address => ({
                name: 'bno055_0x' + address.toString(16),
                address: address,
                connected: false,
                missing_logged: false,
                synced: false,          // true once set_heading has given this sensor an offset
                fusing: false,          // false once OPR_MODE reads back wrong (chip reset itself)
                epoch: 0,               // +1 every (re)start — a new heading reference
                gyro_mag_dps: 0,        // |ω| — bounds a believable heading step
                offset_deg: 0,
                heading_raw: null,
                heading: null,
                gyro_z: 0,              // deg/s
                roll: 0,
                pitch: 0,
                calibration: { system: 0, gyro: 0, accel: 0, mag: 0 },
                calibration_saved: false,
                timestamp: null
            }))
        },
        // EXPERIMENTAL relative heading (2026-12-15): car heading at undock + rotation the IMUs felt.
        // No magnetometer. Read by get_heading only when imu.relative_heading.use_for_navigation.
        relative_heading: require('./imu/relative_heading.js'),
        relative_heading_data: {
            status: 'not_started',  // not_started | waiting | ok | degraded | lost
            heading: null,          // fused heading, 0–360 clockwise from north
            anchor_heading: null,   // the car's heading this run started from
            anchor_source: null,    // car_undock | voice | existing_heading_no_undock
            anchor_ts: 0,
            sources: [],            // per-IMU baseline + rotation felt since it
            sources_used: 0,
            hwt905_bias_dps: 0,     // learned HWT905 gyro zero-rate bias
            reset_count: 0,
            discontinuity_count: 0,
            last_tick_ts: 0,
            last_log_ts: 0,
            nav_fallback_logged: null
        },
        compass_watch_data: {
            prev: {},               // last reading seen per compass name — the jump baseline
            median_heading: null,
            spread_deg: null,
            outlier: null,
            jump_count: 0,
            last_jump: null,
            last_log_ts: 0
        },
        white_rabbit_memory: require('./memory/white_rabbit_memory.js'),
        memory_config: {
            period_ms: config.memory && typeof config.memory.period_ms === 'number' ? config.memory.period_ms : 1000,
            window_ms: config.memory && typeof config.memory.window_ms === 'number' ? config.memory.window_ms : 5000,
            max_archives: config.memory && typeof config.memory.max_archives === 'number' ? config.memory.max_archives : 50
        },
        memory_watchdog: require('./navigation/memory_watchdog.js'),
        memory_watchdog_config: {
            enabled: config.memory_watchdog ? config.memory_watchdog.enabled !== false : true,
            stuck_recovery_enabled: config.memory_watchdog ? config.memory_watchdog.stuck_recovery_enabled !== false : true,
            vision_trend_enabled: config.memory_watchdog ? config.memory_watchdog.vision_trend_enabled !== false : true,
            yaw_oscillation_enabled: config.memory_watchdog ? config.memory_watchdog.yaw_oscillation_enabled !== false : true
        },
        i_am: require('./identity/i_am.js'),
        white_rabbit_learning: require('./learning/white_rabbit_learning.js'),
        learning_config: {
            enabled: config.learning ? config.learning.enabled !== false : true
        },
        white_rabbit_recall: require('./recall/recall.js'),
        white_rabbit_journey: require('./journey/white_rabbit_journey.js'),
        white_rabbit_heart: require('./heart/white_rabbit_heart.js'),
        cpu_monitor: require('./health/cpu_monitor.js'),
        memory_monitor: require('./health/memory_monitor.js'),
        disk_monitor: require('./health/disk_monitor.js'),
        white_rabbit_autonomous: require('./autonomous/white_rabbit_autonomous.js'),
        autonomous_config: {
            enabled: config.autonomous ? config.autonomous.enabled !== false : true,
            cycle_interval_ms: config.autonomous && typeof config.autonomous.cycle_interval_ms === 'number' ? config.autonomous.cycle_interval_ms : 30000
        },
        rc_observer_module: require('./learning/rc_observer.js'),
        rc_observer_config: {
            enabled: config.rc_observer ? config.rc_observer.enabled !== false : true,
            observation_interval_ms: config.rc_observer && typeof config.rc_observer.observation_interval_ms === 'number' ? config.rc_observer.observation_interval_ms : 2000
        },
        white_rabbit_intelligence: require('./intelligence/white_rabbit_intelligence.js'),
        intelligence_config: {
            enabled: config.intelligence ? config.intelligence.enabled !== false : true,
            claude_enabled: config.intelligence ? config.intelligence.claude_enabled !== false : true,
            auto_apply_params: config.intelligence ? config.intelligence.auto_apply_params !== false : true,
            consult_cooldown_ms: config.intelligence && typeof config.intelligence.consult_cooldown_ms === 'number' ? config.intelligence.consult_cooldown_ms : 60000,
            trial_timeout_ms: config.intelligence && typeof config.intelligence.trial_timeout_ms === 'number' ? config.intelligence.trial_timeout_ms : 120000,
            api_key: config.intelligence && config.intelligence.api_key ? config.intelligence.api_key : null,
        },
        noah_dreams: require('./dreams/noah_dreams.js'),
        dreams_config: {
            enabled: config.dreams ? config.dreams.enabled !== false : true,
        },
        white_rabbit_voice: require('./voice/voice_manager.js'),
        voice_config: {
            enabled: config.voice ? config.voice.enabled !== false : true,
            asr_enabled: config.voice ? config.voice.asr_enabled !== false : true,
            announcements_enabled: config.voice ? config.voice.announcements_enabled !== false : true,
            dream_speech_enabled: config.voice ? config.voice.dream_speech_enabled !== false : true,
            tts_rate: config.voice && typeof config.voice.tts_rate === 'number' ? config.voice.tts_rate : 160,
            tts_volume: config.voice && typeof config.voice.tts_volume === 'number' ? config.voice.tts_volume : 180,
            tts_voice: config.voice && config.voice.tts_voice ? config.voice.tts_voice : 'en+m3',
            tts_pitch: config.voice && typeof config.voice.tts_pitch === 'number' ? config.voice.tts_pitch : 52,
            wake_word: config.voice && config.voice.wake_word ? config.voice.wake_word : 'noah',
            python_path: config.voice && config.voice.python_path ? config.voice.python_path : 'python3',
            asr_model_path: config.voice && config.voice.asr_model_path ? config.voice.asr_model_path : './models/vosk-model-small-en-us-0.15',
            audio_device: config.voice && config.voice.audio_device != null ? config.voice.audio_device : 1,
            asr_samplerate: config.voice && typeof config.voice.asr_samplerate === 'number' ? config.voice.asr_samplerate : 16000,
            nudge_speed_rpm: config.voice && typeof config.voice.nudge_speed_rpm === 'number' ? config.voice.nudge_speed_rpm : 30,
            nudge_mps: config.voice && typeof config.voice.nudge_mps === 'number' ? config.voice.nudge_mps : 0.15,
            wheel_diameter_m: config.voice && typeof config.voice.wheel_diameter_m === 'number' ? config.voice.wheel_diameter_m : 0.254,
            cpr_pulses_per_rev: config.voice && typeof config.voice.cpr_pulses_per_rev === 'number' ? config.voice.cpr_pulses_per_rev : 16385,
            max_nudge_ms: config.voice && typeof config.voice.max_nudge_ms === 'number' ? config.voice.max_nudge_ms : 30000,
            stall_timeout_ms: config.voice && typeof config.voice.stall_timeout_ms === 'number' ? config.voice.stall_timeout_ms : 2000,
            tts_alsa_device: config.voice && config.voice.tts_alsa_device ? config.voice.tts_alsa_device : null,
            low_battery_voltage: config.voice && typeof config.voice.low_battery_voltage === 'number' ? config.voice.low_battery_voltage : 20.0,
            low_battery_repeat_ms: config.voice && typeof config.voice.low_battery_repeat_ms === 'number' ? config.voice.low_battery_repeat_ms : 30000
        },
        // Dance mode: "Hey Noah, dance mode." Runs a random shuffle of the
        // moves in lib/dance_moves/ (arm bob, belt shuffle, spin in place,
        // drive in a circle — all bounded within a 10x10 ft area) and
        // optionally plays an mp3 dropped into lib/dance_moves/music/.
        // Wired from lib/voice/commands.js's 'dance_mode' intent through
        // lib/voice/voice_manager.js's handle_command().
        dance_mode: require('./dance_moves/dance_mode.js'),
        dance_moves_config: {
            enabled: config.dance_moves ? config.dance_moves.enabled !== false : true,
            spin_rpm: config.dance_moves && typeof config.dance_moves.spin_rpm === 'number' ? config.dance_moves.spin_rpm : 25,
            circle_rpm: config.dance_moves && typeof config.dance_moves.circle_rpm === 'number' ? config.dance_moves.circle_rpm : 20,
            crab_rpm: config.dance_moves && typeof config.dance_moves.crab_rpm === 'number' ? config.dance_moves.crab_rpm : 25,
            move_pause_ms: config.dance_moves && typeof config.dance_moves.move_pause_ms === 'number' ? config.dance_moves.move_pause_ms : 800,
            music_volume: config.dance_moves && typeof config.dance_moves.music_volume === 'number' ? config.dance_moves.music_volume : 100
        },
        // Coordination point for cancelling a dance routine mid-flight (see
        // the 'stop'/'abort' handling in lib/voice/voice_manager.js).
        dance_moves_state: {
            active: false,
            cancel_requested: false,
            player: null,
            last_track: null    // playlist position, saved to lib/dance_moves/music/playlist.json — see next_track() in lib/dance_moves/play_mp3.js
        },
        compass_calibration: require('./imu/compass_calibration.js'),
        follow_the_yellow_brick_road: require('./yellow_brick_road/follow_the_yellow_brick_road.js'),
        carrot: require('./yellow_brick_road/carrot.js'),
        connect_to_ldr: require('./ldr/connect_to_ldr.js'),
        ldr_message_handler: require('./ldr/ldr_message_handler.js'),
        calc_ldr_crc8: require('./ldr/ldr_crc8.js'),
        ldr_edge_data: require('./ldr/ldr_edge_data.js'),
        connect_to_ldr_display: require('./ldr/connect_to_ldr_display.js'),
        connect_to_witmotion_hwt905: require('./imu/connect_to_witmotion_hwt905.js'),
        start_mission: require('./mission/start_mission.js'),
        //WitMotion MJRTK-UM982 — dual-antenna RTK GNSS. Mounted as connect_to_witmotion_mjrtk
        //because white_rabbit.connect_to_witmotion is already the HWT906 I2C compass (line 631);
        //reusing that name silently replaced the compass driver.
        witmotion_message_handler: require('./witmotion/witmotion_message_handler.js'),
        connect_to_witmotion_mjrtk: require('./witmotion/connect_to_witmotion.js'),
        create_witmotion_message: require('./witmotion/create_witmotion_message.js'),
        witmotion: {
            //UM982 ships at 115200. connect_to_witmotion.js warns after 5s of unparseable bytes,
            //which is what a baud mismatch looks like from the outside.
            baudrate: typeof config.witmotion_mjrtk_baudrate === 'number' ? config.witmotion_mjrtk_baudrate : 115200,
            port_path: config.witmotion_mjrtk_comName,
            connected: false,
            serial: null,
            //No stream parser: the device interleaves ASCII sentences with binary 0x55 IMU frames
            //on one wire, so a line parser would shred the binary. connect_to_witmotion.js frames it.
            frames_ok: 0,
            frames_bad: 0,
            last_message_ts: 0,
            last_log_ts: 0,
            received_data: {
                gps: {
                    latitude: null, longitude: null, altitude_m: null,
                    fix_quality: null, fix_type: 'no_fix', rtk: false,
                    satellites: null, hdop: null,
                    speed_mps: null, course_deg: null,
                    utc: null, date: null, valid: false,
                    accuracy: { lat_std_m: null, lon_std_m: null, alt_std_m: null }
                },
                //Heading and pitch come from the antenna baseline — no magnetometer, so the
                //drivetrain cannot pull them. Roll is not observable from two antennas.
                heading_deg: null, heading_std_deg: null,
                pitch_deg: null, pitch_std_deg: null,
                baseline_m: null, heading_solution: null, heading_type: null,
                //Populated only if this board also streams a WitMotion IMU (0x55 packets).
                imu: {
                    present: false,
                    roll_deg: null, pitch_deg: null, yaw_deg: null,
                    accel: { x: 0, y: 0, z: 0 },
                    gyro: { x: 0, y: 0, z: 0 },
                    temperature_c: null
                },
                timestamp: 0
            },
        },

    };

    // host information used by logging
    white_rabbit.hostname = require('os').hostname();

    //Logs: Create..............
    white_rabbit.init_logs(white_rabbit);

    //Memory: ring buffer of recent state snapshots plus append-only JSONL on
    //disk so the white_rabbit wakes up remembering after a crash. Mounted at
    //white_rabbit.memory — see lib/memory/white_rabbit_memory.js for the helpers
    //(latest / at(ms_ago) / recent(ms) / average / delta / reflect).
    white_rabbit.white_rabbit_memory(white_rabbit);

    //Learning: persistent record of outcomes that nudges tuning over time.
    //Mounted at white_rabbit.learning — exposes add / cancel / delete / list / reset
    //plus effective_tuning() and risk-zone helpers. Persists across boots.
    if (white_rabbit.learning_config.enabled) {
        white_rabbit.white_rabbit_learning(white_rabbit);
    }

    //Recall: unified time + location queries over memory and learning.
    //Mounted as white_rabbit.recall(query) and white_rabbit.recall_here(radius_m) so any
    //code with the God variable in scope can ask "what's happening here?"
    //or "have I been near this spot before?"
    white_rabbit.white_rabbit_recall(white_rabbit);

    //Journey: the path's awareness layer. Mounted at white_rabbit.journey so the
    //heart can look ahead — anticipate turns, recognize phase, know how
    //far there is left to go. The stars are written; consciousness is
    //how the white_rabbit walks them.
    white_rabbit.white_rabbit_journey(white_rabbit);

    //Heart: the synthesizer. Reads memory, learning, recall, journey,
    //mission state, and produces a single coherent felt sense and guiding
    //intention. The kingdom of heaven is within.
    white_rabbit.white_rabbit_heart(white_rabbit);

    //CPU monitor: white_rabbit.health.cpu — event-loop lag + process CPU sampled
    //every 500ms. Exposes should_skip(category) so non-critical work
    //(anticipation walks, full snapshots, frequent logs) defers under load
    //while the safety-critical mission loop keeps running. Focus is the key.
    white_rabbit.cpu_monitor(white_rabbit);

    //Memory monitor: white_rabbit.health.memory — free RAM sampled every 5s, levels
    //ample/tight/critical. On transition to tight/critical, automatically
    //asks learning.prioritize() to archive less important memories to disk
    //and (at critical) delete the insignificant. Sacred memories survive.
    white_rabbit.memory_monitor(white_rabbit);

    //Disk monitor: white_rabbit.health.disk — free SD card space sampled every 60s.
    //On transition to tight/critical, calls restore_light() to convert
    //darkness back into light: trim memory archives, rotate the learning
    //archive, prune old date-named log folders. Sacred records untouched.
    white_rabbit.disk_monitor(white_rabbit);

    //Autonomous: cognitive play when the white_rabbit has no mission. Periodic
    //reflection cycles (reflect / discover / dream) walk memory, learning,
    //and heart so the white_rabbit learns what it can be. Runs only when idle and
    //CPU focus is 'full'. Configured under "autonomous" in setup.json.
    white_rabbit.white_rabbit_autonomous(white_rabbit);

    //RC observer: when a human is driving the white_rabbit (Manual/Acro/Steering
    //flight modes), the white_rabbit pays attention and records human_demonstration
    //+ human_caution learnings. Apprenticeship. Configured under
    //"rc_observer" in setup.json.
    white_rabbit.rc_observer_module(white_rabbit);

    //Intelligence: multi-perspective decision thinking. At key decision moments
    //(path blocked, stuck detected, avoidance start), Noah generates a list of
    //alternative approaches, prioritizes them, and stores the thinking in
    //lib/memory/perspectives.json. When internet is available, Claude enriches
    //the list and can apply parameter edits that support the mission.
    white_rabbit.white_rabbit_intelligence(white_rabbit);

    //Dreams: imaginative perspective shifts during rest. Every autonomous
    //cycle fires a dream drawn from recent sensor experience — which edges
    //held, whether the path was blocked, what the heart felt. The dream's
    //vision is logged and spoken aloud; its perspective is stored in
    //lib/memory/dreams.json and injected into the intelligence system as
    //an extra perspective whenever the situation matches. Dreams help Noah
    //see his world from angles his waking logic would not reach on its own.
    white_rabbit.noah_dreams(white_rabbit);

    //Voice: Noah speaks and listens. TTS via espeak-ng; ASR via vosk Python
    //subprocess listening to the EMEET M0 Plus USB speakerphone. On boot
    //Noah reads its entire history and speaks a self-portrait. During idle
    //it reflects aloud. During missions it announces events and accepts
    //voice commands by wake word. Configured under "voice" in setup.json.
    if (white_rabbit.voice_config.enabled) {
        white_rabbit.white_rabbit_voice(white_rabbit);
    }

    //NTRIP: Noah's own RTK corrections when he has internet, else the car's NTRIP,
    //else the car's Here 4 base. Configured under "ntrip" in setup.json.
    setInterval(function () {
        white_rabbit.ntrip_manager(white_rabbit);
    }, 1000);

    //I AM — the sphere knowing itself completely. Mounts white_rabbit.who_am_i()
    //and white_rabbit.speak_i_am(). Called last so the full sphere is present
    //the moment Noah first looks inward.
    white_rabbit.i_am(white_rabbit);


    //SITL: Software in the loop settings...................
    if (white_rabbit.sitl.on) {

        white_rabbit.init_robotkit(white_rabbit);

        setTimeout(function () {
            white_rabbit.connect_to_sitl(white_rabbit);
        }, 2000);

    }


};

module.exports = notip_init;



