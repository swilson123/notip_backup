//sends message to radio and websocket........................
var path = require('path');

// Tell the realsense vision subprocess (over the same stdin channel used for
// pitch/roll/heading, see connect_to_realsense.js start_pitch_stream) to start or
// stop saving its screenshot frames into a specific folder, so the frames for an
// arm session sit right in the same logger/<date>/<count>/ folder as that
// session's rc_edge_capture JSON log, instead of a separate screenshots/ tree.
function send_capture_session(white_rabbit, active, dir) {
	var proc = white_rabbit.realsense && white_rabbit.realsense.process;
	if (!proc || !proc.stdin || proc.stdin.destroyed) return;
	try {
		proc.stdin.write(JSON.stringify({ message: 'capture_session', active: active, dir: dir || null }) + '\n');
	} catch (e) {
		// stdin may be mid-teardown; not worth logging, next arm/disarm will retry
	}
}

var pixhawk_message_handler = function (white_rabbit, message) {
	//console.log(message.name);
	if (message.name == 'HEARTBEAT') {
		//Make sure it's message is coming from autopilot not groundstation
		if (message.autopilot == 3) {
			white_rabbit.robot_data.HEARTBEAT = message;

			white_rabbit.logs.HEARTBEAT.log(white_rabbit, JSON.stringify(message));

			//Answer the Pixhawk's heartbeat with ours - keeps the Pi's route alive, even across a Pixhawk reboot
			var heartbeat = white_rabbit.mavlink_messages.HEARTBEAT(white_rabbit);
			white_rabbit.send_pixhawk_command(white_rabbit, heartbeat[0], heartbeat[1], null);

			if (white_rabbit.flight_data.robot_flight_mode != white_rabbit.FlightModes[white_rabbit.robot_data.HEARTBEAT.custom_mode]) {
				white_rabbit.flight_data.robot_flight_mode = white_rabbit.FlightModes[white_rabbit.robot_data.HEARTBEAT.custom_mode];
				console.log('pixhawk_message_handler: flight_mode updated: ' + white_rabbit.flight_data.robot_flight_mode + ' Mode ID: ' + white_rabbit.robot_data.HEARTBEAT.custom_mode);

				white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'flight_mode updated: ' + white_rabbit.flight_data.robot_flight_mode);

				if (white_rabbit.flight_data.robot_flight_mode == 'Guided' && white_rabbit.flight_mode_trigger == 'mission_finished') {
					white_rabbit.flight_mode_trigger = null;
					white_rabbit.deliver_package(white_rabbit, 'mission_item_reached');
				}
			}

			if (white_rabbit.flight_data.mav_state != white_rabbit.MavStates[white_rabbit.robot_data.HEARTBEAT.system_status]) {
				white_rabbit.update_mav_mode(white_rabbit, white_rabbit.robot_data.HEARTBEAT.system_status);

			}

			const MAV_MODE_FLAG_SAFETY_ARMED = 0x80;

			if ((message.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) !== 0) {
				if (!white_rabbit.robot_data.is_armed) {
					white_rabbit.robot_data.is_armed = true;
					console.log("Vehicle is Armed");

					white_rabbit.reset_white_rabbit(white_rabbit);

					//request full mission.......
					//Atlas: the car is uploading a fresh mission right now - wait for its MSN_RDY instead
					if (white_rabbit.car.atlas === 1) {
						console.log('Atlas: waiting for the car to upload the mission');
					}
					else {
						var mav_response = white_rabbit.mavlink_messages.MISSION_REQUEST_LIST(white_rabbit);

						white_rabbit.send_pixhawk_command(white_rabbit, mav_response[0], mav_response[1], null);
					}

					// Start a fresh RC edge-capture session — a new logger every arm.
					white_rabbit.rc_edge_capture = white_rabbit.rc_edge_capture || { session_count: 0 };
					white_rabbit.rc_edge_capture.session_count++;
					white_rabbit.rc_edge_capture.logger = new white_rabbit.logging(white_rabbit, 'rc_edge_capture_' + white_rabbit.rc_edge_capture.session_count);
					white_rabbit.rc_edge_capture.active = true;
					console.log('RC edge capture: session ' + white_rabbit.rc_edge_capture.session_count + ' started');

					// Frames for this session live IN the same folder as its log (logger/<date>/
					// <count>/), in a subfolder named after the log itself, so the two are
					// grouped together on disk instead of living in two separate trees. Each
					// frame is named frame_<epoch ms>.jpg (unchanged) and each JSON log line now
					// carries its own epoch-ms ts (radio_commands.js) — same unit, so a frame and
					// its surrounding log lines match directly on time.
					white_rabbit.rc_edge_capture.capture_dir = path.join(
						white_rabbit.rc_edge_capture.logger.baseDir,
						'rc_edge_capture_' + white_rabbit.rc_edge_capture.session_count
					);
					send_capture_session(white_rabbit, true, white_rabbit.rc_edge_capture.capture_dir);
				}
			} else if (white_rabbit.robot_data.is_armed) {
				white_rabbit.robot_data.is_armed = false;
				console.log("Vehicle is Disarmed");

				if (white_rabbit.rc_edge_capture && white_rabbit.rc_edge_capture.active) {
					white_rabbit.rc_edge_capture.active = false;
					console.log('RC edge capture: session ' + white_rabbit.rc_edge_capture.session_count + ' stopped');
					send_capture_session(white_rabbit, false, null);
				}
			}

		}

	}
	else if (message.name == 'SYS_STATUS') {
		white_rabbit.robot_data.SYS_STATUS = message;
		white_rabbit.logs.SYS_STATUS.log(white_rabbit, JSON.stringify(message));

	}
	else if (message.name == 'STATUSTEXT') {
		white_rabbit.robot_data.STATUSTEXT = message;

		white_rabbit.logs.STATUSTEXT.log(white_rabbit, message);



	}
	else if (message.name == 'ATTITUDE') {
		white_rabbit.robot_data.ATTITUDE = message;
		white_rabbit.logs.ATTITUDE.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'VFR_HUD') {
		white_rabbit.robot_data.VFR_HUD = message;

		white_rabbit.logs.VFR_HUD.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.id == white_rabbit.mavlink.MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) {
		//NAMED_VALUE_FLOAT's own "name" field overwrites message.name, so match on id and strip the null padding
		if (message.name.replace(/\0/g, '') == white_rabbit.car.message_name) {
			white_rabbit.car.heading = message.value;
			white_rabbit.car.system_id = message.header.srcSystem;
			white_rabbit.car.last_update = Date.now();

			white_rabbit.logs.CAR_HDG.log(white_rabbit, JSON.stringify({ heading: message.value, system_id: message.header.srcSystem }));
			console.log('CAR Heading: ' + message.value + ' System ID: ' + message.header.srcSystem);
		}
	}
	else if (message.id == white_rabbit.mavlink.MAVLINK_MSG_ID_NAMED_VALUE_INT) {
		//The car's rtk_noah_ntrip: NAMED_VALUE_INT "NTRIP_EN" 1 = Noah may run his own NTRIP, 0 = off
		if (message.name.replace(/\0/g, '') == 'NTRIP_EN') {
			if (white_rabbit.car.ntrip_en !== message.value) {
				console.log('Car NTRIP_EN: ' + message.value);
			}
			white_rabbit.car.ntrip_en = message.value;
			white_rabbit.car.ntrip_en_time = Date.now();
		}

		//The car's groundstation: NAMED_VALUE_INT "ATLAS" 1 = Atlas, 0 = Mission Planner
		if (message.name.replace(/\0/g, '') == 'ATLAS') {
			if (white_rabbit.car.atlas !== message.value) {
				console.log('Car groundstation: ' + (message.value === 1 ? 'Atlas' : 'Mission Planner'));
				white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'Car groundstation: ' + (message.value === 1 ? 'Atlas' : 'Mission Planner'));
			}
			white_rabbit.car.atlas = message.value;
		}

		//Atlas mission on the Pixhawk: NAMED_VALUE_INT "MSN_RDY" waypoint count, 0 = the car's upload failed
		//The car repeats it a few times with the same time_boot_ms, so handle each one once
		if (message.name.replace(/\0/g, '') == 'MSN_RDY' && message.time_boot_ms !== white_rabbit.car.msn_rdy_time_boot_ms) {
			white_rabbit.car.msn_rdy_time_boot_ms = message.time_boot_ms;
			white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'MSN_RDY ' + message.value + ' (car time_boot_ms ' + message.time_boot_ms + ')' +
				(message.value > 0 ? ' - downloading mission' : ' - car could not upload a mission'));

			white_rabbit.mission.mission_count = 0;
			white_rabbit.mission.waypoints = [];

			if (message.value > 0) {
				console.log('Atlas: car uploaded ' + message.value + ' waypoints - downloading mission');
				white_rabbit.mission.atlas_mission_ready = true;

				var mission_request = white_rabbit.mavlink_messages.MISSION_REQUEST_LIST(white_rabbit);
				white_rabbit.send_pixhawk_command(white_rabbit, mission_request[0], mission_request[1], null);
			}
			else {
				console.log('Atlas: car could not upload a mission - no mission on Noah');
				white_rabbit.mission.atlas_mission_ready = false;
				if (white_rabbit.voice) white_rabbit.voice.say('No mission from Atlas.', true);
			}
		}
	}
	else if (message.id == white_rabbit.mavlink.MAVLINK_MSG_ID_TUNNEL) {
		//The car's whole Atlas dispatch JSON (semantic_type, heading_degrees), chunked over TUNNEL
		white_rabbit.receive_dispatch_json(white_rabbit, message);
	}
	else if (message.name == 'GLOBAL_POSITION_INT') {
		white_rabbit.robot_data.GLOBAL_POSITION_INT = message;
		white_rabbit.altitude.relative_alt_meters = white_rabbit.robot_data.GLOBAL_POSITION_INT.relative_alt / 1000;
		white_rabbit.altitude.msl_alt_meters = white_rabbit.robot_data.GLOBAL_POSITION_INT.alt / 1000;
		//robot_latitude/longitude come from GPS_RAW_INT, not the EKF -- magnetic interference corrupts the EKF position

		white_rabbit.logs.GLOBAL_POSITION_INT.log(white_rabbit, JSON.stringify(message));



	}
	else if (message.name == 'SERVO_OUTPUT_RAW') {
		//console.log('SERVO_OUTPUT_RAW Message Received', message);
		white_rabbit.robot_data.SERVO_OUTPUT_RAW = message;
		white_rabbit.logs.SERVO_OUTPUT_RAW.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'LOCAL_POSITION_NED') {
		white_rabbit.robot_data.LOCAL_POSITION_NED = message;
		white_rabbit.logs.LOCAL_POSITION_NED.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'ATTITUDE_QUATERNION') {
		white_rabbit.robot_data.ATTITUDE_QUATERNION = message;
		white_rabbit.logs.ATTITUDE_QUATERNION.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'HIGHRES_IMU') {
		white_rabbit.robot_data.HIGHRES_IMU = message;
		white_rabbit.logs.HIGHRES_IMU.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'GPS_RAW_INT') {
		message.time = Date.now();
		white_rabbit.robot_data.GPS_RAW_INT = message;

		//Raw Here4 fix (antenna position, RTK-corrected). fix_type: 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed
		//The antenna sits on Noah's front; robot_latitude/longitude are Noah's center, recomputed
		//from the untouched antenna fix every time so the offset can never stack.
		if (white_rabbit.robot_data.GPS_RAW_INT.fix_type >= 3) {
			white_rabbit.robot_data.gps_antenna_latitude = parseFloat(white_rabbit.robot_data.GPS_RAW_INT.lat) / 10000000;
			white_rabbit.robot_data.gps_antenna_longitude = parseFloat(white_rabbit.robot_data.GPS_RAW_INT.lon) / 10000000;

			var center = white_rabbit.coordinates_offset(
				white_rabbit.nav_tuning.gps_forward_offset_m,
				white_rabbit.robot_data.gps_antenna_latitude,
				white_rabbit.robot_data.gps_antenna_longitude,
				white_rabbit.get_heading(white_rabbit) + 180);
			white_rabbit.robot_data.robot_latitude = center[0];
			white_rabbit.robot_data.robot_longitude = center[1];
		}

		white_rabbit.logs.GPS_RAW_INT.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'PING') {
		white_rabbit.robot_data.PING = message;
		white_rabbit.logs.PING.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'SYSTEM_TIME') {
		white_rabbit.robot_data.SYSTEM_TIME = message;
		white_rabbit.logs.SYSTEM_TIME.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'MISSION_CURRENT') {
		//console.log('pixhawk_message_handler: MISSION_CURRENT - ', message);
		white_rabbit.robot_data.MISSION_CURRENT = message;
		white_rabbit.logs.MISSION_CURRENT.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'COMMAND_ACK') {
		white_rabbit.logs.COMMAND_ACK.log(white_rabbit, JSON.stringify(message));
		//console.log(message);

		white_rabbit.robot_data.COMMAND_ACK = message;

		if (message.command == 400) {
			if (message.result == 0) {
				console.log('Drone Disarmed - Reset White_rabbit');


			}
			else {

				white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'Failed to Disarm robot');

			}
		}

	}
	else if (message.name == 'PARAM_ACK') {
		console.log('pixhawk_message_handler: PARAM_ACK - ', message);

		white_rabbit.logs.PARAM_ACK.log(white_rabbit, JSON.stringify(message));
		white_rabbit.robot_data.PARAM_ACK = message;
	}
	else if (message.name == 'MISSION_ACK') {
		console.log('pixhawk_message_handler: MISSION_ACK - ', message);
		white_rabbit.logs.MISSION_ACK.log(white_rabbit, JSON.stringify(message));
		white_rabbit.robot_data.MISSION_ACK = message;

	}
	else if (message.name == 'MISSION_COUNT') {

		//download mission...............

		if (white_rabbit.mission.mission_count != message.count) {
			//console.log('pixhawk_message_handler: MISSION_COUNT - ', message.count);
			white_rabbit.logs.MISSION_COUNT.log(white_rabbit, JSON.stringify(message));

			white_rabbit.mission.mission_count = message.count;
			white_rabbit.download_mission(white_rabbit, white_rabbit.mission.mission_count);

		}

	}
	else if (message.name == 'MISSION_REQUEST') {
		console.log('pixhawk_message_handler: MISSION_REQUEST - ', message);
		white_rabbit.logs.MISSION_REQUEST.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'MISSION_ITEM_REACHED') {


		white_rabbit.logs.MISSION_ITEM_REACHED.log(white_rabbit, JSON.stringify(message));
		white_rabbit.mission_item_reached(white_rabbit, message);


	}
	else if (message.name == 'MISSION_ITEM_INT') {
		//console.log('pixhawk_message_handler: MISSION_ITEM_INT - ', message);
		white_rabbit.mission_item_array(white_rabbit, message);

	}
	else if (message.name == 'PARAM_VALUE') {
		white_rabbit.robot_data.PARAM_VALUE = message;
		white_rabbit.logs.PARAM_VALUE.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'RAW_IMU') {
		white_rabbit.logs.RAW_IMU.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'SCALED_PRESSURE') {
		white_rabbit.logs.SCALED_PRESSURE.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'HWSTATUS') {
		white_rabbit.logs.HWSTATUS.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'AHRS') {
		white_rabbit.logs.AHRS.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'NAV_CONTROLLER_OUTPUT') {
		white_rabbit.logs.NAV_CONTROLLER_OUTPUT.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'MEMINFO') {
		white_rabbit.logs.MEMINFO.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'RC_CHANNELS_RAW') {
		white_rabbit.logs.RC_CHANNELS_RAW.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'SENSOR_OFFSETS') {
		white_rabbit.logs.SENSOR_OFFSETS.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'TERRAIN_REPORT') {
		white_rabbit.logs.TERRAIN_REPORT.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'TERRAIN_REQUEST') {
		white_rabbit.logs.TERRAIN_REQUEST.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'VIBRATION') {
		white_rabbit.logs.VIBRATION.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'SCALED_IMU2') {
		white_rabbit.logs.SCALED_IMU2.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'TIMESYNC') {
		white_rabbit.logs.TIMESYNC.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'RC_CHANNELS') {
		white_rabbit.logs.RC_CHANNELS.log(white_rabbit, JSON.stringify(message));

		white_rabbit.radio_commands(white_rabbit, message);
	}
	else if (message.name == 'POWER_STATUS') {
		white_rabbit.logs.POWER_STATUS.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'BATTERY_STATUS') {
		white_rabbit.logs.BATTERY_STATUS.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'HOME_POSITION') {
		white_rabbit.logs.HOME_POSITION.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'GPS_GLOBAL_ORIGIN') {
		white_rabbit.logs.TERRAIN_REPORT.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'POSITION_TARGET_GLOBAL_INT') {
		white_rabbit.logs.POSITION_TARGET_GLOBAL_INT.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'SCALED_PRESSURE2') {
		white_rabbit.logs.SCALED_PRESSURE2.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'SCALED_IMU3') {
		white_rabbit.logs.SCALED_IMU3.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'RADIO_STATUS') {
		white_rabbit.logs.RADIO_STATUS.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'AUTOPILOT_VERSION') {
		white_rabbit.logs.AUTOPILOT_VERSION.log(white_rabbit, JSON.stringify(message));
	}
	else if (message.name == 'RANGEFINDER') {


		white_rabbit.robot_data.RANGEFINDER = message;
		white_rabbit.logs.RANGEFINDER.log(white_rabbit, JSON.stringify(message));


	}
	else if (message.name == 'DISTANCE_SENSOR') {
		white_rabbit.robot_data.DISTANCE_SENSOR = message;
		white_rabbit.logs.DISTANCE_SENSOR.log(white_rabbit, JSON.stringify(message));



	}
	else if (message.name == 'MANUAL_CONTROL') {
		console.log('MANUAL_CONTROL Message Received:', message);


	}
	else if (message.name == 'GPS_INPUT') {
		console.log(message);
	}
	else if (message.name == 'RC_CHANNELS_SCALED') {

	}
	else if (message.name == 'AHRS2') {

	}
	else if (message.name == 'EKF_STATUS_REPORT') {

	}
	else if (message.name == 'EXTENDED_SYS_STATE') {

	}
	else if (message.name == 'GPS_RTCM_DATA') {

	}
	else if (!message.name) {

	}
	else {
		console.log('pixhawk_message_handler: Unknown Mavlink Message - ' + message.name);
		white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'Unknown Mavlink Message - ' + message.name);
	}


};


module.exports = pixhawk_message_handler;