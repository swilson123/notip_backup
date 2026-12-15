var mission_item_array = function (white_rabbit, message) {

	//MISSION_ITEM_INT: lat/lon are int 1e-7 deg - full RTK precision
	//Atlas: the dispatch JSON names it (semantic_type) and gives the sidewalk heading (heading_deg)
	white_rabbit.mission.waypoints.push(white_rabbit.dispatch_waypoint(white_rabbit, {
		seq: message.seq,
		lat: message.x / 10000000,
		lng: message.y / 10000000,
		reached: false
	}));

	if (message.seq == white_rabbit.mission.mission_count - 1) {
		console.log("mission_item_array: Waypoints downloaded: ", white_rabbit.mission.waypoints);

		//Item 0 is home - say only the real waypoints
		var waypoint_count = white_rabbit.mission.mission_count - 1;
		var announcement = 'Mission received. ' + waypoint_count + (waypoint_count == 1 ? ' waypoint.' : ' waypoints.');

		//Atlas: name the dispatch - its address and when Atlas created it - so you can hear it's the newest JSON.
		//Only when the dispatch matched these waypoints (dispatch_waypoint named them), never a stale one.
		if (white_rabbit.mission.waypoints.some(function (wp) { return wp.semantic_type; })) {
			var created = new Date(white_rabbit.mission.dispatch.created_at || white_rabbit.mission.dispatch.payload.dispatched_at);
			announcement += ' ' + (white_rabbit.mission.dispatch.payload.address || 'No address') + '.';
			if (!isNaN(created.getTime())) {
				announcement += ' Created ' + created.toLocaleString('en-US', { month: 'long', day: 'numeric' }) + ' at ' +
					created.toLocaleString('en-US', { hour: 'numeric', minute: '2-digit' }) + '.';
			}
		}

		console.log('mission_item_array: ' + announcement);
		if (white_rabbit.voice) white_rabbit.voice.say(announcement);

	}


};


module.exports = mission_item_array;