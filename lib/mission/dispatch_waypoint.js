//Name a downloaded mission waypoint from the Atlas dispatch (receive_dispatch_json.js):
//  semantic_type  'navigation' | 'sidewalk_entrance' | 'delivery_point' (null without a matching dispatch)
//  heading_deg    the sidewalk's heading at a sidewalk_entrance, degrees clockwise from north (null otherwise)
//
//The car uploads [home, dispatch waypoints sorted by sequence...], so Pixhawk seq n is dispatch waypoint n - 1.
//The dispatch must sit on the same spot as the Pixhawk's waypoint - a dispatch from another house names nothing.
var MATCH_DISTANCE_M = 0.5;

var dispatch_waypoint = function (white_rabbit, waypoint) {
	waypoint.semantic_type = null;
	waypoint.heading_deg = null;

	if (waypoint.seq < 1 || !white_rabbit.mission.dispatch || !white_rabbit.mission.dispatch.payload ||
		!Array.isArray(white_rabbit.mission.dispatch.payload.waypoints)) {
		return waypoint;
	}

	var atlas_wp = white_rabbit.mission.dispatch.payload.waypoints.slice().sort(function (a, b) {
		return a.sequence - b.sequence;
	})[waypoint.seq - 1];

	if (!atlas_wp || white_rabbit.gps_distance(waypoint.lat, waypoint.lng, Number(atlas_wp.latitude), Number(atlas_wp.longitude)) * 1000 > MATCH_DISTANCE_M) {
		return waypoint;
	}

	waypoint.semantic_type = atlas_wp.semantic_type || null;
	waypoint.heading_deg = typeof atlas_wp.heading_degrees === 'number' && isFinite(atlas_wp.heading_degrees)
		? (atlas_wp.heading_degrees % 360 + 360) % 360
		: null;
	return waypoint;
};


module.exports = dispatch_waypoint;
