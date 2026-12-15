// True when waypoint `seq` is a sidewalk-gate marker. An Atlas mission names it:
// semantic_type 'sidewalk_entrance'. A Mission Planner mission (no names) uses a close pair:
// this waypoint sits within nav_tuning.sidewalk_gate_pair_distance_m of an adjacent
// waypoint. Placing two waypoints right next to each other (same arrival bubble) at
// the road↔sidewalk boundary is the gate, with no physical turn required.
// The same pair opens the gate outbound (run_mission) and closes it on the return
// (follow_the_yellow_brick_road).
var is_sidewalk_gate_waypoint = function (white_rabbit, seq) {
    if (!white_rabbit.mission || !Array.isArray(white_rabbit.mission.waypoints)) return false;

    let find = function (s) {
        for (let i = 0; i < white_rabbit.mission.waypoints.length; i++) {
            let wp = white_rabbit.mission.waypoints[i];
            if (wp.seq === s && wp.lat && wp.lng) return wp;
        }
        return null;
    };
    let here = find(seq);
    if (!here) return false;
    // Atlas names the sidewalk entrance outright (dispatch_waypoint.js) — trust the name, not the spacing.
    // Once any waypoint is named the whole mission came from Atlas: home (seq 0, unnamed) is a copy of
    // waypoint 1, so the close-pair rule would wrongly call it a gate.
    if (white_rabbit.mission.waypoints.some(function (wp) { return wp.semantic_type; })) {
        return here.semantic_type === 'sidewalk_entrance';
    }

    let pair_m = (white_rabbit.nav_tuning && typeof white_rabbit.nav_tuning.sidewalk_gate_pair_distance_m === 'number')
        ? white_rabbit.nav_tuning.sidewalk_gate_pair_distance_m : 1.0;
    if (pair_m <= 0) return false;
    let prev = find(seq - 1), next = find(seq + 1);
    if (prev && white_rabbit.gps_distance(here.lat, here.lng, prev.lat, prev.lng) * 1000 <= pair_m) return true;
    if (next && white_rabbit.gps_distance(here.lat, here.lng, next.lat, next.lng) * 1000 <= pair_m) return true;
    return false;
};
module.exports = is_sidewalk_gate_waypoint;
