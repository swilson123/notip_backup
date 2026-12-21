//The whole Atlas dispatch JSON from notip_car, over MAVLink TUNNEL (id 385) through the Pixhawk.
//The Pixhawk mission only holds lat/lon - the dispatch also names each waypoint (semantic_type) and gives the
//sidewalk's heading at the sidewalk entrance (heading_degrees). Protocol: notip_car lib/atlas/send_dispatch_json_to_noah.js
//
//DATA  car -> Pi, payload_type 32800, one TUNNEL per chunk:
//  byte 0     protocol version (1)
//  byte 1     transfer id (a new id means drop any partial transfer)
//  byte 2     chunk index (0 .. count-1)
//  byte 3     chunk count
//  bytes 4-5  total JSON length in bytes, uint16 little endian
//  bytes 6-9  CRC-32 (zlib/IEEE) of the whole JSON, uint32 little endian
//  bytes 10.. the JSON (UTF-8), in order
//
//ACK   Pi -> car, payload_type 32801: version, transfer id, status (0 = good, 1 = CRC or JSON bad - the car sends again)
//
//The car sends MSN_RDY only after our good ACK, so the dispatch is always here before the mission download starts.
//
//The link through the Pixhawk loses TUNNELs both ways (logger/2026-12-21: transfers that never finished, and good
//ACKs the car never heard). So chunks are pooled by CONTENT (length + CRC), not by transfer id - the car's retry
//under a new id fills in what the last try missed instead of starting over - and a good ACK is said more than once.

var PAYLOAD_TYPE_DATA = 32800;
var PAYLOAD_TYPE_ACK = 32801;
var PROTOCOL_VERSION = 1;
var HEADER_LENGTH = 10;
var ACK_STATUS_OK = 0;
var ACK_STATUS_BAD = 1;
var ACK_OK_REPEATS = 3;		//a good ACK goes out this many times...
var ACK_OK_SPACING_MS = 300;	//...this far apart, so one lost TUNNEL does not cost the whole arm

var crc_table = null;

var crc32 = function (buf) {
	if (!crc_table) {
		crc_table = [];
		for (var n = 0; n < 256; n++) {
			var c = n;
			for (var k = 0; k < 8; k++) {
				c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1;
			}
			crc_table[n] = c >>> 0;
		}
	}
	var crc = 0xFFFFFFFF;
	for (var i = 0; i < buf.length; i++) {
		crc = crc_table[(crc ^ buf[i]) & 0xFF] ^ (crc >>> 8);
	}
	return (crc ^ 0xFFFFFFFF) >>> 0;
};

//Answer the car that sent the chunk
var send_ack = function (white_rabbit, message, transfer_id, status) {
	var ack = Buffer.from([PROTOCOL_VERSION, transfer_id, status]);
	var request = new white_rabbit.mavlink.messages.tunnel(message.header.srcSystem, message.header.srcComponent, PAYLOAD_TYPE_ACK,
		ack.length, ack.toString('latin1'));	//jspack packs the payload from a string, one char per byte
	white_rabbit.send_pixhawk_command(white_rabbit, 'TUNNEL dispatch JSON ACK ' + transfer_id + ' status ' + status, request, null);
};

//The good ACK, said ACK_OK_REPEATS times - the car only needs to hear one
var send_ack_ok = function (white_rabbit, message, transfer_id) {
	for (var i = 0; i < ACK_OK_REPEATS; i++) {
		setTimeout(send_ack, i * ACK_OK_SPACING_MS, white_rabbit, message, transfer_id, ACK_STATUS_OK);
	}
};

var receive_dispatch_json = function (white_rabbit, message) {
	if (message.payload_type !== PAYLOAD_TYPE_DATA) {
		return;
	}
	if ((message.target_system !== 0 && message.target_system !== white_rabbit.pixhawk_port.sourceSystem) ||
		(message.target_component !== 0 && message.target_component !== white_rabbit.pixhawk_port.sourceComponent)) {
		return;
	}

	//Decoding leaves the raw MAVLink payload in message.payload: payload_type(2) target_system target_component payload_length then the data
	var chunk = Buffer.from(message.payload).slice(5, 5 + message.payload_length);
	if (chunk.length <= HEADER_LENGTH || chunk[0] !== PROTOCOL_VERSION) {
		return;
	}

	var transfer_id = chunk[1];
	var index = chunk[2];
	var count = chunk[3];
	var length = chunk.readUInt16LE(4);
	var crc = chunk.readUInt32LE(6);
	if (count === 0 || index >= count) {
		return;
	}

	//Chunks pool by content: the same length and CRC is the same JSON, whatever transfer id the car put on it
	var content_key = length + ':' + crc;

	//Accepted is the id AND its content - the car's id restarts at 1 when it reboots, a new dispatch must never look old
	var key = transfer_id + ':' + content_key;

	//Already have this one: the car missed our ACK, say it again
	if (key === white_rabbit.dispatch_json.done_key) {
		white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'dispatch JSON chunk ' + transfer_id + ' ' + (index + 1) + '/' + count + ' again - car missed our ACK');
		send_ack(white_rabbit, message, transfer_id, ACK_STATUS_OK);
		return;
	}

	if (content_key !== white_rabbit.dispatch_json.key || white_rabbit.dispatch_json.chunks.length !== count) {
		white_rabbit.dispatch_json.key = content_key;
		white_rabbit.dispatch_json.chunks = new Array(count);
		white_rabbit.dispatch_json.received = 0;
	}

	if (!white_rabbit.dispatch_json.chunks[index]) {
		white_rabbit.dispatch_json.chunks[index] = chunk.slice(HEADER_LENGTH);
		white_rabbit.dispatch_json.received++;
	}
	white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'dispatch JSON chunk ' + transfer_id + ' ' + (index + 1) + '/' + count +
		' (' + white_rabbit.dispatch_json.received + '/' + count + ' held, ' + length + ' bytes)');
	if (white_rabbit.dispatch_json.received < count) {
		return;
	}

	//Every chunk is in. The pool stays: a retry of this same JSON under a new id completes on its first chunk
	var data = Buffer.concat(white_rabbit.dispatch_json.chunks);

	var dispatch = null;
	if (data.length === length && crc32(data) === crc) {
		try {
			dispatch = JSON.parse(data.toString('utf8'));
		}
		catch (e) {
			dispatch = null;
		}
	}

	if (!dispatch || !dispatch.payload || !Array.isArray(dispatch.payload.waypoints)) {
		console.log('Atlas: dispatch JSON transfer ' + transfer_id + ' arrived bad (' + data.length + '/' + length + ' bytes) - asking the car again');
		white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'dispatch JSON transfer ' + transfer_id + ' bad - CRC, length or JSON');
		//A bad pool must not poison the retry - start it clean
		white_rabbit.dispatch_json.key = null;
		white_rabbit.dispatch_json.chunks = null;
		white_rabbit.dispatch_json.received = 0;
		send_ack(white_rabbit, message, transfer_id, ACK_STATUS_BAD);
		return;
	}

	white_rabbit.dispatch_json.done_key = key;
	white_rabbit.mission.dispatch = dispatch;
	console.log('Atlas: dispatch ' + dispatch.dispatch_id + ' received - ' + dispatch.payload.waypoints.length + ' waypoints for ' + dispatch.payload.address);
	white_rabbit.logs.pixhawk_message_handler.log(white_rabbit, 'dispatch JSON transfer ' + transfer_id + ' complete: ' + data.toString('utf8'));
	send_ack_ok(white_rabbit, message, transfer_id);

	//Normally the mission download comes after this, but if waypoints are already here, name them now
	for (var i = 0; i < white_rabbit.mission.waypoints.length; i++) {
		white_rabbit.dispatch_waypoint(white_rabbit, white_rabbit.mission.waypoints[i]);
	}
};

receive_dispatch_json.crc32 = crc32;
receive_dispatch_json.PAYLOAD_TYPE_DATA = PAYLOAD_TYPE_DATA;
receive_dispatch_json.PAYLOAD_TYPE_ACK = PAYLOAD_TYPE_ACK;


module.exports = receive_dispatch_json;
