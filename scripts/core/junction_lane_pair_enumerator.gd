class_name JunctionLanePairEnumerator
extends RefCounted

## Read-only enumeration of every incoming/outgoing lane pair belonging to
## different approaches at one classified junction. This first stage builds
## lane/approach metadata and virtual-path span mappings only; it does not run
## geometric intersections, choose boundaries, or mutate the road graph.

const DEFAULT_MAX_CHAIN_SEGMENTS: int = 256

## Returns one descriptor per physical approach, all directional lane
## descriptors, and the full Cartesian set of incoming/outgoing pairs except
## pairs whose two lanes belong to the same approach.
##
## A VirtualRoadPath begins at the physical junction port and travels outward.
## Therefore F in the path-oriented lane layout is an outgoing lane and B is
## an incoming lane. `path_segments` maps each virtual chain entry back to its
## native source lane index and native signed offset for later Bezier-span work.
static func enumerate(
		node: RoadNode,
		max_chain_segments: int = DEFAULT_MAX_CHAIN_SEGMENTS) -> Dictionary:
	if not is_instance_valid(node):
		return _invalid_result("junction_node_is_invalid")

	var classification: Dictionary = JunctionInteractionDetector.classify_node(node)
	if not bool(classification.get("valid", false)):
		return _invalid_result("junction_classification_failed", classification)
	if str(classification.get("classification", "")) == "indeterminate":
		return _invalid_result("junction_classification_indeterminate", classification)
	if not bool(classification.get("is_junction", false)):
		return {
			"valid": true,
			"is_junction": false,
			"status": "not_a_junction",
			"classification": str(classification.get("classification", "not_a_junction")),
			"reason": str(classification.get("reason", "node_is_not_a_junction")),
			"node": node,
			"node_id": node.id,
			"approaches": [],
			"incoming_lanes": [],
			"outgoing_lanes": [],
			"lane_pairs": [],
			"pair_count": 0,
		}

	var connection_result: Dictionary = _collect_valid_connections(node)
	if not bool(connection_result.get("valid", false)):
		return _invalid_result(
			str(connection_result.get("reason", "invalid_junction_connections")),
			classification)

	var connections: Array[Dictionary] = connection_result["connections"]
	var approaches: Array[Dictionary] = []
	var incoming_lanes: Array[Dictionary] = []
	var outgoing_lanes: Array[Dictionary] = []
	var safe_max_segments: int = maxi(1, max_chain_segments)

	for connection in connections:
		var segment: RoadSegment = connection["segment"]
		var is_start: bool = bool(connection["is_start"])
		var path: VirtualRoadPath = VirtualRoadPath.build(
			segment, is_start, safe_max_segments)
		if path == null or not path.is_valid:
			return _invalid_result(
				"virtual_approach_path_invalid:%s" % str(path.stop_reason if path != null else "null_path"),
				classification)

		var path_entries: Array[Dictionary] = path.get_entries()
		if path_entries.is_empty():
			return _invalid_result("virtual_approach_has_no_segment_entries", classification)

		var first_segment: RoadSegment = path_entries[0]["segment"]
		var first_from_is_start: bool = bool(path_entries[0]["from_is_start"])
		var first_layout: LaneLayout = first_segment.road_type.layout()
		var oriented_layout: String = _oriented_lane_layout(
			first_layout.as_string(), first_from_is_start)
		var approach_id: String = _make_approach_id(node, segment, is_start)
		var approach_lanes: Array[Dictionary] = []

		for path_lane_index in range(oriented_layout.length()):
			var path_lane_direction: String = oriented_layout.substr(path_lane_index, 1)
			if path_lane_direction != "F" and path_lane_direction != "B":
				return _invalid_result("oriented_lane_layout_contains_invalid_direction", classification)

			var lane_segments_result: Dictionary = _build_lane_segment_records(
				path_entries, path_lane_index, first_layout.size(), path_lane_direction)
			if not bool(lane_segments_result.get("valid", false)):
				return _invalid_result(
					str(lane_segments_result.get("reason", "lane_chain_mapping_failed")),
					classification)

			var first_segment_record: Dictionary = lane_segments_result["segments"][0]
			var lane_role: String = "outgoing" if path_lane_direction == "F" else "incoming"
			var lane_id: String = "%s:lane:%d" % [approach_id, path_lane_index]
			var lane_descriptor: Dictionary = {
				"lane_id": lane_id,
				"approach_id": approach_id,
				"movement_role": lane_role,
				"path_lane_index": path_lane_index,
				"source_lane_index": int(first_segment_record["source_lane_index"]),
				"source_lane_direction": str(first_segment_record["source_lane_direction"]),
				"path_lane_direction": path_lane_direction,
				"native_lateral_offset_m": float(first_segment_record["native_lateral_offset_m"]),
				"path_lateral_offset_m": float(first_segment_record["path_lateral_offset_m"]),
				"path": path,
				"path_total_length_m": path.total_length,
				"path_segments": lane_segments_result["segments"],
			}
			approach_lanes.append(lane_descriptor)
			if lane_role == "incoming":
				incoming_lanes.append(lane_descriptor)
			else:
				outgoing_lanes.append(lane_descriptor)

		var outward_tangent: Vector3 = segment.get_endpoint_outward_tangent(is_start)
		approaches.append({
			"approach_id": approach_id,
			"segment": segment,
			"segment_uid": segment.uid,
			"endpoint_is_start": is_start,
			"physical_port": segment.get_endpoint_position(is_start),
			"outward_tangent": outward_tangent,
			"path": path,
			"path_total_length_m": path.total_length,
			"path_stop_reason": path.stop_reason,
			"path_segment_count": path.get_segment_count(),
			"oriented_lane_layout": oriented_layout,
			"lanes": approach_lanes,
		})

	var lane_pairs: Array[Dictionary] = []
	for incoming_lane in incoming_lanes:
		for outgoing_lane in outgoing_lanes:
			var incoming_approach_id: String = str(incoming_lane["approach_id"])
			var outgoing_approach_id: String = str(outgoing_lane["approach_id"])
			if incoming_approach_id == outgoing_approach_id:
				continue
			var pair_index: int = lane_pairs.size()
			lane_pairs.append({
				"pair_id": "lane_pair_%d" % pair_index,
				"pair_index": pair_index,
				"incoming_lane": incoming_lane,
				"outgoing_lane": outgoing_lane,
				"incoming_approach_id": incoming_approach_id,
				"outgoing_approach_id": outgoing_approach_id,
				"incoming_lane_id": str(incoming_lane["lane_id"]),
				"outgoing_lane_id": str(outgoing_lane["lane_id"]),
			})

	return {
		"valid": true,
		"is_junction": true,
		"status": "enumerated" if not lane_pairs.is_empty() else "no_lane_pairs",
		"classification": str(classification.get("classification", "junction")),
		"reason": str(classification.get("reason", "")),
		"node": node,
		"node_id": node.id,
		"approaches": approaches,
		"incoming_lanes": incoming_lanes,
		"outgoing_lanes": outgoing_lanes,
		"lane_pairs": lane_pairs,
		"approach_count": approaches.size(),
		"incoming_lane_count": incoming_lanes.size(),
		"outgoing_lane_count": outgoing_lanes.size(),
		"pair_count": lane_pairs.size(),
		"is_read_only": true,
	}


static func _collect_valid_connections(node: RoadNode) -> Dictionary:
	var connections: Array[Dictionary] = []
	var seen: Dictionary = {}
	for connection_value in node.segment_ends:
		if not (connection_value is Dictionary):
			return {"valid": false, "reason": "node_has_non_dictionary_connection"}
		var connection: Dictionary = connection_value
		if not connection.has("segment") or not connection.has("is_start"):
			return {"valid": false, "reason": "connection_is_missing_required_fields"}
		var segment_value: Variant = connection["segment"]
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			return {"valid": false, "reason": "connection_segment_is_invalid"}
		var segment: RoadSegment = segment_value
		if typeof(connection["is_start"]) != TYPE_BOOL:
			return {"valid": false, "reason": "connection_endpoint_flag_is_not_boolean"}
		var is_start: bool = bool(connection["is_start"])
		var registered_node: RoadNode = segment.start_node if is_start else segment.end_node
		if registered_node != node:
			return {"valid": false, "reason": "connection_endpoint_does_not_reference_junction"}
		if segment.curve == null or segment.curve.point_count < 2:
			return {"valid": false, "reason": "connection_segment_curve_is_invalid"}
		if segment.road_type == null or segment.road_type.layout().size() == 0:
			return {"valid": false, "reason": "connection_segment_has_no_lane_layout"}

		var key: String = "%d:%s" % [segment.get_instance_id(), "start" if is_start else "end"]
		if seen.has(key):
			return {"valid": false, "reason": "duplicate_segment_endpoint_registration"}
		seen[key] = true
		connections.append({
			"segment": segment,
			"is_start": is_start,
			"sort_uid": segment.uid,
			"instance_id": segment.get_instance_id(),
		})

	connections.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		var a_uid: int = int(a["sort_uid"])
		var b_uid: int = int(b["sort_uid"])
		if a_uid != b_uid:
			if a_uid == 0:
				return false
			if b_uid == 0:
				return true
			return a_uid < b_uid
		return int(a["instance_id"]) < int(b["instance_id"])
	)
	return {"valid": true, "connections": connections}


static func _build_lane_segment_records(
		path_entries: Array[Dictionary],
		path_lane_index: int,
		lane_count: int,
		expected_path_direction: String) -> Dictionary:
	var result: Array[Dictionary] = []
	for entry in path_entries:
		var segment_value: Variant = entry.get("segment")
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			return {"valid": false, "reason": "virtual_path_contains_invalid_segment"}
		var segment: RoadSegment = segment_value
		if segment.road_type == null or segment.curve == null:
			return {"valid": false, "reason": "virtual_path_segment_is_missing_geometry_or_profile"}

		var follows_native_direction: bool = bool(entry.get("from_is_start", false))
		var source_lane_index: int = path_lane_index if follows_native_direction \
			else lane_count - 1 - path_lane_index
		var source_layout: LaneLayout = segment.road_type.layout()
		if source_lane_index < 0 or source_lane_index >= source_layout.size():
			return {"valid": false, "reason": "virtual_path_lane_index_out_of_range"}

		var source_lane_direction: String = source_layout.lanes[source_lane_index]
		var path_lane_direction: String = source_lane_direction if follows_native_direction \
			else _flip_direction(source_lane_direction)
		if path_lane_direction != expected_path_direction:
			return {"valid": false, "reason": "virtual_path_lane_order_changed_across_chain"}

		var native_offset: float = segment.road_type.lane_right_offset(source_lane_index)
		var lateral_sign: float = 1.0 if follows_native_direction else -1.0
		var path_offset: float = native_offset * lateral_sign
		result.append({
			"segment": segment,
			"segment_uid": segment.uid,
			"curve": segment.curve,
			"segment_from_is_start": follows_native_direction,
			"source_lane_index": source_lane_index,
			"source_lane_direction": source_lane_direction,
			"path_lane_direction": path_lane_direction,
			"native_lateral_offset_m": native_offset,
			"native_lateral_offset_sign": lateral_sign,
			"path_lateral_offset_m": path_offset,
			"path_start_distance_m": float(entry.get("start_distance", 0.0)),
			"path_end_distance_m": float(entry.get("end_distance", 0.0)),
			"segment_length_m": float(entry.get("length", 0.0)),
			"span_count": maxi(0, segment.curve.point_count - 1),
		})

	return {"valid": true, "segments": result}


static func _oriented_lane_layout(source_layout: String, follows_native_direction: bool) -> String:
	if follows_native_direction:
		return source_layout
	var reversed_layout: String = ""
	for index in range(source_layout.length() - 1, -1, -1):
		reversed_layout += _flip_direction(source_layout.substr(index, 1))
	return reversed_layout


static func _flip_direction(direction: String) -> String:
	if direction == "F":
		return "B"
	if direction == "B":
		return "F"
	return ""


static func _make_approach_id(node: RoadNode, segment: RoadSegment, is_start: bool) -> String:
	var identity: int = segment.uid if segment.uid != 0 else segment.get_instance_id()
	return "node_%d_segment_%d_%s" % [node.id, identity, "start" if is_start else "end"]


static func _invalid_result(reason: String, classification: Dictionary = {}) -> Dictionary:
	return {
		"valid": false,
		"is_junction": bool(classification.get("is_junction", false)),
		"status": "invalid_input",
		"reason": reason,
		"classification": str(classification.get("classification", "")),
		"node_id": int(classification.get("node_id", -1)),
	}
