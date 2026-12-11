class_name VirtualRoadPath
extends RefCounted

## Read-only, calculation-only view of connected road segments as one continuous
## path. The graph and source Curve3D resources are never modified.
##
## Build from the segment endpoint nearest the junction and follow away from that
## endpoint. Compatible ordinary degree-two waypoints are crossed virtually.
## Distances and samples use CurveMath's true 3D arc-length convention.
## A built path is a geometry snapshot: rebuild it after source curves or graph
## connections change.

const MAX_CHAIN_SEGMENTS: int = 256
const DISTANCE_EPSILON: float = 0.000001
const PROFILE_FLOAT_TOLERANCE: float = 0.001

var _entries: Array[Dictionary] = []
var total_length: float = 0.0
var is_valid: bool = false
var stop_reason: String = "not_built"
var stop_node: RoadNode = null


## Creates a path beginning at the selected physical endpoint of `first_segment`.
## `from_is_start = true` traverses start -> end; false traverses end -> start.
## A valid one-segment path is returned when its far endpoint is not chainable.
static func build(
		first_segment: RoadSegment,
		from_is_start: bool,
		max_segments: int = MAX_CHAIN_SEGMENTS) -> VirtualRoadPath:
	var path := VirtualRoadPath.new()
	path._build(first_segment, from_is_start, maxi(1, max_segments))
	return path


func get_segment_count() -> int:
	return _entries.size()


## Returns shallow copies of the entry dictionaries. Segment references are shared,
## but changing the returned array/dictionaries does not alter this path.
func get_entries() -> Array[Dictionary]:
	var copied: Array[Dictionary] = []
	for entry in _entries:
		copied.append(entry.duplicate())
	return copied


func get_segments() -> Array[RoadSegment]:
	var result: Array[RoadSegment] = []
	for entry in _entries:
		var segment: RoadSegment = entry["segment"]
		result.append(segment)
	return result


## Samples the virtual path at true 3D arc-length distance from its origin.
## At an internal waypoint station the next segment is selected (right-continuous
## evaluation); at the total length the final segment endpoint is selected.
## Returned `segment_distance` is native CurveMath distance from that segment's
## Curve3D start, while `traversal_distance` is measured in path travel direction.
func sample_at_distance(distance: float) -> Dictionary:
	if not is_valid or _entries.is_empty():
		return _invalid_sample("path_is_not_valid")

	var safe_distance: float = clampf(distance, 0.0, total_length)
	var selected_index: int = _find_entry_for_distance(safe_distance)
	if selected_index < 0:
		return _invalid_sample("path_entry_not_found")

	var entry: Dictionary = _entries[selected_index]
	var segment: RoadSegment = entry["segment"]
	var follows_native_direction: bool = bool(entry["from_is_start"])
	var segment_length: float = float(entry["length"])
	var traversal_distance: float = clampf(
		safe_distance - float(entry["start_distance"]), 0.0, segment_length)
	var native_distance: float = traversal_distance if follows_native_direction \
		else segment_length - traversal_distance

	var source_sample: Dictionary = CurveMath.sample_at_distance(segment.curve, native_distance)
	if not bool(source_sample.get("valid", false)):
		return _invalid_sample("curve_sample_failed:%s" % str(source_sample.get("reason", "unknown")))

	var position: Vector3 = source_sample["position"]
	var derivative: Vector3 = source_sample["derivative"]
	if not follows_native_direction:
		derivative = -derivative

	var tangent: Vector3 = Vector3.ZERO
	if derivative.length_squared() > DISTANCE_EPSILON * DISTANCE_EPSILON:
		tangent = derivative.normalized()
	else:
		tangent = _endpoint_tangent_fallback(
			segment, follows_native_direction, traversal_distance, segment_length)
		if tangent.length_squared() <= DISTANCE_EPSILON * DISTANCE_EPSILON:
			return _invalid_sample("degenerate_path_tangent")

	return {
		"valid": true,
		"position": position,
		"source_parameter_derivative": derivative,
		"tangent": tangent,
		"chain_distance": safe_distance,
		"segment": segment,
		"segment_uid": segment.uid,
		"segment_from_is_start": follows_native_direction,
		"native_lateral_offset_sign": 1.0 if follows_native_direction else -1.0,
		"segment_distance": native_distance,
		"traversal_distance": traversal_distance,
		"span_index": int(source_sample["segment_index"]),
		"t": float(source_sample["t"]),
	}


func _build(first_segment: RoadSegment, from_is_start: bool, max_segments: int) -> void:
	_entries.clear()
	total_length = 0.0
	is_valid = false
	stop_reason = "invalid_start_segment"
	stop_node = null

	if not _is_usable_segment(first_segment):
		return

	var current_segment: RoadSegment = first_segment
	var current_from_is_start: bool = from_is_start
	var visited_segment_ids: Dictionary = {}

	for chain_index in range(max_segments):
		if not _is_usable_segment(current_segment):
			stop_reason = "invalid_continuation_segment"
			break

		var instance_id: int = current_segment.get_instance_id()
		if visited_segment_ids.has(instance_id):
			stop_reason = "cycle_detected"
			break
		visited_segment_ids[instance_id] = true

		var segment_length: float = CurveMath.get_arc_length(current_segment.curve)
		if segment_length <= DISTANCE_EPSILON:
			stop_reason = "zero_length_segment"
			break

		var start_station: float = total_length
		var end_station: float = start_station + segment_length
		_entries.append({
			"segment": current_segment,
			"from_is_start": current_from_is_start,
			"length": segment_length,
			"start_distance": start_station,
			"end_distance": end_station,
		})
		total_length = end_station
		is_valid = true

		# The chain traverses this segment from its selected endpoint to the other.
		var far_endpoint_is_start: bool = not current_from_is_start
		var far_node: RoadNode = current_segment.start_node if far_endpoint_is_start \
			else current_segment.end_node
		stop_node = far_node
		var continuation: Dictionary = _get_continuation(
			far_node, current_segment, far_endpoint_is_start)
		if not bool(continuation.get("can_continue", false)):
			stop_reason = str(continuation.get("reason", "chain_stopped"))
			return

		var next_segment: RoadSegment = continuation["segment"]
		var next_from_is_start: bool = bool(continuation["from_is_start"])
		if visited_segment_ids.has(next_segment.get_instance_id()):
			stop_reason = "cycle_detected"
			return
		if not _profiles_compatible(
			current_segment, current_from_is_start,
			next_segment, next_from_is_start):
			stop_reason = "road_profile_mismatch"
			return

		current_segment = next_segment
		current_from_is_start = next_from_is_start

		if chain_index == max_segments - 1:
			stop_reason = "maximum_segment_count_reached"
			return

	# Reaching the segment cap is reported explicitly. The partial path remains
	# valid and can still be sampled, but callers can see that it was truncated.
	if stop_reason == "invalid_start_segment":
		stop_reason = "chain_complete"


func _get_continuation(
		node: RoadNode,
		current_segment: RoadSegment,
		current_endpoint_is_start: bool) -> Dictionary:
	if node == null:
		return _cannot_continue("missing_far_endpoint_node")
	if not node.is_waypoint:
		return _cannot_continue("not_an_ordinary_waypoint")
	if node.forced_junction or node.auto_promoted_to_junction:
		return _cannot_continue("forced_or_promoted_junction")
	if node.is_entry or node.is_exit:
		return _cannot_continue("entry_or_exit_node")
	if not node.map_label.strip_edges().is_empty() or not node.demand.is_empty():
		return _cannot_continue("labelled_or_demand_node")
	if node.segment_ends.size() != 2:
		return _cannot_continue("node_degree_is_not_two")
	if not node.physical_ports_match_node_center():
		return _cannot_continue("physical_ports_do_not_match_waypoint")
	# Do not call RoadNode.is_pass_through() here: that method also applies a
	# straightness-angle cutoff. An ordinary same-road waypoint can contain a
	# much sharper curve; degree, flags, port alignment and profile compatibility
	# determine whether this virtual geometry chain may continue.

	var found_current_endpoint: bool = false
	var next_segment: RoadSegment = null
	var next_is_start: bool = false
	for connection_value in node.segment_ends:
		if not (connection_value is Dictionary):
			return _cannot_continue("invalid_node_connection_record")
		var connection: Dictionary = connection_value
		var segment_value: Variant = connection.get("segment")
		if not (segment_value is RoadSegment):
			return _cannot_continue("invalid_node_connection_segment")
		var connected_segment: RoadSegment = segment_value
		if not is_instance_valid(connected_segment):
			return _cannot_continue("invalid_node_connection_segment")
		var connected_is_start: bool = bool(connection.get("is_start", false))
		var registered_endpoint_node: RoadNode = connected_segment.start_node if connected_is_start \
			else connected_segment.end_node
		if registered_endpoint_node != node:
			return _cannot_continue("segment_endpoint_node_mismatch")
		if connected_segment == current_segment:
			if connected_is_start != current_endpoint_is_start:
				return _cannot_continue("current_endpoint_registration_mismatch")
			found_current_endpoint = true
		else:
			if next_segment != null:
				return _cannot_continue("ambiguous_waypoint_connections")
			next_segment = connected_segment
			next_is_start = connected_is_start

	if not found_current_endpoint:
		return _cannot_continue("current_segment_not_registered_at_waypoint")
	if next_segment == null:
		return _cannot_continue("missing_continuation_segment")
	if not _is_usable_segment(next_segment):
		return _cannot_continue("invalid_continuation_segment")

	var current_port: Vector3 = current_segment.get_endpoint_position(current_endpoint_is_start)
	var next_port: Vector3 = next_segment.get_endpoint_position(next_is_start)
	if current_port.distance_to(next_port) > RoadNode.PHYSICAL_PORT_ALIGNMENT_TOLERANCE:
		return _cannot_continue("physical_port_or_elevation_mismatch")

	return {
		"can_continue": true,
		"segment": next_segment,
		"from_is_start": next_is_start,
	}


func _profiles_compatible(
		first_segment: RoadSegment,
		first_follows_native: bool,
		second_segment: RoadSegment,
		second_follows_native: bool) -> bool:
	var first_type: RoadType = first_segment.road_type
	var second_type: RoadType = second_segment.road_type
	if first_type == null or second_type == null:
		return false

	var first_profile_id: String = first_type.id.strip_edges()
	if first_profile_id.is_empty():
		first_profile_id = first_type.display_name.strip_edges()
	var second_profile_id: String = second_type.id.strip_edges()
	if second_profile_id.is_empty():
		second_profile_id = second_type.display_name.strip_edges()
	if first_profile_id != second_profile_id:
		return false

	if _oriented_lane_layout(first_type, first_follows_native) \
			!= _oriented_lane_layout(second_type, second_follows_native):
		return false
	return absf(first_type.lane_width - second_type.lane_width) <= PROFILE_FLOAT_TOLERANCE \
		and absf(first_type.speed_limit_kmh - second_type.speed_limit_kmh) <= PROFILE_FLOAT_TOLERANCE \
		and absf(first_type.slab_thickness - second_type.slab_thickness) <= PROFILE_FLOAT_TOLERANCE


func _oriented_lane_layout(road_type: RoadType, follows_native_direction: bool) -> String:
	var source_layout: String = road_type.layout().as_string()
	if follows_native_direction:
		return source_layout

	var reversed_layout: String = ""
	for index in range(source_layout.length() - 1, -1, -1):
		var lane_direction: String = source_layout[index]
		reversed_layout += "B" if lane_direction == "F" else "F"
	return reversed_layout


func _is_usable_segment(segment: RoadSegment) -> bool:
	return is_instance_valid(segment) \
		and segment.curve != null \
		and segment.curve.point_count >= 2 \
		and segment.start_node != null \
		and segment.end_node != null \
		and segment.road_type != null


func _find_entry_for_distance(distance: float) -> int:
	for index in range(_entries.size()):
		var entry: Dictionary = _entries[index]
		var is_last: bool = index == _entries.size() - 1
		if distance < float(entry["end_distance"]) - DISTANCE_EPSILON or is_last:
			return index
	return -1


func _endpoint_tangent_fallback(
		segment: RoadSegment,
		follows_native_direction: bool,
		traversal_distance: float,
		segment_length: float) -> Vector3:
	if traversal_distance <= DISTANCE_EPSILON:
		return segment.get_endpoint_outward_tangent(follows_native_direction)
	if segment_length - traversal_distance <= DISTANCE_EPSILON:
		return -segment.get_endpoint_outward_tangent(not follows_native_direction)
	return Vector3.ZERO


func _cannot_continue(reason: String) -> Dictionary:
	return {"can_continue": false, "reason": reason}


func _invalid_sample(reason: String) -> Dictionary:
	return {"valid": false, "reason": reason}
