class_name JunctionInteractionDetector
extends RefCounted

## Read-only topology classifier for existing graph nodes and a proposed road
## endpoint attachment. This is Step 4A only: it does not scan arbitrary curve
## intersections, mutate the graph, create junctions, or change road placement.

const ANGLE_DEVIATION_THRESHOLD_DEG: float = 15.0
const ANGLE_EPSILON_DEG: float = 0.0001
const PROFILE_FLOAT_TOLERANCE: float = 0.001
const DIRECTION_EPSILON_SQUARED: float = 0.000001


## Classifies the topology already present at a RoadNode.
## A sharp ordinary waypoint remains a waypoint: its two incident segments are
## the same continuous road, so the independent-approach angle threshold is not
## applied there.
static func classify_node(node: RoadNode) -> Dictionary:
	if not is_instance_valid(node):
		return _invalid_result("node_is_invalid")

	var connections: Array[Dictionary] = _get_valid_connections(node)
	if connections.size() != node.segment_ends.size():
		return _indeterminate_result("node_has_invalid_connection_records", node)

	var approach_count: int = connections.size()
	if node.forced_junction:
		return _result(true, "forced_junction", "manually_forced", node)
	if node.auto_promoted_to_junction:
		return _result(true, "promoted_junction", "automatically_promoted", node)
	if approach_count < 2:
		return _result(false, "not_a_junction", "fewer_than_two_approaches", node)
	if approach_count >= 3:
		return _result(true, "branch_junction", "three_or_more_approaches", node)
	if approach_count != 2:
		return _indeterminate_result("unsupported_approach_count", node)

	var first: Dictionary = connections[0]
	var second: Dictionary = connections[1]
	var first_segment: RoadSegment = first["segment"]
	var second_segment: RoadSegment = second["segment"]
	var first_is_start: bool = bool(first["is_start"])
	var second_is_start: bool = bool(second["is_start"])

	if not _profiles_compatible(
			first_segment.road_type, first_is_start,
			second_segment.road_type, second_is_start):
		return _result(true, "profile_transition_junction", "incompatible_road_profiles", node)

	var first_port: Vector3 = first_segment.get_endpoint_position(first_is_start)
	var second_port: Vector3 = second_segment.get_endpoint_position(second_is_start)
	if first_port.distance_to(second_port) > RoadNode.PHYSICAL_PORT_ALIGNMENT_TOLERANCE:
		return _result(true, "offset_junction", "physical_ports_do_not_coincide", node)
	if first_port.distance_to(node.position) > 0.25 \
			or second_port.distance_to(node.position) > 0.25:
		return _result(true, "offset_junction", "shared_port_is_offset_from_logical_node", node)

	# An ordinary generated waypoint represents two pieces of one road. Its
	# local bend is road curvature, not an interaction between independent roads.
	if node.is_waypoint and not node.forced_junction and not node.auto_promoted_to_junction:
		return _result(false, "ordinary_waypoint", "same_road_waypoint", node)

	var first_direction: Vector3 = _outward_direction(first_segment, first_is_start)
	var second_direction: Vector3 = _outward_direction(second_segment, second_is_start)
	if first_direction.length_squared() <= DIRECTION_EPSILON_SQUARED \
			or second_direction.length_squared() <= DIRECTION_EPSILON_SQUARED:
		return _indeterminate_result("degenerate_approach_tangent", node)

	var angle_deviation: float = 180.0 - rad_to_deg(first_direction.angle_to(second_direction))
	if angle_deviation > ANGLE_DEVIATION_THRESHOLD_DEG + ANGLE_EPSILON_DEG:
		var result: Dictionary = _result(true, "direction_change_junction", "approach_deviation_exceeds_threshold", node)
		result["angle_deviation_deg"] = angle_deviation
		return result

	var continuous: Dictionary = _result(false, "continuous_connection", "aligned_independent_approaches", node)
	continuous["angle_deviation_deg"] = angle_deviation
	return continuous


## Classifies a proposed Curve3D endpoint attached to an existing RoadNode.
## `candidate_is_start` identifies which Curve3D endpoint is attached. The
## supplied node is the explicit attachment target; callers still perform their
## normal snapping/attachment-volume validation before relying on this result.
static func classify_proposed_attachment(
		node: RoadNode,
		candidate_curve: Curve3D,
		candidate_road_type: RoadType,
		candidate_is_start: bool) -> Dictionary:
	if not is_instance_valid(node):
		return _invalid_result("attachment_node_is_invalid")
	if candidate_curve == null or candidate_curve.point_count < 2:
		return _invalid_result("candidate_curve_is_invalid")
	if candidate_road_type == null:
		return _invalid_result("candidate_road_type_is_invalid")

	var candidate_direction: Vector3 = _candidate_outward_direction(candidate_curve, candidate_is_start)
	if candidate_direction.length_squared() <= DIRECTION_EPSILON_SQUARED:
		return _invalid_result("candidate_endpoint_tangent_is_degenerate")

	var existing_connections: Array[Dictionary] = _get_valid_connections(node)
	if existing_connections.size() != node.segment_ends.size():
		return _indeterminate_result("node_has_invalid_connection_records", node)

	var current_node_result: Dictionary = classify_node(node)
	if str(current_node_result.get("classification", "")) == "indeterminate":
		var unresolved: Dictionary = current_node_result.duplicate(true)
		unresolved["reason"] = "existing_node_classification_indeterminate"
		return unresolved
	if bool(current_node_result.get("is_junction", false)):
		var extension: Dictionary = _result(
			true, "existing_junction_extension", "attachment_targets_existing_junction", node)
		extension["existing_junction_node_id"] = node.id
		extension["existing_junction_classification"] = current_node_result["classification"]
		extension["prospective_approach_count"] = existing_connections.size() + 1
		return extension

	if existing_connections.size() >= 2:
		var branch: Dictionary = _result(
			true, "branch_junction", "attachment_creates_three_or_more_approaches", node)
		branch["prospective_approach_count"] = existing_connections.size() + 1
		return branch

	if existing_connections.is_empty():
		return _result(false, "terminal_attachment", "no_existing_road_approach", node)

	var existing: Dictionary = existing_connections[0]
	var existing_segment: RoadSegment = existing["segment"]
	var existing_is_start: bool = bool(existing["is_start"])
	if not _profiles_compatible(
			existing_segment.road_type, existing_is_start,
			candidate_road_type, candidate_is_start):
		return _result(true, "profile_transition_junction", "candidate_profile_is_incompatible", node)

	var candidate_endpoint: Vector3 = candidate_curve.get_point_position(
		0 if candidate_is_start else candidate_curve.point_count - 1)
	var existing_port: Vector3 = existing_segment.get_endpoint_position(existing_is_start)
	if candidate_endpoint.distance_to(existing_port) > RoadNode.PHYSICAL_PORT_ALIGNMENT_TOLERANCE:
		return _result(true, "offset_junction", "candidate_and_existing_physical_ports_do_not_coincide", node)
	if candidate_endpoint.distance_to(node.position) > 0.25 \
			or existing_port.distance_to(node.position) > 0.25:
		return _result(true, "offset_junction", "shared_port_is_offset_from_logical_node", node)

	var existing_direction: Vector3 = _outward_direction(existing_segment, existing_is_start)
	if existing_direction.length_squared() <= DIRECTION_EPSILON_SQUARED:
		return _indeterminate_result("existing_approach_tangent_is_degenerate", node)

	# This is an independent road attachment, not a pair of consecutive source
	# segments through an already established ordinary waypoint.
	var deviation: float = 180.0 - rad_to_deg(existing_direction.angle_to(candidate_direction))
	if deviation > ANGLE_DEVIATION_THRESHOLD_DEG + ANGLE_EPSILON_DEG:
		var turn: Dictionary = _result(
			true, "direction_change_junction", "candidate_deviation_exceeds_threshold", node)
		turn["angle_deviation_deg"] = deviation
		return turn

	var continuous: Dictionary = _result(
		false, "continuous_connection", "candidate_forms_aligned_continuation", node)
	continuous["angle_deviation_deg"] = deviation
	return continuous


static func _get_valid_connections(node: RoadNode) -> Array[Dictionary]:
	var result: Array[Dictionary] = []
	for connection_value in node.segment_ends:
		if not (connection_value is Dictionary):
			continue
		var connection: Dictionary = connection_value
		var segment_value: Variant = connection.get("segment")
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		var is_start: bool = bool(connection.get("is_start", false))
		var registered_node: RoadNode = segment.start_node if is_start else segment.end_node
		if registered_node != node or segment.curve == null \
				or segment.curve.point_count < 2 or segment.road_type == null:
			continue
		result.append({"segment": segment, "is_start": is_start})
	return result


static func _outward_direction(segment: RoadSegment, is_start: bool) -> Vector3:
	if segment == null or segment.curve == null or segment.curve.point_count < 2:
		return Vector3.ZERO

	# Read the endpoint handle directly before asking CurveMath for a fallback.
	# In particular, do not call RoadSegment.get_endpoint_outward_tangent() here:
	# its fallback uses Curve3D.get_baked_length(), which can emit an engine
	# "target vector can't be zero" error for a fully degenerate test/edit curve.
	var curve: Curve3D = segment.curve
	var last_index: int = curve.point_count - 1
	var endpoint_handle: Vector3 = curve.get_point_out(0) if is_start \
			else curve.get_point_in(last_index)
	endpoint_handle.y = 0.0
	if endpoint_handle.length_squared() > DIRECTION_EPSILON_SQUARED:
		return endpoint_handle.normalized()

	var length: float = CurveMath.get_arc_length(curve)
	if length <= 0.0001:
		return Vector3.ZERO
	var sample_distance: float = minf(0.1, length * 0.5)
	var native_distance: float = sample_distance if is_start else length - sample_distance
	var sample: Dictionary = CurveMath.sample_at_distance(curve, native_distance)
	if not bool(sample.get("valid", false)):
		return Vector3.ZERO
	var derivative: Vector3 = sample["derivative"]
	if not is_start:
		derivative = -derivative
	derivative.y = 0.0
	if derivative.length_squared() <= DIRECTION_EPSILON_SQUARED:
		return Vector3.ZERO
	return derivative.normalized()


static func _candidate_outward_direction(curve: Curve3D, is_start: bool) -> Vector3:
	var last_index: int = curve.point_count - 1
	var handle: Vector3 = curve.get_point_out(0) if is_start else curve.get_point_in(last_index)
	handle.y = 0.0
	if handle.length_squared() > DIRECTION_EPSILON_SQUARED:
		return handle.normalized()

	var length: float = CurveMath.get_arc_length(curve)
	if length <= 0.0001:
		return Vector3.ZERO
	var sample_distance: float = minf(0.1, length * 0.5)
	var native_distance: float = sample_distance if is_start else length - sample_distance
	var sample: Dictionary = CurveMath.sample_at_distance(curve, native_distance)
	if not bool(sample.get("valid", false)):
		return Vector3.ZERO
	var derivative: Vector3 = sample["derivative"]
	if not is_start:
		derivative = -derivative
	derivative.y = 0.0
	if derivative.length_squared() <= DIRECTION_EPSILON_SQUARED:
		return Vector3.ZERO
	return derivative.normalized()


static func _profiles_compatible(
		first_type: RoadType,
		first_is_start: bool,
		second_type: RoadType,
		second_is_start: bool) -> bool:
	if first_type == null or second_type == null:
		return false
	if _profile_key(first_type) != _profile_key(second_type):
		return false
	if _oriented_lane_layout(first_type, first_is_start) \
			!= _oriented_lane_layout(second_type, second_is_start):
		return false
	return absf(first_type.lane_width - second_type.lane_width) <= PROFILE_FLOAT_TOLERANCE \
		and absf(first_type.speed_limit_kmh - second_type.speed_limit_kmh) <= PROFILE_FLOAT_TOLERANCE \
		and absf(first_type.slab_thickness - second_type.slab_thickness) <= PROFILE_FLOAT_TOLERANCE


static func _profile_key(road_type: RoadType) -> String:
	var key: String = road_type.id.strip_edges()
	if key.is_empty():
		key = road_type.display_name.strip_edges()
	return key


static func _oriented_lane_layout(road_type: RoadType, follows_native_direction: bool) -> String:
	var source_layout: String = road_type.layout().as_string()
	if follows_native_direction:
		return source_layout
	var reversed_layout: String = ""
	for index in range(source_layout.length() - 1, -1, -1):
		var direction: String = source_layout[index]
		reversed_layout += "B" if direction == "F" else "F"
	return reversed_layout


static func _result(
		is_junction: bool,
		classification: String,
		reason: String,
		node: RoadNode) -> Dictionary:
	return {
		"valid": true,
		"is_junction": is_junction,
		"classification": classification,
		"reason": reason,
		"node_id": node.id,
		"approach_count": node.segment_ends.size(),
	}


static func _indeterminate_result(reason: String, node: RoadNode) -> Dictionary:
	var result: Dictionary = _result(false, "indeterminate", reason, node)
	result["requires_validation"] = true
	return result


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"is_junction": false,
		"classification": "invalid",
		"reason": reason,
	}
