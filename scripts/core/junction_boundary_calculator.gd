class_name JunctionBoundaryCalculator
extends RefCounted

# Calculate the straight boundary cross-section for each road approach from
# intersections between the outer lane tangent lines of entry and exit arms.
# The boundary station is set a constant distance outward from the selected
# tangent intersection, away from the junction. Distances are measured from the
# physical port, never from the logical junction center.
const BOUNDARY_SETBACK: float = 2.0
const MIN_BOUNDARY_DEPTH: float = 0.0
const MAX_SEGMENT_TRIM_RATIO: float = 0.40
const PARALLEL_EPSILON: float = 0.015
const MAX_TANGENT_INTERSECTION_REACH: float = 120.0


static func get_port_data(
		node: RoadNode,
		segment: RoadSegment,
		is_start: bool,
		extra_curve: Curve3D = null,
		extra_road_type: RoadType = null,
		extra_is_start: bool = false) -> Dictionary:
	if node == null or segment == null or segment.curve == null or segment.road_type == null:
		return _fallback_data(segment)
	if node.segment_ends.size() < 2:
		return _fallback_data(segment, 0.0)
	# Ordinary generated waypoints are intermediate curve controls, not junction
	# boundaries. A non-null extra curve represents a prospective third branch,
	# so a degree-two waypoint can still be evaluated as a pending junction.
	if node.is_pure_waypoint() and extra_curve == null:
		return _fallback_data(segment, 0.0)
	if node.is_pass_through() and extra_curve == null:
		return _fallback_data(segment, 0.0)
	if extra_curve == null:
		var cached_ports: Dictionary = get_all_port_data(node)
		var cached_key: String = _port_key(segment, is_start)
		if cached_ports.has(cached_key):
			return cached_ports[cached_key]

	var records: Array[Dictionary] = _collect_outer_lane_records(node)
	if extra_curve != null and extra_road_type != null:
		_append_curve_records(records, node, extra_curve, extra_road_type, extra_is_start, "candidate")
	return _calculate_target_port_data(
		records, _port_key(segment, is_start), segment.curve.get_baked_length())


# Batch API for LaneGraph: collect the expensive lane tangent records once per
# junction, then derive every connected port's trim from the shared records.
static func get_all_port_data(node: RoadNode) -> Dictionary:
	if node == null:
		return {}
	var signature: String = _node_geometry_signature(node)
	if node._junction_boundary_cache_signature == signature:
		return node._junction_boundary_cache

	var result: Dictionary = {}
	if node.segment_ends.size() < 2:
		for entry in node.segment_ends:
			var connection: Dictionary = entry
			var segment_value: Variant = connection.get("segment")
			if not is_instance_valid(segment_value):
				continue
			var segment: RoadSegment = segment_value
			result[_port_key(segment, bool(connection.get("is_start", false)))] = _fallback_data(segment, 0.0)
	elif node.is_pure_waypoint() or node.is_pass_through():
		for entry in node.segment_ends:
			var connection: Dictionary = entry
			var segment_value: Variant = connection.get("segment")
			if not is_instance_valid(segment_value):
				continue
			var segment: RoadSegment = segment_value
			result[_port_key(segment, bool(connection.get("is_start", false)))] = _fallback_data(segment, 0.0)
	else:
		var records: Array[Dictionary] = _collect_outer_lane_records(node)
		for entry in node.segment_ends:
			var connection: Dictionary = entry
			var segment_value: Variant = connection.get("segment")
			if not is_instance_valid(segment_value):
				continue
			var segment: RoadSegment = segment_value
			if segment.curve == null or segment.road_type == null:
				continue
			var is_start: bool = bool(connection.get("is_start", false))
			result[_port_key(segment, is_start)] = _calculate_target_port_data(
				records, _port_key(segment, is_start), segment.curve.get_baked_length())

	node._junction_boundary_cache_signature = signature
	node._junction_boundary_cache = result
	return node._junction_boundary_cache


static func _node_geometry_signature(node: RoadNode) -> String:
	var parts: Array[String] = []
	for entry in node.segment_ends:
		var connection: Dictionary = entry
		var segment_value: Variant = connection.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		if segment.curve == null or segment.road_type == null:
			continue
		var is_start: bool = bool(connection.get("is_start", false))
		var port: Vector3 = segment.get_endpoint_position(is_start)
		var tangent: Vector3 = segment.get_endpoint_outward_tangent(is_start)
		var road_type: RoadType = segment.road_type
		parts.append("%d:%s:%.3f,%.3f,%.3f:%.3f,%.3f:%s:%.3f:%.3f" % [
			segment.get_instance_id(), "S" if is_start else "E",
			port.x, port.y, port.z, tangent.x, tangent.z,
			road_type.lane_layout_string, road_type.total_width(), road_type.lane_width,
		])
	parts.sort()
	# Pass-through classification and boundary trimming both depend on the
	# logical centre as well as the physical ports. Include it so moving a node
	# without changing its road curves cannot reuse a stale zero-trim cache.
	return "%.3f,%.3f,%.3f:%s:%s:%s" % [
		node.position.x, node.position.y, node.position.z,
		str(node.is_waypoint), str(node.forced_junction), "|".join(parts),
	]


# Used during cyan snapping to forecast the new port's boundary extension before
# the candidate segment is committed to RoadGraph. The actual graph rebuild then
# recalculates the same depth from the registered RoadSegment.
static func get_candidate_port_data(
		node: RoadNode, candidate_curve: Curve3D, candidate_road_type: RoadType,
		candidate_is_start: bool) -> Dictionary:
	if node == null or candidate_curve == null or candidate_road_type == null:
		return {"desired": 0.0, "limit": 0.0, "depth": 0.0, "exceeds_limit": false, "intersection_count": 0}
	if node.segment_ends.size() < 2:
		return _fallback_curve_data(candidate_curve)
	var records: Array[Dictionary] = _collect_outer_lane_records(node)
	_append_curve_records(records, node, candidate_curve, candidate_road_type, candidate_is_start, "candidate")
	return _calculate_target_port_data(
		records, _port_key_string("candidate", candidate_is_start),
		candidate_curve.get_baked_length())


static func _calculate_target_port_data(
		records: Array[Dictionary], target_port_key: String,
		segment_length: float) -> Dictionary:
	if segment_length < 0.1:
		return {"desired": 0.0, "limit": 0.0, "depth": 0.0, "exceeds_limit": false, "intersection_count": 0}
	var trim_limit: float = segment_length * MAX_SEGMENT_TRIM_RATIO
	var entry_records: Array[Dictionary] = []
	var exit_records: Array[Dictionary] = []
	for record in records:
		if bool(record["is_entry"]):
			entry_records.append(record)
		else:
			exit_records.append(record)

	var closest_by_outer_lane: Dictionary = {}
	var target_lane_groups: Dictionary = {}
	var used_intersections: Array[Vector2] = []
	for record in records:
		if str(record["port_key"]) == target_port_key:
			target_lane_groups[str(record["lane_group"])] = true
	# Find intersections between every entry/exit pair from different approaches.
	# For each target outer lane, prefer the inward-most intersection on its segment.
	for entry_record in entry_records:
		for exit_record in exit_records:
			if str(entry_record["segment_key"]) == str(exit_record["segment_key"]):
				continue
			var intersection_value: Variant = _line_intersection(
				entry_record["point"], entry_record["travel_tangent"],
				exit_record["point"], exit_record["travel_tangent"])
			if intersection_value == null:
				continue
			var intersection: Vector2 = intersection_value
			var entry_projection_value: Variant = _get_outward_projection(intersection, entry_record)
			var exit_projection_value: Variant = _get_outward_projection(intersection, exit_record)
			if entry_projection_value == null or exit_projection_value == null:
				continue
			if str(entry_record["port_key"]) == target_port_key:
				_record_nearest_intersection(
					closest_by_outer_lane, entry_record,
					float(entry_projection_value), intersection, segment_length)
			if str(exit_record["port_key"]) == target_port_key:
				_record_nearest_intersection(
					closest_by_outer_lane, exit_record,
					float(exit_projection_value), intersection, segment_length)

	# Every outer lane side must contribute a boundary station. Keep a small
	# geometric minimum for stability, but do not make longitudinal trim depend
	# on half the road width: that pushed obtuse-angle boundaries too far outward.
	var minimum_depth: float = maxf(RoadMesh.VISUAL_INSET, BOUNDARY_SETBACK)
	var desired_depth: float = maxf(MIN_BOUNDARY_DEPTH, minimum_depth)
	var missing_lane_depth: float = minimum_depth
	if target_lane_groups.is_empty():
		desired_depth = missing_lane_depth
	else:
		for lane_key in target_lane_groups:
			if not closest_by_outer_lane.has(lane_key):
				desired_depth = maxf(desired_depth, missing_lane_depth)
				continue
			var data: Dictionary = closest_by_outer_lane[lane_key]
			desired_depth = maxf(desired_depth, float(data["depth"]))
			var chosen_intersection: Vector2 = data["intersection"]
			if not used_intersections.has(chosen_intersection):
				used_intersections.append(chosen_intersection)

	var actual_depth: float = minf(desired_depth, trim_limit)
	return {
		"desired": desired_depth,
		"limit": trim_limit,
		"depth": actual_depth,
		"exceeds_limit": desired_depth > trim_limit + 0.01,
		"intersection_count": used_intersections.size(),
		"intersections": used_intersections,
		"port_key": target_port_key,
	}


static func _fallback_curve_data(curve: Curve3D) -> Dictionary:
	if curve == null:
		return {"desired": 0.0, "limit": 0.0, "depth": 0.0, "exceeds_limit": false, "intersection_count": 0}
	var length: float = curve.get_baked_length()
	var limit: float = length * MAX_SEGMENT_TRIM_RATIO
	var desired: float = maxf(RoadMesh.VISUAL_INSET, BOUNDARY_SETBACK)
	return {
		"desired": desired,
		"limit": limit,
		"depth": minf(desired, limit),
		"exceeds_limit": desired > limit + 0.01,
		"intersection_count": 0,
	}


static func _record_nearest_intersection(
		closest_by_outer_lane: Dictionary,
		record: Dictionary,
		outward_projection: float,
		intersection: Vector2,
		segment_length: float) -> void:
	var lane_key: String = str(record["lane_group"])
	if absf(outward_projection) > MAX_TANGENT_INTERSECTION_REACH:
		return

	# Ignore intersections beyond the far endpoint: that tangent crossing does
	# not lie on this approach segment. Backward-extended intersections remain
	# valid when a port is embedded inside another road.
	if outward_projection > segment_length + 0.01:
		return

	# Prefer an intersection on the physical segment (class 0). If none exists,
	# use a backward-extended one (class 1). Within either class the smallest
	# signed station is the most inward point for this approach.
	var candidate_class: int = 1 if outward_projection < -0.01 else 0
	var candidate_score: float = outward_projection

	# Place the patch edge a fixed distance OUTWARD from the selected tangent
	# intersection. Positive station follows the physical approach away from the
	# junction, so adding the setback moves the edge beyond the intersection.
	# A backward intersection can still contribute when the port sits inside
	# another road; the geometric minimum handles cases where no positive station
	# remains on this segment.
	var depth: float = maxf(0.0, outward_projection + BOUNDARY_SETBACK)
	var replace: bool = not closest_by_outer_lane.has(lane_key)
	if not replace:
		var current: Dictionary = closest_by_outer_lane[lane_key]
		var current_class: int = int(current["selection_class"])
		var current_score: float = float(current["selection_score"])
		replace = candidate_class < current_class \
			or (candidate_class == current_class and candidate_score < current_score)
	if replace:
		closest_by_outer_lane[lane_key] = {
			"selection_class": candidate_class,
			"selection_score": candidate_score,
			"signed_projection": outward_projection,
			"depth": depth,
			"intersection": intersection,
		}


static func _get_outward_projection(intersection: Vector2, record: Dictionary) -> Variant:
	var tangent_origin: Vector2 = record["point"]
	var outward: Vector2 = record["outward"]
	var projection: float = (intersection - tangent_origin).dot(outward)
	# The intersection may lie on either side of the physical port. Keep its
	# sign so backward-extended intersections can be classified separately.
	if absf(projection) > MAX_TANGENT_INTERSECTION_REACH:
		return null
	return projection


static func _fallback_data(segment: RoadSegment, default_depth: float = RoadMesh.VISUAL_INSET) -> Dictionary:
	if segment == null or segment.curve == null:
		return {"desired": 0.0, "limit": 0.0, "depth": 0.0, "exceeds_limit": false, "intersection_count": 0}
	var length: float = segment.curve.get_baked_length()
	var limit: float = length * MAX_SEGMENT_TRIM_RATIO
	var desired: float = maxf(0.0, default_depth)
	return {
		"desired": desired,
		"limit": limit,
		"depth": minf(desired, limit),
		"exceeds_limit": desired > limit + 0.01,
		"intersection_count": 0,
	}


static func _collect_outer_lane_records(node: RoadNode) -> Array[Dictionary]:
	var groups: Dictionary = {}
	for connection in node.segment_ends:
		var entry: Dictionary = connection
		var segment_value: Variant = entry.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		var is_start: bool = bool(entry.get("is_start", false))
		_add_segment_lane_records(
			groups, node, segment, segment.curve, segment.road_type,
			is_start, str(segment.get_instance_id()))
	return _group_extreme_values(groups)


static func _append_curve_records(
		records: Array[Dictionary], node: RoadNode, curve: Curve3D,
		road_type: RoadType, is_start: bool, segment_key: String) -> void:
	var groups: Dictionary = {}
	_add_segment_lane_records(groups, node, null, curve, road_type, is_start, segment_key)
	records.append_array(_group_extreme_values(groups))


static func _add_segment_lane_records(
		groups: Dictionary, node: RoadNode, segment: RoadSegment,
		curve: Curve3D, road_type: RoadType, is_start: bool, segment_key: String) -> void:
	if curve == null or road_type == null or curve.point_count < 2:
		return
	var curve_length: float = curve.get_baked_length()
	if curve_length < 0.1:
		return
	var layout: LaneLayout = road_type.layout()
	var physical_port_distance: float = 0.0 if is_start else curve_length
	var interior_distance: float = minf(0.35, curve_length)
	var interior_sample_distance: float = interior_distance if is_start else maxf(0.0, curve_length - interior_distance)

	# Only endpoint lane positions/tangents are needed for boundary construction.
	# Building a complete sampled Curve3D for every lane at every junction used
	# to allocate hundreds/thousands of points repeatedly during each graph
	# rebuild. Sampling two offset points directly is mathematically equivalent
	# at the endpoint but avoids constructing those temporary lane curves.
	for lane_index in range(layout.size()):
		var direction: String = layout.lanes[lane_index]
		var lane_starts_at_node: bool = (direction == "F" and is_start) or (direction == "B" and not is_start)
		var is_exit: bool = lane_starts_at_node
		var is_entry: bool = not is_exit
		var lane_point: Vector3 = _sample_lane_offset_point(
			curve, road_type, lane_index, physical_port_distance, curve_length)
		var sample_point: Vector3 = _sample_lane_offset_point(
			curve, road_type, lane_index, interior_sample_distance, curve_length)
		var travel_tangent: Vector2 = Vector2(
			sample_point.x - lane_point.x, sample_point.z - lane_point.z)
		if not is_exit:
			travel_tangent = -travel_tangent
		if travel_tangent.length_squared() < 0.0001:
			continue
		travel_tangent = travel_tangent.normalized()

		# Use the actual outer-lane tangent as the approach axis. At an exit it
		# points away from the junction; at an entry the travel tangent points
		# toward the junction, so invert it to obtain the same outward convention.
		# This is more accurate than projecting onto the road centreline tangent on
		# a curved or laterally offset approach.
		var outward: Vector2 = travel_tangent if is_exit else -travel_tangent
		var role: String = "entry" if is_entry else "exit"
		var endpoint_index: int = 0 if is_start else curve.point_count - 1
		var port: Vector3 = curve.get_point_position(endpoint_index)
		var port_key: String = "%s:%s" % [segment_key, "start" if is_start else "end"]
		var lateral_offset: float = road_type.lane_right_offset(lane_index)
		var base_group_key: String = "%s:%s" % [segment_key, role]
		var record := {
			"segment": segment,
			"segment_key": segment_key,
			"port_key": port_key,
			"is_start": is_start,
			"is_entry": is_entry,
			"is_exit": is_exit,
			"point": Vector2(lane_point.x, lane_point.z),
			"port": port,
			"travel_tangent": travel_tangent,
			"outward": outward,
			"lateral_offset": lateral_offset,
			"road_width": road_type.total_width(),
		}
		if not groups.has(base_group_key):
			groups[base_group_key] = {"min_offset": record, "max_offset": record}
		else:
			var group: Dictionary = groups[base_group_key]
			var min_record: Dictionary = group["min_offset"]
			var max_record: Dictionary = group["max_offset"]
			if lateral_offset < float(min_record["lateral_offset"]):
				group["min_offset"] = record
			if lateral_offset > float(max_record["lateral_offset"]):
				group["max_offset"] = record


static func _sample_lane_offset_point(
		curve: Curve3D, road_type: RoadType, lane_index: int,
		distance: float, curve_length: float) -> Vector3:
	var clamped_distance: float = clampf(distance, 0.0, curve_length)
	var center: Vector3 = curve.sample_baked(clamped_distance)
	var before: Vector3 = curve.sample_baked(maxf(0.0, clamped_distance - LaneBuilder.DELTA))
	var after: Vector3 = curve.sample_baked(minf(curve_length, clamped_distance + LaneBuilder.DELTA))
	var tangent: Vector3 = after - before
	tangent.y = 0.0
	if tangent.length_squared() < 0.0001:
		tangent = after - center
		tangent.y = 0.0
	if tangent.length_squared() < 0.0001:
		tangent = center - before
		tangent.y = 0.0
	if tangent.length_squared() < 0.0001:
		tangent = Vector3.FORWARD
	tangent = tangent.normalized()
	var right: Vector3 = tangent.cross(Vector3.UP)
	if right.length_squared() < 0.0001:
		right = Vector3.RIGHT
	else:
		right = right.normalized()
	return center + right * road_type.lane_right_offset(lane_index)


static func _group_extreme_values(groups: Dictionary) -> Array[Dictionary]:
	var result: Array[Dictionary] = []
	for base_key in groups:
		var group: Dictionary = groups[base_key]
		var min_record: Dictionary = group["min_offset"]
		var max_record: Dictionary = group["max_offset"]
		var min_copy: Dictionary = min_record.duplicate()
		min_copy["lane_group"] = "%s:min" % str(base_key)
		result.append(min_copy)
		if absf(float(max_record["lateral_offset"]) - float(min_record["lateral_offset"])) > 0.001:
			var max_copy: Dictionary = max_record.duplicate()
			max_copy["lane_group"] = "%s:max" % str(base_key)
			result.append(max_copy)
	return result


static func _line_intersection(a: Vector2, da: Vector2, b: Vector2, db: Vector2) -> Variant:
	var denominator: float = _cross(da, db)
	if absf(denominator) < PARALLEL_EPSILON:
		return null
	var t: float = _cross(b - a, db) / denominator
	return a + da * t


static func _cross(a: Vector2, b: Vector2) -> float:
	return a.x * b.y - a.y * b.x


static func _port_key(segment: RoadSegment, is_start: bool) -> String:
	return _port_key_string(str(segment.get_instance_id()), is_start)


static func _port_key_string(segment_key: String, is_start: bool) -> String:
	return "%s:%s" % [segment_key, "start" if is_start else "end"]
