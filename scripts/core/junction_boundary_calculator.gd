class_name JunctionBoundaryCalculator
extends RefCounted

# Calculate the straight boundary cross-section for each road approach from
# intersections between the outer lane tangent lines of entry and exit arms.
# The boundary station is set a constant distance outward from the selected
# tangent intersection, away from the junction. Distances are measured from the
# physical port, never from the logical junction center.
const BOUNDARY_SETBACK: float = 2.0
const MAX_SEGMENT_TRIM_RATIO: float = 0.40
const PARALLEL_EPSILON: float = 0.015
const PARALLEL_BOUNDARY_FLARE_FACTOR: float = 1.25
const PARALLEL_TANGENT_DOT_THRESHOLD: float = 0.995
const PARALLEL_INTERSECTION_MAX_STATION: float = 120.0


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

	# A road approach gets ONE boundary station. Collect every outer-lane
	# entry/exit tangent intersection involving this segment, then select the
	# most inward point that actually lies along the segment. The old code chose
	# independently per outer lane and took the maximum depth, which effectively
	# selected the most outward candidate and squeezed acute/obtuse junctions.
	var candidates: Array[Dictionary] = []
	for entry_record in entry_records:
		for exit_record in exit_records:
			if str(entry_record["segment_key"]) == str(exit_record["segment_key"]):
				continue
			var entry_direction: Vector2 = entry_record["travel_tangent"]
			var exit_direction: Vector2 = exit_record["travel_tangent"]
			var denominator: float = _cross(entry_direction, exit_direction)
			if absf(denominator) >= PARALLEL_EPSILON:
				var intersection_value: Variant = _line_intersection(
					entry_record["point"], entry_direction,
					exit_record["point"], exit_direction)
				if intersection_value == null:
					continue
				var intersection: Vector2 = intersection_value
				if str(entry_record["port_key"]) == target_port_key:
					_append_intersection_or_parallel_candidate(
						candidates, entry_record, exit_record, intersection)
				if str(exit_record["port_key"]) == target_port_key:
					_append_intersection_or_parallel_candidate(
						candidates, exit_record, entry_record, intersection)
			else:
				# Parallel (or almost-parallel) tangent lines have no finite
				# intersection. Use their closest-approach midpoint as a virtual
				# candidate. The lateral gap contributes a bounded flare so an
				# offset straight-through junction is not reduced to the 2 m minimum.
				if str(entry_record["port_key"]) == target_port_key:
					_append_parallel_candidate(candidates, entry_record, exit_record)
				if str(exit_record["port_key"]) == target_port_key:
					_append_parallel_candidate(candidates, exit_record, entry_record)

	var selected: Dictionary = _select_boundary_candidate(candidates, segment_length)
	var minimum_depth: float = maxf(RoadMesh.VISUAL_INSET, BOUNDARY_SETBACK)
	var desired_depth: float = minimum_depth
	var selected_intersection: Variant = null
	var selected_station: float = -1.0
	var selected_parallel: bool = false
	if not selected.is_empty():
		desired_depth = maxf(minimum_depth, float(selected["depth"]))
		selected_intersection = selected["point"]
		selected_station = float(selected["station"])
		selected_parallel = bool(selected["parallel"])

	var actual_depth: float = minf(desired_depth, trim_limit)
	return {
		"desired": desired_depth,
		"limit": trim_limit,
		"depth": actual_depth,
		"exceeds_limit": desired_depth > trim_limit + 0.01,
		"intersection_count": candidates.size(),
		"selected_intersection": selected_intersection,
		"selected_station": selected_station,
		"selected_parallel": selected_parallel,
		"port_key": target_port_key,
	}


static func _append_intersection_or_parallel_candidate(
		candidates: Array[Dictionary], target_record: Dictionary,
		other_record: Dictionary, intersection: Vector2) -> void:
	var target_outward: Vector2 = target_record["outward"]
	var other_outward: Vector2 = other_record["outward"]
	if target_outward.length_squared() > 0.0001 and other_outward.length_squared() > 0.0001 \
			and absf(target_outward.normalized().dot(other_outward.normalized())) >= PARALLEL_TANGENT_DOT_THRESHOLD:
		# Keep a genuine shallow-angle intersection when it is still local to the
		# junction. If it lies hundreds of metres away, the near-parallel closest
		# pair is a more useful representative than that remote crossing.
		var station_value: Variant = _get_outward_projection(intersection, target_record)
		if station_value == null or absf(float(station_value)) > PARALLEL_INTERSECTION_MAX_STATION:
			_append_parallel_candidate(candidates, target_record, other_record)
			return
	_append_boundary_candidate(candidates, target_record, intersection, false, 0.0)


static func _append_boundary_candidate(
		candidates: Array[Dictionary], record: Dictionary,
		intersection: Vector2, is_parallel: bool, parallel_gap: float) -> void:
	var projection_value: Variant = _get_outward_projection(intersection, record)
	if projection_value == null:
		return
	var station: float = float(projection_value)
	# Every actual intersection uses the same fixed setback. For parallel
	# approaches, _append_parallel_candidate first constructs a virtual reference
	# point farther out along the approach; the setback itself remains constant.
	var depth: float = maxf(0.0, station + BOUNDARY_SETBACK)
	candidates.append({
		"station": station,
		"point": intersection,
		"depth": depth,
		"parallel": is_parallel,
		"parallel_gap": parallel_gap,
	})


static func _append_parallel_candidate(
		candidates: Array[Dictionary], target_record: Dictionary,
		other_record: Dictionary) -> void:
	var target_point: Vector2 = target_record["point"]
	var other_point: Vector2 = other_record["point"]
	var target_outward: Vector2 = target_record["outward"]
	var other_outward: Vector2 = other_record["outward"]
	if target_outward.length_squared() < 0.0001 or other_outward.length_squared() < 0.0001:
		return
	target_outward = target_outward.normalized()
	other_outward = other_outward.normalized()
	if absf(target_outward.dot(other_outward)) < PARALLEL_TANGENT_DOT_THRESHOLD:
		return

	# Parallel lines have no unique intersection. Use the midpoint of their
	# closest pair at the longitudinal midpoint between the physical lane ports.
	var longitudinal_delta: float = (other_point - target_point).dot(target_outward)
	var half_station: float = longitudinal_delta * 0.5
	var point_on_target: Vector2 = target_point + target_outward * half_station
	var point_on_other: Vector2 = other_point + other_outward * (point_on_target - other_point).dot(other_outward)
	var closest_midpoint: Vector2 = (point_on_target + point_on_other) * 0.5
	var gap: float = point_on_target.distance_to(point_on_other)

	# A pure closest-pair midpoint would sit at station zero for aligned ports,
	# making two offset straight-through approaches almost meet at the logical
	# junction centre and producing a very narrow patch. Move this virtual
	# reference outward by a width-scaled flare, then apply the same fixed 2 m
	# setback used for real tangent intersections.
	var center_outward: Vector2 = target_record["center_outward"]
	if center_outward.length_squared() < 0.0001:
		center_outward = target_outward
	else:
		center_outward = center_outward.normalized()
	var road_width: float = float(target_record.get("road_width", 0.0))
	var flare_distance: float = maxf(gap * 0.5, road_width * PARALLEL_BOUNDARY_FLARE_FACTOR)
	var virtual_intersection: Vector2 = closest_midpoint + center_outward * flare_distance
	_append_boundary_candidate(candidates, target_record, virtual_intersection, true, gap)


static func _select_boundary_candidate(
		candidates: Array[Dictionary], segment_length: float) -> Dictionary:
	var best_inside_actual: Dictionary = {}
	var best_outside_actual: Dictionary = {}
	var best_inside_parallel: Dictionary = {}
	var best_outside_parallel: Dictionary = {}
	var best_inside_actual_station: float = INF
	var best_inside_parallel_station: float = INF
	var best_inside_parallel_depth: float = -INF
	var best_outside_actual_distance: float = INF
	var best_outside_parallel_distance: float = INF
	var best_outside_parallel_depth: float = -INF
	for candidate in candidates:
		var station: float = float(candidate["station"])
		var depth: float = float(candidate["depth"])
		var is_parallel: bool = bool(candidate["parallel"])
		var lies_on_segment: bool = station >= -0.01 and station <= segment_length + 0.01
		var edge_distance: float = absf(station)
		if not is_parallel:
			if lies_on_segment:
				# The closest-inward real intersection lying on this physical segment
				# is the prescribed candidate for this approach.
				if station < best_inside_actual_station:
					best_inside_actual_station = station
					best_inside_actual = candidate
			elif edge_distance < best_outside_actual_distance:
				# No real intersection lies on the segment: retain the one nearest
				# perpendicularly to its junction-side end cross-section. Negative
				# stations are valid because the tangent lines are infinite.
				best_outside_actual_distance = edge_distance
				best_outside_actual = candidate
		elif lies_on_segment:
			if station < best_inside_parallel_station - 0.01 \
					or (absf(station - best_inside_parallel_station) <= 0.01 \
						and depth > best_inside_parallel_depth):
				best_inside_parallel_station = station
				best_inside_parallel_depth = depth
				best_inside_parallel = candidate
		elif edge_distance < best_outside_parallel_distance - 0.01 \
				or (absf(edge_distance - best_outside_parallel_distance) <= 0.01 \
					and depth > best_outside_parallel_depth):
			best_outside_parallel_distance = edge_distance
			best_outside_parallel_depth = depth
			best_outside_parallel = candidate

	# Real tangent intersections always take precedence over virtual parallel
	# fallbacks. A parallel candidate is used only when no real intersection
	# exists for this approach at all.
	if not best_inside_actual.is_empty():
		return best_inside_actual
	if not best_outside_actual.is_empty():
		return best_outside_actual
	if not best_inside_parallel.is_empty():
		return best_inside_parallel
	return best_outside_parallel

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


static func _get_outward_projection(intersection: Vector2, record: Dictionary) -> Variant:
	# Measure from the road's physical centreline end edge, not from the outer
	# lane's offset tangent origin. This is the perpendicular distance from the
	# candidate intersection to the segment's end cross-section, signed positive
	# into the segment. It remains consistent for curved and offset ports.
	var tangent_origin: Vector2 = record["center_port"]
	var outward: Vector2 = record["center_outward"]
	if outward.length_squared() < 0.0001:
		return null
	return (intersection - tangent_origin).dot(outward.normalized())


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
		var center_outward_3d: Vector3 = curve.get_point_out(0) if is_start else curve.get_point_in(curve.point_count - 1)
		center_outward_3d.y = 0.0
		if center_outward_3d.length_squared() < 0.0001:
			var center_nearby: Vector3 = curve.sample_baked(interior_distance if is_start else curve_length - interior_distance)
			center_outward_3d = center_nearby - port
			center_outward_3d.y = 0.0
		if center_outward_3d.length_squared() < 0.0001:
			continue
		center_outward_3d = center_outward_3d.normalized()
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
			"center_port": Vector2(port.x, port.z),
			"center_outward": Vector2(center_outward_3d.x, center_outward_3d.z),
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
