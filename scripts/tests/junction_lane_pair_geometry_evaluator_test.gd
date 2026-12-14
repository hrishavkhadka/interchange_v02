extends SceneTree

const Evaluator = preload("res://scripts/core/junction_lane_pair_geometry_evaluator.gd")
const CurveMathScript = preload("res://scripts/core/curve_math.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _segments: Array[RoadSegment] = []
var _curves: Array[Curve3D] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_all_four_geometry_pair_types_are_evaluated()
	_test_reversed_outgoing_curve_keeps_canonical_pair_orientation()
	_test_multi_span_paths_evaluate_cartesian_span_combinations()
	_test_search_bounds_are_required_and_invalid_inputs_rejected()
	_test_non_junction_enumeration_is_a_valid_empty_result()
	_test_source_geometry_is_not_mutated()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_lane_pair_geometry_evaluator] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_lane_pair_geometry_evaluator] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_all_four_geometry_pair_types_are_evaluated() -> void:
	var incoming: RoadSegment = _make_segment(
		201, Vector3(-4.0, 0.0, 0.0), Vector3(-20.0, 0.0, 0.0), "B")
	var outgoing: RoadSegment = _make_segment(
		202, Vector3(0.0, 0.0, 4.0), Vector3(0.0, 0.0, 20.0), "F")
	var lane_pair: Dictionary = _make_lane_pair(incoming, outgoing, true)
	var enumeration: Dictionary = _make_enumeration(lane_pair)
	var incoming_curve_before: Curve3D = incoming.curve
	var outgoing_curve_before: Curve3D = outgoing.curve

	var result: Dictionary = Evaluator.evaluate(
		enumeration, Vector3.ZERO, 12.0, 12.0, _test_solver_options())
	_expect(bool(result.get("valid", false)), "orchestration accepts a valid enumerated pair")
	_expect(str(result.get("status", "")) == "evaluated", "pair geometry evaluation completes")
	_expect(int(result.get("pair_count", 0)) == 1, "one lane pair produces one pair result")
	_expect(int(result.get("geometry_pair_count", 0)) == 4,
		"one-span lanes evaluate curve/curve, both curve/tangent orientations, and tangent/tangent")
	_expect(int(result.get("intersection_query_count", 0)) == 4,
		"each geometry combination invokes its bounded intersection solver")
	_expect(int(result.get("closest_pair_query_count", 0)) == 4,
		"each geometry combination invokes its bounded closest-pair solver")
	_expect(int(result.get("candidate_count", 0)) >= 1,
		"at least the inward tangent crossing is retained as a candidate")

	var pair_results: Array = result.get("pair_results", [])
	if pair_results.size() == 1:
		var pair_result: Dictionary = pair_results[0]
		var geometry_results: Array = pair_result.get("geometry_pair_results", [])
		var geometry_types: Array[String] = []
		for geometry_value in geometry_results:
			geometry_types.append(str(geometry_value.get("geometry_pair_type", "")))
		_expect(geometry_types.count("offset_curve_curve") == 1,
			"curve/curve geometry combination is represented")
		_expect(geometry_types.count("offset_curve_tangent") == 2,
			"both curve/tangent orientations are represented")
		_expect(geometry_types.count("tangent_tangent") == 1,
			"tangent/tangent geometry combination is represented")

	var all_candidates: Array = result.get("candidates", [])
	var found_actual_tangent_crossing: bool = false
	var candidate_ids: Dictionary = {}
	for candidate_value in all_candidates:
		var candidate: Dictionary = candidate_value
		var candidate_id: String = str(candidate.get("candidate_id", ""))
		_expect(not candidate_id.is_empty(), "every candidate has a stable identity")
		_expect(not candidate_ids.has(candidate_id), "candidate identities are unique")
		candidate_ids[candidate_id] = true
		var source_incoming: Dictionary = candidate.get("source_incoming", {})
		var source_outgoing: Dictionary = candidate.get("source_outgoing", {})
		_expect(str(source_incoming.get("lane_id", "")) == "incoming_lane",
			"canonical incoming source identity is preserved")
		_expect(str(source_outgoing.get("lane_id", "")) == "outgoing_lane",
			"canonical outgoing source identity is preserved")
		_expect(str(source_incoming.get("approach_id", "")) == "approach_in",
			"incoming approach identity is preserved")
		_expect(str(source_outgoing.get("approach_id", "")) == "approach_out",
			"outgoing approach identity is preserved")
		if str(candidate.get("geometry_pair_type", "")) == "tangent_tangent" \
				and str(candidate.get("candidate_kind", "")) == "intersection":
			found_actual_tangent_crossing = bool(candidate.get("is_actual_intersection", false))
			_expect(str(source_incoming.get("geometry_type", "")) == "junction_port_tangent",
				"incoming tangent source is identified as a port continuation")
			_expect(str(source_outgoing.get("geometry_type", "")) == "junction_port_tangent",
				"outgoing tangent source is identified as a port continuation")
			_expect(float(source_incoming.get("path_station_m", 0.0)) < 0.0,
				"inward tangent station maps to negative outward approach station")
	_expect(found_actual_tangent_crossing,
		"finite inward tangent intersection remains explicitly an actual intersection")
	_expect(incoming.curve == incoming_curve_before and outgoing.curve == outgoing_curve_before,
		"evaluation preserves both original Curve3D resources")


func _test_reversed_outgoing_curve_keeps_canonical_pair_orientation() -> void:
	var incoming: RoadSegment = _make_segment(
		203, Vector3(-4.0, 0.0, 0.0), Vector3(-20.0, 0.0, 0.0), "B")
	var outgoing: RoadSegment = _make_segment(
		204, Vector3(0.0, 0.0, 4.0), Vector3(0.0, 0.0, 20.0), "B")
	# The outgoing descriptor traverses a native B lane backwards; that lane
	# becomes forward along the virtual approach path.
	var lane_pair: Dictionary = _make_lane_pair(incoming, outgoing, false)

	var result: Dictionary = Evaluator.evaluate(
		_make_enumeration(lane_pair), Vector3.ZERO, 12.0, 12.0, _test_solver_options())
	_expect(bool(result.get("valid", false)), "reversed source lane geometry evaluates successfully")
	var found_outgoing_curve: bool = false
	for candidate_value in result.get("candidates", []):
		var candidate: Dictionary = candidate_value
		var source_outgoing: Dictionary = candidate.get("source_outgoing", {})
		if str(source_outgoing.get("geometry_type", "")) == "offset_curve_span":
			found_outgoing_curve = true
			_expect(int(source_outgoing.get("source_span_index", -1)) == 0,
				"reversed one-span source retains its native Bezier span index")
			_expect(str(source_outgoing.get("lane_id", "")) == "outgoing_lane",
				"reversed curve result remains on the outgoing side")
			_expect(float(source_outgoing.get("path_station_m", -1.0)) >= -0.001,
				"reversed source parameter maps to a non-negative outward path station")
	_expect(found_outgoing_curve, "at least one result retains the reversed outgoing source curve")


func _test_multi_span_paths_evaluate_cartesian_span_combinations() -> void:
	var incoming: RoadSegment = _make_two_span_segment(207, [
		Vector3(-4.0, 0.0, 0.0), Vector3(-10.0, 0.0, 0.0), Vector3(-20.0, 0.0, 0.0)], "B")
	var outgoing: RoadSegment = _make_two_span_segment(208, [
		Vector3(0.0, 0.0, 4.0), Vector3(0.0, 0.0, 10.0), Vector3(0.0, 0.0, 20.0)], "F")
	var result: Dictionary = Evaluator.evaluate(
		_make_enumeration(_make_lane_pair(incoming, outgoing, true)),
		Vector3.ZERO, 12.0, 12.0, _test_solver_options())
	_expect(bool(result.get("valid", false)), "multi-span lane paths evaluate successfully")
	_expect(int(result.get("geometry_pair_count", 0)) == 9,
		"two spans per lane produce four curve/curve, two curve/tangent, two tangent/curve, and one tangent/tangent query")
	_expect(int(result.get("intersection_query_count", 0)) == 9,
		"every multi-span geometry combination receives an intersection query")
	_expect(int(result.get("closest_pair_query_count", 0)) == 9,
		"every multi-span geometry combination receives a closest-pair query")
	var curve_curve_count: int = 0
	var pair_results: Array = result.get("pair_results", [])
	if pair_results.size() == 1:
		var pair_result: Dictionary = pair_results[0]
		for geometry_value in pair_result.get("geometry_pair_results", []):
			if str(geometry_value.get("geometry_pair_type", "")) == "offset_curve_curve":
				curve_curve_count += 1
	_expect(curve_curve_count == 4, "all Cartesian source-span pairs are enumerated")


func _test_search_bounds_are_required_and_invalid_inputs_rejected() -> void:
	var invalid: Dictionary = Evaluator.evaluate({}, Vector3.ZERO, 10.0, 10.0)
	_expect(not bool(invalid.get("valid", true)), "invalid enumeration result is rejected")
	var valid_enum: Dictionary = _make_enumeration({})
	var invalid_radius: Dictionary = Evaluator.evaluate(valid_enum, Vector3.ZERO, 0.0, 10.0)
	_expect(not bool(invalid_radius.get("valid", true)), "zero search radius is rejected")
	var invalid_extension: Dictionary = Evaluator.evaluate(valid_enum, Vector3.ZERO, 10.0, 0.0)
	_expect(not bool(invalid_extension.get("valid", true)), "zero tangent extension is rejected")
	var invalid_center: Dictionary = Evaluator.evaluate(
		valid_enum, Vector3(NAN, 0.0, 0.0), 10.0, 10.0)
	_expect(not bool(invalid_center.get("valid", true)), "non-finite search centre is rejected")


func _test_non_junction_enumeration_is_a_valid_empty_result() -> void:
	var result: Dictionary = Evaluator.evaluate({
		"valid": true,
		"is_junction": false,
		"node_id": 1,
		"lane_pairs": [],
	}, Vector3.ZERO, 10.0, 10.0)
	_expect(bool(result.get("valid", false)), "non-junction enumeration returns a valid empty result")
	_expect(str(result.get("status", "")) == "not_a_junction",
		"non-junction has explicit status and is not sent through the solvers")
	_expect(int(result.get("geometry_pair_count", 0)) == 0,
		"non-junction triggers no geometry solver calls")


func _test_source_geometry_is_not_mutated() -> void:
	var incoming: RoadSegment = _make_segment(
		205, Vector3(-4.0, 0.0, 0.0), Vector3(-20.0, 0.0, 0.0), "B")
	var outgoing: RoadSegment = _make_segment(
		206, Vector3(0.0, 0.0, 4.0), Vector3(0.0, 0.0, 20.0), "F")
	var incoming_point_count: int = incoming.curve.point_count
	var outgoing_point_count: int = outgoing.curve.point_count
	var incoming_start: Vector3 = incoming.curve.get_point_position(0)
	var outgoing_start: Vector3 = outgoing.curve.get_point_position(0)
	var result: Dictionary = Evaluator.evaluate(
		_make_enumeration(_make_lane_pair(incoming, outgoing, true)),
		Vector3.ZERO, 12.0, 12.0, _test_solver_options())
	_expect(bool(result.get("valid", false)), "read-only source mutation test evaluates")
	_expect(incoming.curve.point_count == incoming_point_count,
		"incoming source curve point count is unchanged")
	_expect(outgoing.curve.point_count == outgoing_point_count,
		"outgoing source curve point count is unchanged")
	_expect(incoming.curve.get_point_position(0) == incoming_start,
		"incoming source curve control points are unchanged")
	_expect(outgoing.curve.get_point_position(0) == outgoing_start,
		"outgoing source curve control points are unchanged")


func _make_enumeration(lane_pair: Dictionary) -> Dictionary:
	return {
		"valid": true,
		"is_junction": true,
		"node_id": 500,
		"lane_pairs": [lane_pair],
	}


func _make_lane_pair(
		incoming_segment: RoadSegment,
		outgoing_segment: RoadSegment,
		outgoing_follows_native: bool) -> Dictionary:
	var incoming_lane: Dictionary = _make_lane_descriptor(
		"incoming_lane", "approach_in", "incoming", incoming_segment, true, "B")
	var outgoing_lane: Dictionary = _make_lane_descriptor(
		"outgoing_lane", "approach_out", "outgoing", outgoing_segment,
		outgoing_follows_native, "F" if outgoing_follows_native else "B")
	return {
		"pair_id": "pair_in_to_out",
		"pair_index": 0,
		"incoming_lane": incoming_lane,
		"outgoing_lane": outgoing_lane,
		"incoming_approach_id": "approach_in",
		"outgoing_approach_id": "approach_out",
		"incoming_lane_id": "incoming_lane",
		"outgoing_lane_id": "outgoing_lane",
	}


func _make_lane_descriptor(
		lane_id: String,
		approach_id: String,
		movement_role: String,
		segment: RoadSegment,
		follows_native: bool,
		source_direction: String) -> Dictionary:
	var source_lane_index: int = 0
	var native_offset: float = segment.road_type.lane_right_offset(source_lane_index)
	var path_direction: String = source_direction if follows_native \
		else ("B" if source_direction == "F" else "F")
	var length: float = CurveMathScript.get_arc_length(segment.curve)
	return {
		"lane_id": lane_id,
		"approach_id": approach_id,
		"movement_role": movement_role,
		"path_total_length_m": length,
		"path_segments": [{
			"segment": segment,
			"segment_uid": segment.uid,
			"curve": segment.curve,
			"segment_from_is_start": follows_native,
			"source_lane_index": source_lane_index,
			"source_lane_direction": source_direction,
			"path_lane_direction": path_direction,
			"native_lateral_offset_m": native_offset,
			"path_lateral_offset_m": native_offset * (1.0 if follows_native else -1.0),
			"path_start_distance_m": 0.0,
			"path_end_distance_m": length,
			"segment_length_m": length,
			"span_count": segment.curve.point_count - 1,
		}],
	}


func _make_segment(uid: int, start: Vector3, finish: Vector3, lane_direction: String) -> RoadSegment:
	var direction: Vector3 = (finish - start).normalized()
	var curve := Curve3D.new()
	curve.add_point(start, Vector3.ZERO, direction * 5.0)
	curve.add_point(finish, -direction * 5.0, Vector3.ZERO)
	_curves.append(curve)
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = "test_profile_%d" % uid
	road_type.display_name = road_type.id
	road_type.lane_layout_string = lane_direction
	road_type.lane_width = 3.2
	_road_types.append(road_type)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.uid = uid
	segment.curve = curve
	segment.road_type = road_type
	_segments.append(segment)
	return segment


func _make_two_span_segment(
		uid: int, points: Array[Vector3], lane_direction: String) -> RoadSegment:
	var curve := Curve3D.new()
	for point_index in range(points.size()):
		var incoming_handle: Vector3 = Vector3.ZERO
		var outgoing_handle: Vector3 = Vector3.ZERO
		if point_index > 0:
			incoming_handle = (points[point_index - 1] - points[point_index]) * 0.5
		if point_index < points.size() - 1:
			outgoing_handle = (points[point_index + 1] - points[point_index]) * 0.5
		curve.add_point(points[point_index], incoming_handle, outgoing_handle)
	_curves.append(curve)
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = "test_profile_%d" % uid
	road_type.display_name = road_type.id
	road_type.lane_layout_string = lane_direction
	road_type.lane_width = 3.2
	_road_types.append(road_type)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.uid = uid
	segment.curve = curve
	segment.road_type = road_type
	_segments.append(segment)
	return segment


func _test_solver_options() -> Dictionary:
	return {
		"sample_count": 24,
		"closest_pair_sample_count": 16,
		"closest_pair_refinement_iterations": 20,
		"vertical_tolerance_m": 5.0,
	}


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)


func _cleanup_test_objects() -> void:
	for segment in _segments:
		if not is_instance_valid(segment):
			continue
		segment.start_node = null
		segment.end_node = null
		segment.curve = null
		segment.road_type = null
		segment.free()
	_segments.clear()
	_curves.clear()
	_road_types.clear()
