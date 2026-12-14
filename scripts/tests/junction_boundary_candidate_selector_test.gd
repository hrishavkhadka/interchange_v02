extends SceneTree

const Selector = preload("res://scripts/core/junction_boundary_candidate_selector.gd")
const VirtualPath = preload("res://scripts/core/virtual_road_path.gd")
const OffsetGeometry = preload("res://scripts/core/offset_curve_geometry.gd")
const CurveMathScript = preload("res://scripts/core/curve_math.gd")
const RoadNodeScript = preload("res://scripts/core/road_node.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _next_node_id: int = 7000
var _nodes: Array[RoadNode] = []
var _segments: Array[RoadSegment] = []
var _curves: Array[Curve3D] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_furthest_candidate_inside_physical_segment_wins()
	_test_curved_offset_candidate_projects_to_centreline()
	_test_non_dictionary_candidate_counts_both_sides_as_rejected()
	_test_inside_candidate_beats_candidate_beyond_far_edge()
	_test_no_inside_candidate_uses_nearest_interval_then_residual()
	_test_reversed_native_segment_maps_station_from_physical_port()
	_test_waypoint_chain_candidate_maps_to_continuous_path_station()
	_test_tangent_candidate_projects_to_negative_centreline_station()
	_test_grade_separated_candidates_are_not_selected()
	_test_candidate_kind_remains_distinguishable()
	_test_candidate_side_with_wrong_approach_identity_is_rejected()
	_test_node_ids_must_match()
	_test_duplicate_approach_ids_are_rejected()
	_test_non_junction_returns_empty_selection()
	_test_no_candidates_returns_valid_missing_selections()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_boundary_candidate_selector] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_boundary_candidate_selector] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_furthest_candidate_inside_physical_segment_wins() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var a: Dictionary = fixture["approach_a"]
	var b: Dictionary = fixture["approach_b"]
	var candidates: Array[Dictionary] = [
		_make_pair_candidate("inside_4", "pair_4",
			_make_curve_side(a, 0, 0, 0.2, 2.0, "lane_a_0", "incoming"),
			_make_curve_side(b, 0, 0, 0.25, 1.0, "lane_b_0", "outgoing")),
		_make_pair_candidate("inside_15", "pair_15",
			_make_curve_side(a, 0, 0, 0.75, 3.0, "lane_a_1", "incoming"),
			_make_curve_side(b, 0, 0, 0.30, 1.0, "lane_b_1", "outgoing")),
	]
	var result: Dictionary = _select(fixture, candidates)
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	_expect(bool(result.get("valid", false)), "valid candidate selection result is returned")
	_expect(str(result.get("status", "")) == "selected", "all approaches receive a reference candidate")
	_expect(str(selected.get("selection_rule", "")) == "furthest_inside_physical_segment",
		"inside candidates use the furthest-inside selection rule")
	_expect(absf(float(selected.get("reference_station_m", -1.0)) - 15.0) < 0.01,
		"candidate at station 15 is selected over candidate at station 4")
	_expect(absf(float(selected.get("selected_reference", {}).get("perpendicular_residual_m", -1.0)) - 3.0) < 0.01,
		"selected record retains its lane-to-centreline residual")


func _test_curved_offset_candidate_projects_to_centreline() -> void:
	var fixture: Dictionary = _make_curved_fixture()
	var a: Dictionary = fixture["approach_a"]
	var b: Dictionary = fixture["approach_b"]
	var candidate: Dictionary = _make_pair_candidate("curved_midpoint", "pair_curved",
		_make_curve_side(a, 0, 0, 0.5, 2.0, "lane_curved", "incoming"),
		_make_curve_side(b, 0, 0, 0.25, 0.0, "lane_b_curved", "outgoing"))
	var result: Dictionary = _select(fixture, [candidate])
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	var reference: Dictionary = selected.get("selected_reference", {})
	var approach_segment: RoadSegment = a["segment"]
	var expected_station: float = CurveMathScript.parameter_to_distance(
		approach_segment.curve, 0, 0.5)
	var projected_position: Vector3 = reference.get("projected_centerline_position", Vector3.ZERO)
	_expect(bool(result.get("valid", false)), "curved centreline candidate is accepted")
	_expect(absf(float(reference.get("projection_parameter_t", -1.0)) - 0.5) < 0.002,
		"curved offset candidate projects to its symmetric centreline parameter")
	_expect(absf(float(reference.get("station_m", -1.0)) - expected_station) < 0.02,
		"curved projection station uses true centreline arc length")
	_expect(projected_position.distance_to(Vector3(10.0, 0.0, 4.5)) < 0.02,
		"curved offset candidate retains the projected centreline position")
	_expect(absf(float(reference.get("signed_lateral_residual_m", 0.0)) - 2.0) < 0.02,
		"curved projection retains its signed lateral residual")
	_expect(absf(float(reference.get("longitudinal_residual_m", INF))) < 0.02,
		"curved projection residual is perpendicular to the centreline tangent")


func _test_non_dictionary_candidate_counts_both_sides_as_rejected() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var result: Dictionary = _select(fixture, ["not_a_candidate_dictionary"])
	_expect(bool(result.get("valid", false)), "malformed candidate record is rejected without invalidating the result")
	_expect(int(result.get("candidate_side_count", -1)) == 2,
		"malformed candidate still represents two expected lane sides")
	_expect(int(result.get("rejected_candidate_side_count", -1)) == 2,
		"both missing lane sides are counted as rejected")


func _test_inside_candidate_beats_candidate_beyond_far_edge() -> void:
	var fixture: Dictionary = _make_chain_fixture(10.0, 10.0)
	var a: Dictionary = fixture["approach_a"]
	var b: Dictionary = fixture["approach_b"]
	var candidates: Array[Dictionary] = [
		_make_pair_candidate("inside_9", "pair_inside",
			_make_curve_side(a, 0, 0, 0.9, 3.0, "lane_inside", "incoming"),
			_make_curve_side(b, 0, 0, 0.3, 0.0, "lane_b_inside", "outgoing")),
		_make_pair_candidate("outside_15", "pair_outside",
			_make_curve_side(a, 1, 0, 0.5, 0.2, "lane_outside", "incoming"),
			_make_curve_side(b, 0, 0, 0.4, 0.0, "lane_b_outside", "outgoing")),
	]
	var result: Dictionary = _select(fixture, candidates)
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	_expect(absf(float(selected.get("reference_station_m", -1.0)) - 9.0) < 0.02,
		"an inside candidate is selected even when an outside candidate is nearby")
	_expect(str(selected.get("selection_rule", "")) == "furthest_inside_physical_segment",
		"presence of any inside candidate prevents outside fallback selection")


func _test_no_inside_candidate_uses_nearest_interval_then_residual() -> void:
	var fixture: Dictionary = _make_chain_fixture(10.0, 10.0)
	var a: Dictionary = fixture["approach_a"]
	var b: Dictionary = fixture["approach_b"]
	var tangent_side: Dictionary = _make_tangent_side(
		a, -3.0, 2.0, "lane_before", "incoming")
	var beyond_side: Dictionary = _make_curve_side(
		a, 1, 0, 0.3, 0.5, "lane_after", "incoming")
	var candidates: Array[Dictionary] = [
		_make_pair_candidate("before_start", "pair_before", tangent_side,
			_make_curve_side(b, 0, 0, 0.25, 0.0, "lane_b_before", "outgoing")),
		_make_pair_candidate("after_end", "pair_after", beyond_side,
			_make_curve_side(b, 0, 0, 0.35, 0.0, "lane_b_after", "outgoing")),
	]
	var result: Dictionary = _select(fixture, candidates)
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	_expect(str(selected.get("selection_rule", "")) == "nearest_to_physical_segment_interval",
		"when no candidate is inside, fallback uses distance to the segment interval")
	_expect(absf(float(selected.get("reference_station_m", -1.0)) - 13.0) < 0.02,
		"equal interval distance is broken by the smaller perpendicular residual")
	_expect(absf(float(selected.get("selected_reference", {}).get(
		"perpendicular_residual_m", -1.0)) - 0.5) < 0.02,
		"fallback retains the selected candidate's perpendicular residual")


func _test_reversed_native_segment_maps_station_from_physical_port() -> void:
	var fixture: Dictionary = _make_reversed_fixture(20.0)
	var a: Dictionary = fixture["approach_a"]
	var b: Dictionary = fixture["approach_b"]
	var candidate: Dictionary = _make_pair_candidate("reversed_station", "pair_reversed",
		_make_curve_side(a, 0, 0, 0.25, 2.0, "lane_reversed", "incoming"),
		_make_curve_side(b, 0, 0, 0.25, 0.0, "lane_b_reversed", "outgoing"))
	var result: Dictionary = _select(fixture, [candidate])
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	_expect(absf(float(selected.get("reference_station_m", -1.0)) - 15.0) < 0.02,
		"reversed native traversal maps curve distance to outward path station")
	_expect(bool(selected.get("selected_reference", {}).get("station_m", -1.0) > 0.0),
		"reversed candidate is measured away from the physical junction port")


func _test_waypoint_chain_candidate_maps_to_continuous_path_station() -> void:
	var fixture: Dictionary = _make_chain_fixture(10.0, 10.0)
	var a: Dictionary = fixture["approach_a"]
	var b: Dictionary = fixture["approach_b"]
	var candidate: Dictionary = _make_pair_candidate("chain_station_15", "pair_chain",
		_make_curve_side(a, 1, 0, 0.5, 1.5, "lane_chain", "incoming"),
		_make_curve_side(b, 0, 0, 0.25, 0.0, "lane_b_chain", "outgoing"))
	var result: Dictionary = _select(fixture, [candidate])
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	_expect(absf(float(selected.get("reference_station_m", -1.0)) - 15.0) < 0.02,
		"candidate on the second segment maps to its continuous virtual-path station")
	_expect(absf(float(selected.get("physical_segment_length_m", -1.0)) - 10.0) < 0.02,
		"physical target interval remains the first segment attached to the junction")
	_expect(str(selected.get("selection_rule", "")) == "nearest_to_physical_segment_interval",
		"candidate beyond the physical port segment uses the interval fallback")


func _test_tangent_candidate_projects_to_negative_centreline_station() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var a: Dictionary = fixture["approach_a"]
	var b: Dictionary = fixture["approach_b"]
	var candidate: Dictionary = _make_pair_candidate("tangent_minus_4", "pair_tangent",
		_make_tangent_side(a, -4.0, 2.0, "lane_tangent", "incoming"),
		_make_curve_side(b, 0, 0, 0.25, 0.0, "lane_b_tangent", "outgoing"))
	var result: Dictionary = _select(fixture, [candidate])
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	_expect(absf(float(selected.get("reference_station_m", 0.0)) + 4.0) < 0.02,
		"finite inward tangent candidate projects to a negative centreline station")
	_expect(str(selected.get("selection_rule", "")) == "nearest_to_physical_segment_interval",
		"negative tangent candidate is used only when no candidate lies in the physical segment")


func _test_grade_separated_candidates_are_not_selected() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var grade_candidate: Dictionary = _make_pair_candidate("grade_only", "pair_grade",
		_make_curve_side(fixture["approach_a"], 0, 0, 0.5, 1.0, "lane_grade_a", "incoming"),
		_make_curve_side(fixture["approach_b"], 0, 0, 0.5, 1.0, "lane_grade_b", "outgoing"))
	grade_candidate["is_elevation_compatible"] = false
	grade_candidate["is_grade_separated"] = true
	var result: Dictionary = _select(fixture, [], [grade_candidate])
	_expect(bool(result.get("valid", false)), "grade-separated-only result remains valid")
	_expect(str(result.get("status", "")) == "no_compatible_candidates",
		"grade-separated candidates cannot supply boundary references")
	_expect(int(result.get("grade_separated_candidate_count", 0)) == 1,
		"grade-separated diagnostics remain counted")
	_expect(result.get("grade_separated_candidates", []).size() == 1,
		"grade-separated source candidate records remain available for diagnostics")


func _test_candidate_kind_remains_distinguishable() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var actual: Dictionary = _make_pair_candidate("actual_at_12", "pair_actual",
		_make_curve_side(fixture["approach_a"], 0, 0, 0.6, 1.0, "lane_actual", "incoming"),
		_make_curve_side(fixture["approach_b"], 0, 0, 0.5, 0.0, "lane_b_actual", "outgoing"),
		"intersection")
	var closest: Dictionary = _make_pair_candidate("closest_at_12", "pair_closest",
		_make_curve_side(fixture["approach_a"], 0, 0, 0.6, 1.0, "lane_closest", "incoming"),
		_make_curve_side(fixture["approach_b"], 0, 0, 0.5, 0.0, "lane_b_closest", "outgoing"),
		"closest_approach")
	var result: Dictionary = _select(fixture, [actual, closest])
	var selected: Dictionary = _find_approach_result(result, "approach_a")
	_expect(str(selected.get("selected_reference", {}).get("candidate_kind", "")) == "intersection",
		"actual intersection wins deterministic tie without erasing candidate kind")
	_expect(str(selected.get("selected_reference", {}).get("candidate_kind", "")) != "closest_approach",
		"closest-approach fallback is not silently relabelled as an intersection")


func _test_candidate_side_with_wrong_approach_identity_is_rejected() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var candidate: Dictionary = _make_pair_candidate("bad_approach", "pair_bad",
		_make_curve_side(fixture["approach_a"], 0, 0, 0.5, 1.0, "lane_bad_a", "incoming"),
		_make_curve_side(fixture["approach_b"], 0, 0, 0.5, 0.0, "lane_bad_b", "outgoing"))
	candidate["incoming_approach_id"] = "forged_approach"
	var result: Dictionary = _select(fixture, [candidate])
	_expect(bool(result.get("valid", false)), "one malformed candidate side does not invalidate other approaches")
	_expect(int(result.get("rejected_candidate_side_count", 0)) == 1,
		"mismatched candidate side is explicitly rejected")
	_expect(int(result.get("selected_approach_count", 0)) == 1,
		"the unaffected outgoing approach still receives a reference candidate")


func _test_node_ids_must_match() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var consolidated: Dictionary = _make_consolidated([])
	consolidated["node_id"] = 99999
	var result: Dictionary = Selector.select(fixture["enumeration"], consolidated)
	_expect(not bool(result.get("valid", true)), "results from different logical nodes are rejected")
	_expect(str(result.get("reason", "")) == "enumeration_and_consolidation_node_ids_do_not_match",
		"node mismatch has a specific diagnostic")


func _test_duplicate_approach_ids_are_rejected() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var enumeration: Dictionary = fixture["enumeration"].duplicate(false)
	enumeration["approaches"] = [fixture["approach_a"], fixture["approach_a"]]
	var result: Dictionary = Selector.select(enumeration, _make_consolidated([]))
	_expect(not bool(result.get("valid", true)), "duplicate physical approach identities are rejected")


func _test_non_junction_returns_empty_selection() -> void:
	var enumeration: Dictionary = {"valid": true, "is_junction": false, "status": "not_a_junction",
		"node_id": 7, "is_read_only": true}
	var consolidated: Dictionary = {"valid": true, "status": "not_a_junction", "node_id": 7,
		"is_read_only": true, "grade_separated_candidate_count": 0}
	var result: Dictionary = Selector.select(enumeration, consolidated)
	_expect(bool(result.get("valid", false)), "non-junction is a valid empty selection")
	_expect(str(result.get("status", "")) == "not_a_junction", "non-junction status is preserved")


func _test_no_candidates_returns_valid_missing_selections() -> void:
	var fixture: Dictionary = _make_basic_fixture(20.0)
	var result: Dictionary = _select(fixture, [])
	_expect(bool(result.get("valid", false)), "empty compatible candidate set is valid")
	_expect(str(result.get("status", "")) == "no_compatible_candidates",
		"empty candidate set reports missing compatible candidates")
	_expect(int(result.get("selected_approach_count", -1)) == 0,
		"no approach receives an invented boundary reference")
	_expect(int(result.get("missing_approach_count", -1)) == 2,
		"every physical approach without candidates is reported")


func _select(fixture: Dictionary, candidates: Array, grade_separated: Array = []) -> Dictionary:
	return Selector.select(fixture["enumeration"], _make_consolidated(candidates, grade_separated), {
		"projection_samples_per_span": 48,
		"projection_refinement_iterations": 32,
	})


func _make_consolidated(candidates: Array, grade_separated: Array = []) -> Dictionary:
	return {
		"valid": true,
		"status": "consolidated",
		"node_id": 700,
		"elevation_compatible_candidates": candidates,
		"grade_separated_candidates": grade_separated,
		"grade_separated_candidate_count": grade_separated.size(),
		"vertical_tolerance_m": 5.0,
		"tangent_extension_m": 8.0,
		"is_read_only": true,
	}


func _make_basic_fixture(length_m: float) -> Dictionary:
	var approach_a: Dictionary = _make_straight_approach("approach_a", Vector3.ZERO,
		Vector3(length_m, 0.0, 0.0), true)
	var approach_b: Dictionary = _make_straight_approach("approach_b", Vector3.ZERO,
		Vector3(0.0, 0.0, length_m), true)
	return _make_fixture(approach_a, approach_b)


func _make_curved_fixture() -> Dictionary:
	var start_node: RoadNode = _make_node(Vector3.ZERO)
	var end_node: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	var road_type: RoadType = _make_road_type("curved_approach")
	var curve := Curve3D.new()
	curve.add_point(start_node.position)
	curve.add_point(end_node.position)
	curve.set_point_out(0, Vector3(5.0, 0.0, 6.0))
	curve.set_point_in(1, Vector3(-5.0, 0.0, 6.0))
	_curves.append(curve)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.start_node = start_node
	segment.end_node = end_node
	segment.road_type = road_type
	segment.curve = curve
	_segments.append(segment)
	start_node.add_segment_end(segment, true)
	end_node.add_segment_end(segment, false)
	var path: VirtualRoadPath = VirtualPath.build(segment, true)
	var approach_a: Dictionary = _make_approach_record("approach_a", segment, true, path)
	var approach_b: Dictionary = _make_straight_approach("approach_b", Vector3.ZERO,
		Vector3(0.0, 0.0, 20.0), true)
	return _make_fixture(approach_a, approach_b)


func _make_reversed_fixture(length_m: float) -> Dictionary:
	var approach_a: Dictionary = _make_straight_approach("approach_a", Vector3(length_m, 0.0, 0.0),
		Vector3.ZERO, false)
	var approach_b: Dictionary = _make_straight_approach("approach_b", Vector3.ZERO,
		Vector3(0.0, 0.0, length_m), true)
	return _make_fixture(approach_a, approach_b)


func _make_chain_fixture(first_length: float, second_length: float) -> Dictionary:
	var port: RoadNode = _make_node(Vector3.ZERO)
	var waypoint: RoadNode = _make_node(Vector3(first_length, 0.0, 0.0), true)
	var far: RoadNode = _make_node(Vector3(first_length + second_length, 0.0, 0.0))
	var road_type: RoadType = _make_road_type("chain_type")
	var first: RoadSegment = _connect_line(port, waypoint, road_type)
	_connect_line(waypoint, far, road_type)
	var path: VirtualRoadPath = VirtualPath.build(first, true)
	var approach_a: Dictionary = _make_approach_record("approach_a", first, true, path)
	var approach_b: Dictionary = _make_straight_approach("approach_b", Vector3.ZERO,
		Vector3(0.0, 0.0, 20.0), true)
	return _make_fixture(approach_a, approach_b)


func _make_fixture(approach_a: Dictionary, approach_b: Dictionary) -> Dictionary:
	var enumeration: Dictionary = {
		"valid": true,
		"is_junction": true,
		"status": "enumerated",
		"node_id": 700,
		"approaches": [approach_a, approach_b],
		"is_read_only": true,
	}
	return {"enumeration": enumeration, "approach_a": approach_a, "approach_b": approach_b}


func _make_straight_approach(
		approach_id: String, start_position: Vector3, end_position: Vector3,
		endpoint_is_start: bool) -> Dictionary:
	var start_node: RoadNode = _make_node(start_position)
	var end_node: RoadNode = _make_node(end_position)
	var road_type: RoadType = _make_road_type(approach_id)
	var segment: RoadSegment = _connect_line(start_node, end_node, road_type)
	var path: VirtualRoadPath = VirtualPath.build(segment, endpoint_is_start)
	return _make_approach_record(approach_id, segment, endpoint_is_start, path)


func _make_approach_record(
		approach_id: String, segment: RoadSegment, endpoint_is_start: bool,
		path: VirtualRoadPath) -> Dictionary:
	return {
		"approach_id": approach_id,
		"segment": segment,
		"segment_uid": segment.uid,
		"endpoint_is_start": endpoint_is_start,
		"physical_port": segment.get_endpoint_position(endpoint_is_start),
		"outward_tangent": segment.get_endpoint_outward_tangent(endpoint_is_start),
		"path": path,
		"path_total_length_m": path.total_length,
	}


func _make_curve_side(
		approach: Dictionary, segment_path_index: int, span_index: int, t: float,
		lateral_offset: float, lane_id: String, role: String) -> Dictionary:
	var path: VirtualRoadPath = approach["path"]
	var entry: Dictionary = path.get_entries()[segment_path_index]
	var segment: RoadSegment = entry["segment"]
	var evaluated: Dictionary = OffsetGeometry.evaluate(
		segment.curve, span_index, t, lateral_offset)
	var native_distance: float = CurveMathScript.parameter_to_distance(segment.curve, span_index, t)
	var station: float = float(entry["start_distance"]) + native_distance if bool(entry["from_is_start"]) \
		else float(entry["start_distance"]) + float(entry["length"]) - native_distance
	var source: Dictionary = {
		"geometry_type": "offset_curve_span",
		"lane_id": lane_id,
		"approach_id": str(approach["approach_id"]),
		"movement_role": role,
		"span_id": "%s:%d:%d" % [lane_id, segment.get_instance_id(), span_index],
		"segment": segment,
		"segment_uid": segment.uid,
		"segment_instance_id": segment.get_instance_id(),
		"segment_path_index": segment_path_index,
		"source_span_index": span_index,
		"segment_from_is_start": bool(entry["from_is_start"]),
		"curve_t": t,
		"native_lateral_offset_m": lateral_offset,
		"path_station_m": station,
	}
	return {"position": evaluated["position"], "source": source}


func _make_tangent_side(
		approach: Dictionary, station_m: float, lateral_offset: float,
		lane_id: String, role: String) -> Dictionary:
	var port: Vector3 = approach["physical_port"]
	var outward: Vector3 = Vector3(approach["outward_tangent"]).normalized()
	var right_xz := Vector2(-outward.z, outward.x).normalized()
	var lateral: Vector3 = Vector3(right_xz.x, 0.0, right_xz.y) * lateral_offset
	var position: Vector3 = port + outward * station_m + lateral
	var path: VirtualRoadPath = approach["path"]
	var entry: Dictionary = path.get_entries()[0]
	var segment: RoadSegment = entry["segment"]
	var source: Dictionary = {
		"geometry_type": "junction_port_tangent",
		"lane_id": lane_id,
		"approach_id": str(approach["approach_id"]),
		"movement_role": role,
		"tangent_id": "%s:tangent" % lane_id,
		"segment": segment,
		"segment_uid": segment.uid,
		"segment_instance_id": segment.get_instance_id(),
		"source_lane_index": 0,
		"native_lateral_offset_m": lateral_offset,
		"path_lateral_offset_m": lateral_offset,
		"source_span_index": 0,
		"curve_t": 0.0 if bool(approach["endpoint_is_start"]) else 1.0,
		"tangent_station_m": absf(station_m),
		"path_station_m": station_m,
	}
	return {"position": position, "source": source}


func _make_pair_candidate(
		candidate_id: String, pair_id: String, incoming_side: Dictionary,
		outgoing_side: Dictionary, kind: String = "intersection") -> Dictionary:
	var incoming_source: Dictionary = incoming_side["source"]
	var outgoing_source: Dictionary = outgoing_side["source"]
	return {
		"candidate_id": candidate_id,
		"pair_id": pair_id,
		"candidate_kind": kind,
		"incoming_approach_id": str(incoming_source["approach_id"]),
		"outgoing_approach_id": str(outgoing_source["approach_id"]),
		"incoming_lane_id": str(incoming_source["lane_id"]),
		"outgoing_lane_id": str(outgoing_source["lane_id"]),
		"source_incoming": incoming_source,
		"source_outgoing": outgoing_source,
		"position_incoming": incoming_side["position"],
		"position_outgoing": outgoing_side["position"],
		"is_elevation_compatible": true,
		"is_grade_separated": false,
		"is_actual_intersection": kind == "intersection",
		"is_coincident_interval": kind == "coincident_interval",
	}


func _find_approach_result(result: Dictionary, approach_id: String) -> Dictionary:
	for approach_value in result.get("approach_results", []):
		if str(approach_value.get("approach_id", "")) == approach_id:
			return approach_value
	return {}


func _connect_line(start: RoadNode, finish: RoadNode, road_type: RoadType) -> RoadSegment:
	var curve := Curve3D.new()
	var delta: Vector3 = finish.position - start.position
	curve.add_point(start.position)
	curve.add_point(finish.position)
	# Equal one-third control handles keep this straight span linear in t, so
	# the test fixtures' expected station values match true arc length.
	curve.set_point_out(0, delta / 3.0)
	curve.set_point_in(1, -delta / 3.0)
	_curves.append(curve)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.start_node = start
	segment.end_node = finish
	segment.road_type = road_type
	segment.curve = curve
	_segments.append(segment)
	start.add_segment_end(segment, true)
	finish.add_segment_end(segment, false)
	return segment


func _make_node(position: Vector3, is_waypoint: bool = false) -> RoadNode:
	var node: RoadNode = RoadNodeScript.new(position, _next_node_id)
	_next_node_id += 1
	node.is_waypoint = is_waypoint
	_nodes.append(node)
	return node


func _make_road_type(profile_id: String) -> RoadType:
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = profile_id
	road_type.display_name = profile_id
	road_type.lane_layout_string = "FB"
	road_type.lane_width = 3.2
	road_type.speed_limit_kmh = 50.0
	road_type.slab_thickness = 0.2
	_road_types.append(road_type)
	return road_type


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)


func _cleanup_test_objects() -> void:
	for node in _nodes:
		if is_instance_valid(node):
			node.segment_ends.clear()
	for segment in _segments:
		if not is_instance_valid(segment):
			continue
		segment.start_node = null
		segment.end_node = null
		segment.curve = null
		segment.road_type = null
		segment.free()
	_segments.clear()
	_nodes.clear()
	_curves.clear()
	_road_types.clear()
