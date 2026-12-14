extends SceneTree

const Placer = preload("res://scripts/core/junction_boundary_setback_placer.gd")
const VirtualPath = preload("res://scripts/core/virtual_road_path.gd")
const RoadNodeScript = preload("res://scripts/core/road_node.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _next_node_id: int = 8000
var _nodes: Array[RoadNode] = []
var _segments: Array[RoadSegment] = []
var _curves: Array[Curve3D] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_default_setback_moves_reference_outward_by_two_metres()
	_test_configurable_setback_distance_is_used()
	_test_setback_crosses_ordinary_waypoint_on_virtual_chain()
	_test_reversed_native_segment_uses_path_outward_direction()
	_test_negative_boundary_station_uses_finite_inward_tangent()
	_test_negative_reference_can_move_back_onto_physical_path()
	_test_boundary_beyond_virtual_chain_is_rejected()
	_test_sloped_path_sample_preserves_true_three_dimensional_station()
	_test_missing_reference_is_reported_without_inventing_boundary()
	_test_invalid_negative_setback_is_rejected()
	_test_selection_and_enumeration_node_ids_must_match()
	_test_approach_identity_mismatch_is_rejected()
	_test_result_is_explicitly_read_only()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_boundary_setback_placer] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_boundary_setback_placer] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_default_setback_moves_reference_outward_by_two_metres() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var result: Dictionary = _place(fixture, 4.0, 5.0)
	_expect(bool(result.get("valid", false)), "default setback placement result is valid")
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(str(a.get("placement_status", "")) == "placed", "default setback places approach A")
	_expect(is_equal_approx(float(a.get("boundary_station_m", NAN)), 6.0),
		"default setback adds two metres to the selected reference station")
	_expect(Vector3(a.get("boundary_position", Vector3.ZERO)).distance_to(Vector3(6.0, 0.0, 0.0)) < 0.01,
		"default setback samples the correct centreline position")
	_expect(is_equal_approx(float(a.get("setback_distance_m", NAN)), 2.0),
		"default setback distance is reported as two metres")


func _test_configurable_setback_distance_is_used() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var result: Dictionary = _place(fixture, 4.0, 4.0, {"setback_distance_m": 3.5})
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(bool(result.get("valid", false)), "custom setback placement is valid")
	_expect(is_equal_approx(float(a.get("boundary_station_m", NAN)), 7.5),
		"custom setback distance is applied from the reference station")


func _test_setback_crosses_ordinary_waypoint_on_virtual_chain() -> void:
	var fixture: Dictionary = _make_fixture(10.0, 20.0)
	var result: Dictionary = _place(fixture, 9.0, 4.0)
	var a: Dictionary = _find_approach(result, "approach_a")
	var second_segment: RoadSegment = fixture["approach_a_second_segment"]
	_expect(str(a.get("placement_status", "")) == "placed",
		"setback across a virtual waypoint is accepted")
	_expect(is_equal_approx(float(a.get("boundary_station_m", NAN)), 11.0),
		"setback station remains continuous across the waypoint")
	_expect(a.get("boundary_segment") == second_segment,
		"boundary sample resolves to the second source segment")
	_expect(int(a.get("boundary_path_entry_index", -1)) == 1,
		"boundary sample records the second virtual-path entry")
	_expect(int(a.get("crossed_waypoint_count", -1)) == 1,
		"one ordinary waypoint is crossed by the setback")
	_expect(is_equal_approx(float(a.get("remaining_path_length_m", NAN)), 19.0),
		"remaining chain length is reported from the boundary station")


func _test_reversed_native_segment_uses_path_outward_direction() -> void:
	var fixture: Dictionary = _make_reversed_fixture(20.0)
	var result: Dictionary = _place(fixture, 3.0, 4.0)
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(str(a.get("placement_status", "")) == "placed",
		"reversed approach setback is accepted")
	_expect(Vector3(a.get("boundary_position", Vector3.ZERO)).distance_to(Vector3(-5.0, 0.0, 0.0)) < 0.01,
		"reversed traversal places boundary five metres outward from its port")
	_expect(Vector3(a.get("path_tangent", Vector3.ZERO)).dot(Vector3.LEFT) > 0.99,
		"reversed traversal preserves the path-oriented outward tangent")


func _test_negative_boundary_station_uses_finite_inward_tangent() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var result: Dictionary = _place(fixture, -3.0, 4.0)
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(str(a.get("placement_status", "")) == "placed",
		"boundary inside finite tangent extension is accepted")
	_expect(str(a.get("sample_source", "")) == "finite_inward_tangent_extension",
		"negative setback station is evaluated on the tangent extension")
	_expect(is_equal_approx(float(a.get("boundary_station_m", NAN)), -1.0),
		"setback moves a negative reference station outward by two metres")
	_expect(Vector3(a.get("boundary_position", Vector3.ZERO)).distance_to(Vector3(-1.0, 0.0, 0.0)) < 0.01,
		"negative station is evaluated behind the physical port")


func _test_negative_reference_can_move_back_onto_physical_path() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var result: Dictionary = _place(fixture, -1.0, 4.0)
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(str(a.get("placement_status", "")) == "placed",
		"setback from a slightly negative reference is accepted")
	_expect(str(a.get("sample_source", "")) == "virtual_road_path",
		"setback crossing station zero switches to virtual-path evaluation")
	_expect(is_equal_approx(float(a.get("boundary_station_m", NAN)), 1.0),
		"setback transitions continuously from tangent to road path")
	_expect(Vector3(a.get("boundary_position", Vector3.ZERO)).distance_to(Vector3(1.0, 0.0, 0.0)) < 0.01,
		"post-transition position is sampled from the physical road")


func _test_boundary_beyond_virtual_chain_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var result: Dictionary = _place(fixture, 19.0, 4.0)
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(str(a.get("placement_status", "")) == "rejected",
		"boundary beyond the available virtual chain is rejected")
	_expect(str(a.get("reason", "")) == "setback_station_exceeds_virtual_approach_path",
		"out-of-chain rejection has a specific diagnostic")
	_expect(int(result.get("rejected_approach_count", 0)) == 1,
		"rejected approach is counted in the top-level result")


func _test_sloped_path_sample_preserves_true_three_dimensional_station() -> void:
	var fixture: Dictionary = _make_sloped_fixture()
	var result: Dictionary = _place(fixture, 4.0, 4.0)
	var a: Dictionary = _find_approach(result, "approach_a")
	var position: Vector3 = a.get("boundary_position", Vector3.ZERO)
	_expect(str(a.get("placement_status", "")) == "placed",
		"sloped boundary placement is accepted")
	_expect(absf(position.y) > 0.1,
		"sloped path sampling preserves elevation at the boundary station")
	_expect(is_equal_approx(position.distance_to(Vector3.ZERO), 6.0),
		"setback station follows true three-dimensional arc length")


func _test_missing_reference_is_reported_without_inventing_boundary() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var selection: Dictionary = fixture["selection"]
	var approach_results: Array = selection["approach_results"]
	var approach_a: Dictionary = approach_results[0]
	approach_a["selection_status"] = "no_elevation_compatible_candidate"
	approach_a["selected_reference"] = {}
	approach_a["reference_station_m"] = NAN
	selection["approach_results"] = approach_results
	var result: Dictionary = Placer.place(selection, fixture["enumeration"])
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(bool(result.get("valid", false)), "missing reference does not invalidate other approaches")
	_expect(str(a.get("placement_status", "")) == "no_reference",
		"approach without reference receives explicit no-reference status")
	_expect(int(result.get("missing_reference_approach_count", 0)) == 1,
		"missing reference is counted")


func _test_invalid_negative_setback_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var result: Dictionary = _place(fixture, 4.0, 4.0, {"setback_distance_m": -0.5})
	_expect(not bool(result.get("valid", false)), "negative setback distance is rejected")
	_expect(str(result.get("reason", "")) == "setback_distance_must_be_finite_and_non_negative",
		"invalid setback distance has a specific diagnostic")


func _test_selection_and_enumeration_node_ids_must_match() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var enumeration: Dictionary = fixture["enumeration"]
	enumeration["node_id"] = 701
	var result: Dictionary = Placer.place(fixture["selection"], enumeration)
	_expect(not bool(result.get("valid", false)), "mismatched node IDs are rejected")


func _test_approach_identity_mismatch_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var selection: Dictionary = fixture["selection"]
	var approaches: Array = selection["approach_results"]
	var approach_a: Dictionary = approaches[0]
	approach_a["segment_uid"] = 99999
	approaches[0] = approach_a
	selection["approach_results"] = approaches
	var result: Dictionary = Placer.place(selection, fixture["enumeration"])
	var a: Dictionary = _find_approach(result, "approach_a")
	_expect(bool(result.get("valid", false)), "one bad approach does not invalidate other approaches")
	_expect(str(a.get("placement_status", "")) == "rejected",
		"stale physical approach identity is rejected")


func _test_result_is_explicitly_read_only() -> void:
	var fixture: Dictionary = _make_fixture(20.0)
	var result: Dictionary = _place(fixture, 4.0, 4.0)
	_expect(bool(result.get("is_read_only", false)), "top-level placement result is read-only")
	for approach_result_value in result.get("approach_results", []):
		var approach_result: Dictionary = approach_result_value
		_expect(bool(approach_result.get("is_read_only", false)),
			"each approach placement result is marked read-only")


func _place(
		fixture: Dictionary,
		station_a: float,
		station_b: float,
		options: Dictionary = {}) -> Dictionary:
	var selection: Dictionary = fixture["selection"]
	var approaches: Array = selection["approach_results"]
	for index in range(approaches.size()):
		var approach_result: Dictionary = approaches[index]
		var station: float = station_a if str(approach_result["approach_id"]) == "approach_a" else station_b
		var reference: Dictionary = {
			"candidate_id": "candidate_%s" % str(approach_result["approach_id"]),
			"pair_id": "pair_%s" % str(approach_result["approach_id"]),
			"approach_id": str(approach_result["approach_id"]),
			"candidate_kind": "intersection",
			"station_m": station,
		}
		approach_result["selection_status"] = "selected"
		approach_result["selection_rule"] = "furthest_inside_physical_segment"
		approach_result["selected_reference"] = reference
		approach_result["reference_station_m"] = station
		approaches[index] = approach_result
	selection["approach_results"] = approaches
	fixture["selection"] = selection
	return Placer.place(selection, fixture["enumeration"], options)


func _make_fixture(first_length: float, second_length: float = 0.0) -> Dictionary:
	var approach_a: Dictionary = _make_approach(
		"approach_a", Vector3.ZERO, Vector3(first_length, 0.0, 0.0), true, second_length)
	var approach_b: Dictionary = _make_approach(
		"approach_b", Vector3.ZERO, Vector3(0.0, 0.0, 20.0), true)
	return _make_pair_fixture(approach_a, approach_b)


func _make_reversed_fixture(length_m: float) -> Dictionary:
	var approach_a: Dictionary = _make_approach(
		"approach_a", Vector3(-length_m, 0.0, 0.0), Vector3.ZERO, false)
	var approach_b: Dictionary = _make_approach(
		"approach_b", Vector3.ZERO, Vector3(0.0, 0.0, 20.0), true)
	return _make_pair_fixture(approach_a, approach_b)


func _make_sloped_fixture() -> Dictionary:
	var approach_a: Dictionary = _make_approach(
		"approach_a", Vector3.ZERO, Vector3(20.0, 10.0, 0.0), true)
	var approach_b: Dictionary = _make_approach(
		"approach_b", Vector3.ZERO, Vector3(0.0, 0.0, 20.0), true)
	return _make_pair_fixture(approach_a, approach_b)


func _make_pair_fixture(approach_a: Dictionary, approach_b: Dictionary) -> Dictionary:
	var enumeration: Dictionary = {
		"valid": true,
		"is_junction": true,
		"status": "enumerated",
		"node_id": 700,
		"approaches": [approach_a, approach_b],
		"is_read_only": true,
	}
	var selection_approaches: Array[Dictionary] = []
	for approach in [approach_a, approach_b]:
		var approach_path: VirtualRoadPath = approach["path"]
		var approach_entries: Array[Dictionary] = approach_path.get_entries()
		selection_approaches.append({
			"approach_id": approach["approach_id"],
			"segment": approach["segment"],
			"segment_uid": approach["segment_uid"],
			"endpoint_is_start": approach["endpoint_is_start"],
			"physical_port": approach["physical_port"],
			"outward_tangent": approach["outward_tangent"],
			"physical_segment_length_m": float(approach_entries[0]["length"]),
			"path_total_length_m": approach["path_total_length_m"],
			"selection_status": "selected",
			"selection_rule": "furthest_inside_physical_segment",
			"selected_reference": {
				"candidate_id": "initial_%s" % str(approach["approach_id"]),
				"pair_id": "initial_pair_%s" % str(approach["approach_id"]),
				"approach_id": str(approach["approach_id"]),
				"candidate_kind": "intersection",
				"station_m": 4.0,
			},
			"reference_station_m": 4.0,
			"is_read_only": true,
		})
	var selection: Dictionary = {
		"valid": true,
		"status": "selected",
		"node_id": 700,
		"approach_results": selection_approaches,
		"tangent_extension_m": 8.0,
		"is_read_only": true,
	}
	var fixture := {"enumeration": enumeration, "selection": selection, "approach_a": approach_a}
	if approach_a.has("second_segment"):
		fixture["approach_a_second_segment"] = approach_a["second_segment"]
	return fixture


func _make_approach(
		approach_id: String,
		start_position: Vector3,
		end_position: Vector3,
		endpoint_is_start: bool,
		second_length: float = 0.0) -> Dictionary:
	var start_node: RoadNode
	var end_node: RoadNode
	var second_segment: RoadSegment = null
	var road_type: RoadType = _make_road_type(approach_id)
	if endpoint_is_start:
		start_node = _make_node(start_position)
		end_node = _make_node(end_position, second_length > 0.0)
	else:
		start_node = _make_node(start_position, second_length > 0.0)
		end_node = _make_node(end_position)
	var segment: RoadSegment = _connect_line(start_node, end_node, road_type)
	if second_length > 0.0:
		var far_position: Vector3
		if endpoint_is_start:
			far_position = end_position + (end_position - start_position).normalized() * second_length
			var far_node: RoadNode = _make_node(far_position)
			second_segment = _connect_line(end_node, far_node, road_type)
		else:
			far_position = start_position + (start_position - end_position).normalized() * second_length
			var far_node: RoadNode = _make_node(far_position)
			second_segment = _connect_line(far_node, start_node, road_type)
	var path: VirtualRoadPath = VirtualPath.build(segment, endpoint_is_start)
	var lanes: Array[Dictionary] = []
	for lane_index in range(road_type.lane_count()):
		var native_offset: float = road_type.lane_right_offset(lane_index)
		var path_offset: float = native_offset if endpoint_is_start else -native_offset
		lanes.append({
			"lane_id": "%s:lane:%d" % [approach_id, lane_index],
			"approach_id": approach_id,
			"path_lane_index": lane_index,
			"path_lane_direction": "F" if lane_index == 0 else "B",
			"path_lateral_offset_m": path_offset,
		})
	return {
		"approach_id": approach_id,
		"segment": segment,
		"segment_uid": segment.uid,
		"endpoint_is_start": endpoint_is_start,
		"physical_port": segment.get_endpoint_position(endpoint_is_start),
		"outward_tangent": segment.get_endpoint_outward_tangent(endpoint_is_start),
		"path": path,
		"path_total_length_m": path.total_length,
		"path_stop_reason": path.stop_reason,
		"lanes": lanes,
		"second_segment": second_segment,
	}


func _connect_line(start: RoadNode, finish: RoadNode, road_type: RoadType) -> RoadSegment:
	var curve := Curve3D.new()
	var delta: Vector3 = finish.position - start.position
	curve.add_point(start.position)
	curve.add_point(finish.position)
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


func _find_approach(result: Dictionary, approach_id: String) -> Dictionary:
	for approach_value in result.get("approach_results", []):
		if str(approach_value.get("approach_id", "")) == approach_id:
			return approach_value
	return {}


func _cleanup_test_objects() -> void:
	for segment in _segments:
		if is_instance_valid(segment):
			segment.free()
	_nodes.clear()
	_curves.clear()
	_road_types.clear()


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		push_error("[FAIL] %s" % description)
		_failures += 1
