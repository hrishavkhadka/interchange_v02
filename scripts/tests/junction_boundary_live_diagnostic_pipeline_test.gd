extends SceneTree

const Pipeline = preload("res://scripts/core/junction_boundary_live_diagnostic_pipeline.gd")
const RoadNodeScript = preload("res://scripts/core/road_node.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _next_node_id: int = 1
var _next_segment_uid: int = 1
var _nodes: Array[RoadNode] = []
var _segments: Array[RoadSegment] = []
var _road_types: Array[RoadType] = []
var _curves: Array[Curve3D] = []


func _initialize() -> void:
	_test_requires_explicit_extent_and_clearance_settings()
	_test_empty_graph_is_a_valid_no_junction_scan()
	_test_non_junction_nodes_are_skipped_without_errors()
	_test_malformed_forced_junction_is_not_reported_as_no_junctions()
	_test_real_three_approach_junction_runs_the_complete_pipeline_read_only()
	_test_adjacent_junction_pair_is_scanned_once()
	_test_duplicate_graph_node_ids_are_rejected()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_boundary_live_diagnostic_pipeline] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_boundary_live_diagnostic_pipeline] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_requires_explicit_extent_and_clearance_settings() -> void:
	var incomplete: Dictionary = Pipeline.analyze_nodes([], {})
	_expect(not bool(incomplete.get("valid", true)), "missing required live-analysis policies are rejected")
	_expect(
		str(incomplete.get("reason", "")).contains("max_search_radius_m"),
		"missing search radius is identified explicitly")

	var options: Dictionary = _valid_options()
	options.erase("minimum_adjacent_junction_clearance_m")
	var missing_adjacent: Dictionary = Pipeline.analyze_nodes([], options)
	_expect(not bool(missing_adjacent.get("valid", true)), "missing adjacent-junction clearance policy is rejected")
	_expect(
		str(missing_adjacent.get("reason", "")).contains("minimum_adjacent_junction_clearance_m"),
		"missing B2 policy is identified explicitly")


func _test_empty_graph_is_a_valid_no_junction_scan() -> void:
	var result: Dictionary = Pipeline.analyze_nodes([], _valid_options())
	_expect(bool(result.get("valid", false)), "empty graph is a valid read-only scan")
	_expect(str(result.get("status", "")) == "no_junctions", "empty graph has an explicit no-junction status")
	_expect(int(result.get("graph_node_count", -1)) == 0, "empty graph reports zero nodes")
	_expect(bool(result.get("is_read_only", true)), "empty graph result is marked read-only")
	_expect(not bool(result.get("ready_for_patch", true)), "empty graph cannot authorize patch construction")


func _test_non_junction_nodes_are_skipped_without_errors() -> void:
	var waypoint: RoadNode = _make_node(Vector3.ZERO, true)
	var road_type: RoadType = _make_road_type("FB", "pipeline_waypoint")
	_connect(_make_node(Vector3(-10.0, 0.0, 0.0)), waypoint, road_type)
	_connect(waypoint, _make_node(Vector3(10.0, 0.0, 0.0)), road_type)

	var result: Dictionary = Pipeline.analyze_nodes(_nodes.duplicate(), _valid_options())
	_expect(bool(result.get("valid", false)), "graph with only an ordinary waypoint is valid")
	_expect(str(result.get("status", "")) == "no_junctions", "ordinary waypoint does not trigger junction analysis")
	_expect(int(result.get("skipped_non_junction_count", 0)) == _nodes.size(), "all non-junction graph nodes are counted as skipped")
	_expect(result.get("node_errors", []).is_empty(), "ordinary waypoints do not create analysis errors")
	_expect(result.get("cross_section_results", []).is_empty(), "ordinary waypoints produce no boundary cross-sections")
	_cleanup_test_objects()


func _test_malformed_forced_junction_is_not_reported_as_no_junctions() -> void:
	var malformed_junction: RoadNode = _make_node(Vector3.ZERO)
	malformed_junction.forced_junction = true
	malformed_junction.segment_ends.append({"malformed": true})

	var result: Dictionary = Pipeline.analyze_nodes(_nodes.duplicate(), _valid_options())
	_expect(bool(result.get("valid", false)), "malformed junction produces a valid diagnostic result")
	_expect(int(result.get("junction_count", -1)) == 0, "unresolved enumeration is not counted as a completed junction")
	_expect(str(result.get("status", "")) == "classification_incomplete", "malformed forced junction is not mislabeled as an empty graph")
	_expect(not result.get("node_errors", []).is_empty(), "malformed forced junction retains an enumeration error")
	_expect(int(result.get("summary", {}).get("failed_node_count", 0)) == 1, "malformed forced junction contributes to failed-node count")
	_cleanup_test_objects()


func _test_real_three_approach_junction_runs_the_complete_pipeline_read_only() -> void:
	var junction: RoadNode = _make_node(Vector3.ZERO)
	junction.forced_junction = true
	var road_type: RoadType = _make_road_type("FB", "pipeline_three_arm")
	_connect(_make_node(Vector3(-20.0, 0.0, 0.0)), junction, road_type)
	_connect(junction, _make_node(Vector3(0.0, 0.0, -20.0)), road_type)
	_connect(junction, _make_node(Vector3(20.0, 0.0, 0.0)), road_type)

	var node_connection_count: int = junction.segment_ends.size()
	var graph_node_count: int = _nodes.size()
	var graph_segment_count: int = _segments.size()
	var curve_ids: Array[int] = []
	for segment in _segments:
		curve_ids.append(segment.curve.get_instance_id())
		_expect(segment.curve.point_count == 2, "fixture source curve begins with two endpoints")

	var result: Dictionary = Pipeline.analyze_nodes(_nodes.duplicate(), _valid_options())
	_expect(bool(result.get("valid", false)), "three-approach live pipeline result is structurally valid")
	_expect(int(result.get("junction_count", 0)) == 1, "forced three-approach node is discovered as one junction")
	_expect(result.get("cross_section_results", []).size() == 1, "one real junction produces one Step 7C snapshot")
	_expect(result.get("selection_results", []).size() == 1, "Step 7A selection snapshot is preserved")
	_expect(result.get("placement_results", []).size() == 1, "Step 7B placement snapshot is preserved")
	_expect(result.get("consolidated_results", []).size() == 1, "Step 6C candidate snapshot is preserved")
	_expect(bool(result.get("is_read_only", false)), "graph-wide result explicitly remains read-only")
	_expect(not bool(result.get("ready_for_patch", true)), "live diagnostics do not authorize patch construction")
	_expect(_nodes.size() == graph_node_count, "live analysis does not add or remove graph nodes")
	_expect(_segments.size() == graph_segment_count, "live analysis does not add or remove road segments")
	_expect(junction.segment_ends.size() == node_connection_count, "live analysis preserves junction connection records")
	for index in range(_segments.size()):
		_expect(
			_segments[index].curve.get_instance_id() == curve_ids[index],
			"live analysis preserves source Curve3D identity for segment %d" % index)
	_cleanup_test_objects()


func _test_adjacent_junction_pair_is_scanned_once() -> void:
	var junction_a: RoadNode = _make_node(Vector3(-20.0, 0.0, 0.0))
	var junction_b: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	junction_a.forced_junction = true
	junction_b.forced_junction = true
	var road_type: RoadType = _make_road_type("FB", "pipeline_adjacent")
	_connect(junction_a, junction_b, road_type)
	_connect(_make_node(Vector3(-40.0, 0.0, 0.0)), junction_a, road_type)
	_connect(junction_a, _make_node(Vector3(-20.0, 0.0, -20.0)), road_type)
	_connect(junction_b, _make_node(Vector3(40.0, 0.0, 0.0)), road_type)
	_connect(junction_b, _make_node(Vector3(20.0, 0.0, 20.0)), road_type)

	var result: Dictionary = Pipeline.analyze_nodes(_nodes.duplicate(), _valid_options())
	_expect(bool(result.get("valid", false)), "two-junction graph produces a valid pipeline result")
	_expect(int(result.get("junction_count", 0)) == 2, "both actual junctions are discovered")
	_expect(int(result.get("summary", {}).get("adjacent_pair_scan_count", 0)) == 1,
		"shared reverse road chain is scanned exactly once")
	_expect(result.get("adjacent_clearance_results", []).size() == 1,
		"one paired B2 result is preserved for the two junction snapshots")
	if not result.get("adjacent_clearance_results", []).is_empty():
		var adjacent: Dictionary = result["adjacent_clearance_results"][0]
		_expect(int(adjacent.get("node_id_a", -1)) == junction_a.id, "paired clearance result retains the first junction identity")
		_expect(int(adjacent.get("node_id_b", -1)) == junction_b.id, "paired clearance result retains the second junction identity")
	_cleanup_test_objects()


func _test_duplicate_graph_node_ids_are_rejected() -> void:
	var first: RoadNode = _make_node(Vector3.ZERO)
	var second: RoadNode = _make_node(Vector3(1.0, 0.0, 0.0))
	second.id = first.id
	var result: Dictionary = Pipeline.analyze_nodes([first, second], _valid_options())
	_expect(not bool(result.get("valid", true)), "duplicate graph node IDs are rejected before analysis")
	_expect(
		str(result.get("reason", "")).contains("duplicate_node_id"),
		"duplicate node identity has a specific diagnostic")


func _valid_options() -> Dictionary:
	return {
		"max_search_radius_m": 24.0,
		"tangent_extension_m": 12.0,
		"maximum_junction_extent_m": 30.0,
		"minimum_remaining_road_length_m": 0.0,
		"minimum_adjacent_junction_clearance_m": 0.0,
		"setback_distance_m": 2.0,
		"vertical_tolerance_m": 5.0,
		"max_chain_segments": 256,
	}


func _make_node(position: Vector3, is_waypoint: bool = false) -> RoadNode:
	var node: RoadNode = RoadNodeScript.new(position, _next_node_id)
	_next_node_id += 1
	node.is_waypoint = is_waypoint
	_nodes.append(node)
	return node


func _make_road_type(layout: String, profile_id: String) -> RoadType:
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = profile_id
	road_type.display_name = profile_id
	road_type.lane_layout_string = layout
	road_type.lane_width = 3.2
	road_type.speed_limit_kmh = 50.0
	road_type.slab_thickness = 0.2
	_road_types.append(road_type)
	return road_type


func _connect(start: RoadNode, finish: RoadNode, road_type: RoadType) -> RoadSegment:
	var curve := Curve3D.new()
	curve.add_point(start.position)
	curve.add_point(finish.position)
	_curves.append(curve)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.uid = _next_segment_uid
	_next_segment_uid += 1
	segment.start_node = start
	segment.end_node = finish
	segment.road_type = road_type
	segment.curve = curve
	start.add_segment_end(segment, true)
	finish.add_segment_end(segment, false)
	_segments.append(segment)
	return segment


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
	_next_node_id = 1
	_next_segment_uid = 1
