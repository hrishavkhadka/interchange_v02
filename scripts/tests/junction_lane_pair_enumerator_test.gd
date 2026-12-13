extends SceneTree

const Enumerator = preload("res://scripts/core/junction_lane_pair_enumerator.gd")
const RoadNodeScript = preload("res://scripts/core/road_node.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _next_node_id: int = 1
var _nodes: Array[RoadNode] = []
var _segments: Array[RoadSegment] = []
var _road_types: Array[RoadType] = []
var _curves: Array[Curve3D] = []


func _initialize() -> void:
	_test_three_approach_all_lane_pairs()
	_test_reversed_endpoint_maps_lane_index_and_offset()
	_test_virtual_chain_preserves_lane_mapping_across_reversed_segment()
	_test_aligned_continuation_is_not_enumerated_as_junction()
	_test_ordinary_waypoint_is_not_enumerated_as_junction()
	_test_enumeration_is_read_only_and_deterministic()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_lane_pair_enumerator] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_lane_pair_enumerator] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_three_approach_all_lane_pairs() -> void:
	var junction: RoadNode = _make_node(Vector3.ZERO)
	var road_type: RoadType = _make_road_type("FFB", "urban")
	var west: RoadNode = _make_node(Vector3(-20.0, 0.0, 0.0))
	var north: RoadNode = _make_node(Vector3(0.0, 0.0, -20.0))
	var east: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	_connect(west, junction, road_type, 10)
	_connect(junction, north, road_type, 20)
	_connect(junction, east, road_type, 30)

	var result: Dictionary = Enumerator.enumerate(junction)
	_expect(bool(result.get("valid", false)), "three-approach junction enumeration is valid")
	_expect(bool(result.get("is_junction", false)), "three-approach node is retained as a junction")
	_expect(int(result.get("approach_count", 0)) == 3, "all three physical approaches are enumerated")

	var incoming: Array = result.get("incoming_lanes", [])
	var outgoing: Array = result.get("outgoing_lanes", [])
	var pairs: Array = result.get("lane_pairs", [])
	_expect(not incoming.is_empty(), "incoming lane descriptors are generated")
	_expect(not outgoing.is_empty(), "outgoing lane descriptors are generated")
	var expected_pair_count: int = incoming.size() * outgoing.size()
	for approach_value in result.get("approaches", []):
		var approach: Dictionary = approach_value
		var same_approach_incoming: int = 0
		var same_approach_outgoing: int = 0
		for incoming_lane_value in incoming:
			var incoming_lane_record: Dictionary = incoming_lane_value
			if str(incoming_lane_record["approach_id"]) == str(approach["approach_id"]):
				same_approach_incoming += 1
		for outgoing_lane_value in outgoing:
			var outgoing_lane_record: Dictionary = outgoing_lane_value
			if str(outgoing_lane_record["approach_id"]) == str(approach["approach_id"]):
				same_approach_outgoing += 1
		expected_pair_count -= same_approach_incoming * same_approach_outgoing
	_expect(pairs.size() == expected_pair_count, "all cross-approach lane combinations are retained")

	for pair_value in pairs:
		var pair: Dictionary = pair_value
		var incoming_lane: Dictionary = pair["incoming_lane"]
		var outgoing_lane: Dictionary = pair["outgoing_lane"]
		_expect(str(incoming_lane["movement_role"]) == "incoming", "pair source is always an incoming lane")
		_expect(str(outgoing_lane["movement_role"]) == "outgoing", "pair destination is always an outgoing lane")
		_expect(
			str(pair["incoming_approach_id"]) != str(pair["outgoing_approach_id"]),
			"same-approach lane pairs are excluded")


func _test_reversed_endpoint_maps_lane_index_and_offset() -> void:
	var junction: RoadNode = _make_node(Vector3.ZERO)
	junction.forced_junction = true
	var asymmetric_type: RoadType = _make_road_type("FFB", "asymmetric")
	var reversed_segment: RoadSegment = _connect(
		_make_node(Vector3(-20.0, 0.0, 0.0)), junction, asymmetric_type, 40)
	_connect(junction, _make_node(Vector3(0.0, 0.0, -20.0)), _make_road_type("FB", "other"), 41)

	var result: Dictionary = Enumerator.enumerate(junction)
	_expect(bool(result.get("valid", false)), "reversed-endpoint junction enumerates successfully")
	var approach: Dictionary = _find_approach(result, reversed_segment, false)
	_expect(not approach.is_empty(), "reversed endpoint approach is present")
	if approach.is_empty():
		return

	_expect(str(approach["oriented_lane_layout"]) == "FBB", "reversed approach uses the reversed and direction-flipped lane layout")
	var lanes: Array = approach["lanes"]
	_expect(lanes.size() == 3, "every source lane is represented on the reversed approach")
	if lanes.size() == 3:
		var lane_0: Dictionary = lanes[0]
		var lane_1: Dictionary = lanes[1]
		var lane_2: Dictionary = lanes[2]
		_expect(int(lane_0["source_lane_index"]) == 2, "leftmost path lane maps to the last native lane index")
		_expect(str(lane_0["source_lane_direction"]) == "B", "reversed path lane retains its native direction metadata")
		_expect(str(lane_0["path_lane_direction"]) == "F", "native backward lane becomes forward along the reversed path")
		_expect(str(lane_0["movement_role"]) == "outgoing", "forward path lane is outgoing from the junction")
		_expect(absf(float(lane_0["path_lateral_offset_m"]) - 3.2) < 0.001, "reversed lane offset sign is corrected into path coordinates")
		_expect(int(lane_1["source_lane_index"]) == 1, "middle path lane maps to the middle native lane")
		_expect(str(lane_1["movement_role"]) == "incoming", "backward path lane is incoming to the junction")
		_expect(absf(float(lane_2["path_lateral_offset_m"]) + 3.2) < 0.001, "rightmost reversed lane preserves the opposite lateral offset")


func _test_virtual_chain_preserves_lane_mapping_across_reversed_segment() -> void:
	var junction: RoadNode = _make_node(Vector3.ZERO)
	junction.forced_junction = true
	var first_type: RoadType = _make_road_type("FFB", "chain_profile")
	var reversed_type: RoadType = _make_road_type("FBB", "chain_profile")
	var first_waypoint: RoadNode = _make_node(Vector3(10.0, 0.0, 0.0), true)
	var first_segment: RoadSegment = _connect(junction, first_waypoint, first_type, 50)
	var finish: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	var second_segment: RoadSegment = _connect(finish, first_waypoint, reversed_type, 51)
	_connect(junction, _make_node(Vector3(0.0, 0.0, 20.0)), _make_road_type("FB", "branch"), 52)

	var result: Dictionary = Enumerator.enumerate(junction)
	_expect(bool(result.get("valid", false)), "multi-segment approach enumeration is valid")
	var approach: Dictionary = _find_approach(result, first_segment, true)
	_expect(not approach.is_empty(), "chained approach is present")
	if approach.is_empty():
		return
	_expect(int(approach["path_segment_count"]) == 2, "virtual path includes the compatible reversed waypoint segment")

	var lane_zero: Dictionary = _find_lane(approach, 0)
	_expect(not lane_zero.is_empty(), "first path lane descriptor exists")
	if lane_zero.is_empty():
		return
	var segment_records: Array = lane_zero["path_segments"]
	_expect(segment_records.size() == 2, "lane descriptor maps both source segments")
	if segment_records.size() == 2:
		var first_record: Dictionary = segment_records[0]
		var second_record: Dictionary = segment_records[1]
		_expect(int(first_record["source_lane_index"]) == 0, "native-oriented first segment keeps lane index")
		_expect(int(second_record["source_lane_index"]) == 2, "reversed continuation remaps lane index")
		_expect(
			absf(float(first_record["path_lateral_offset_m"]) - float(second_record["path_lateral_offset_m"])) < 0.001,
			"lateral lane position stays consistent through reversed waypoint segment")
		_expect(
			str(first_record["path_lane_direction"]) == str(second_record["path_lane_direction"]),
			"travel direction remains continuous across reversed waypoint segment")


func _test_aligned_continuation_is_not_enumerated_as_junction() -> void:
	var continuation: RoadNode = _make_node(Vector3.ZERO)
	var road_type: RoadType = _make_road_type("FB", "continuation")
	_connect(_make_node(Vector3(-10.0, 0.0, 0.0)), continuation, road_type, 58)
	_connect(continuation, _make_node(Vector3(10.0, 0.0, 0.0)), road_type, 59)

	var result: Dictionary = Enumerator.enumerate(continuation)
	_expect(bool(result.get("valid", false)), "aligned continuation returns a valid non-junction result")
	_expect(not bool(result.get("is_junction", true)), "aligned independent continuation is not treated as a junction")
	_expect(str(result.get("status", "")) == "not_a_junction", "aligned continuation has an explicit non-junction status")


func _test_ordinary_waypoint_is_not_enumerated_as_junction() -> void:
	var waypoint: RoadNode = _make_node(Vector3.ZERO, true)
	var road_type: RoadType = _make_road_type("FB", "waypoint")
	_connect(_make_node(Vector3(-10.0, 0.0, 0.0)), waypoint, road_type, 60)
	_connect(waypoint, _make_node(Vector3(10.0, 0.0, 0.0)), road_type, 61)

	var result: Dictionary = Enumerator.enumerate(waypoint)
	_expect(bool(result.get("valid", false)), "ordinary waypoint returns a valid non-junction result")
	_expect(not bool(result.get("is_junction", true)), "ordinary waypoint is not treated as a junction")
	_expect(str(result.get("status", "")) == "not_a_junction", "ordinary waypoint has an explicit non-junction status")
	var waypoint_pairs: Array = result.get("lane_pairs", [])
	_expect(waypoint_pairs.is_empty(), "ordinary waypoint produces no lane pairs")


func _test_enumeration_is_read_only_and_deterministic() -> void:
	var junction: RoadNode = _make_node(Vector3.ZERO)
	junction.forced_junction = true
	var road_type: RoadType = _make_road_type("FB", "read_only")
	var first: RoadSegment = _connect(_make_node(Vector3(-10.0, 0.0, 0.0)), junction, road_type, 70)
	var second: RoadSegment = _connect(junction, _make_node(Vector3(10.0, 0.0, 0.0)), road_type, 71)
	var before_connection_count: int = junction.segment_ends.size()
	var before_segment_count: int = _segments.size()
	var first_curve: Curve3D = first.curve

	var first_result: Dictionary = Enumerator.enumerate(junction)
	var second_result: Dictionary = Enumerator.enumerate(junction)
	_expect(bool(first_result.get("valid", false)), "first read-only enumeration succeeds")
	_expect(bool(second_result.get("valid", false)), "repeated read-only enumeration succeeds")
	_expect(junction.segment_ends.size() == before_connection_count, "enumeration does not change node connections")
	_expect(_segments.size() == before_segment_count, "enumeration does not create or remove road segments")
	_expect(first.curve == first_curve, "enumeration preserves source Curve3D identity")
	var first_pairs: Array = first_result.get("lane_pairs", [])
	var second_pairs: Array = second_result.get("lane_pairs", [])
	_expect(
		first_pairs.size() == second_pairs.size(),
		"repeated enumeration returns the same pair count")
	if not first_pairs.is_empty() and not second_pairs.is_empty():
		var first_pair: Dictionary = first_pairs[0]
		var second_pair: Dictionary = second_pairs[0]
		_expect(str(first_pair["pair_id"]) == str(second_pair["pair_id"]), "pair ordering is deterministic")
		_expect(str(first_pair["incoming_lane_id"]) == str(second_pair["incoming_lane_id"]), "first incoming lane identity is deterministic")


func _find_approach(result: Dictionary, segment: RoadSegment, endpoint_is_start: bool) -> Dictionary:
	for approach_value in result.get("approaches", []):
		var approach: Dictionary = approach_value
		if approach.get("segment") == segment \
				and bool(approach.get("endpoint_is_start", false)) == endpoint_is_start:
			return approach
	return {}


func _find_lane(approach: Dictionary, path_lane_index: int) -> Dictionary:
	for lane_value in approach.get("lanes", []):
		var lane: Dictionary = lane_value
		if int(lane.get("path_lane_index", -1)) == path_lane_index:
			return lane
	return {}


func _connect(
		start: RoadNode,
		finish: RoadNode,
		road_type: RoadType,
		uid: int,
		curve: Curve3D = null) -> RoadSegment:
	var source_curve: Curve3D = curve if curve != null else _make_line_curve(start.position, finish.position)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.uid = uid
	segment.start_node = start
	segment.end_node = finish
	segment.road_type = road_type
	segment.curve = source_curve
	start.add_segment_end(segment, true)
	finish.add_segment_end(segment, false)
	_segments.append(segment)
	return segment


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


func _make_line_curve(start: Vector3, finish: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	curve.add_point(start)
	curve.add_point(finish)
	_curves.append(curve)
	return curve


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
