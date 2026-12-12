extends SceneTree

const VirtualRoadPathScript = preload("res://scripts/core/virtual_road_path.gd")
const RoadNodeScript = preload("res://scripts/core/road_node.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")
const CurveMathScript = preload("res://scripts/core/curve_math.gd")

var _failures: int = 0
var _next_node_id: int = 1
var _test_nodes: Array[RoadNode] = []
var _test_segments: Array[RoadSegment] = []
var _test_road_types: Array[RoadType] = []
var _test_curves: Array[Curve3D] = []


func _initialize() -> void:
	_test_three_segment_straight_chain()
	_test_curved_chain_through_sharp_waypoint()
	_test_reversed_segment_direction()
	_test_elevated_chain_uses_true_3d_length()
	_test_profile_change_stops_chain()
	_test_junction_and_forced_waypoint_stop_chain()
	_test_entry_label_and_demand_waypoints_stop_chain()
	_test_elevation_port_discontinuity_stops_chain()
	_test_chain_is_read_only()
	_cleanup_test_objects()

	if _failures == 0:
		print("[virtual_road_path] PASS: all tests passed")
		quit(0)
	else:
		push_error("[virtual_road_path] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_three_segment_straight_chain() -> void:
	var road_type: RoadType = _make_road_type("local", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 0.0))
	var waypoint_a: RoadNode = _make_node(Vector3(10.0, 0.0, 0.0), true)
	var waypoint_b: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0), true)
	var finish: RoadNode = _make_node(Vector3(30.0, 0.0, 0.0))
	var first: RoadSegment = _connect_line(start, waypoint_a, road_type)
	var second: RoadSegment = _connect_line(waypoint_a, waypoint_b, road_type)
	_connect_line(waypoint_b, finish, road_type)

	var chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(bool(chain.is_valid), "three-segment path is valid")
	_expect(chain.get_segment_count() == 3, "path chains through both ordinary waypoints")
	_expect(absf(chain.total_length - 30.0) < 0.001, "straight chain length is the sum of true segment lengths")

	var sample: Dictionary = chain.sample_at_distance(15.0)
	_expect(bool(sample.get("valid", false)), "straight chain sample is valid")
	if bool(sample.get("valid", false)):
		var position: Vector3 = sample["position"]
		var tangent: Vector3 = sample["tangent"]
		_expect(position.distance_to(Vector3(15.0, 0.0, 0.0)) < 0.001, "sample crosses into the correct segment")
		_expect(tangent.distance_to(Vector3.RIGHT) < 0.001, "straight-chain tangent follows traversal direction")
		_expect(sample["segment"] == second, "sample reports the owning source segment")

	var waypoint_sample: Dictionary = chain.sample_at_distance(10.0)
	_expect(bool(waypoint_sample.get("valid", false)), "sample at waypoint station is valid")
	if bool(waypoint_sample.get("valid", false)):
		_expect(waypoint_sample["segment"] == second, "exact waypoint station selects the outgoing segment")


func _test_curved_chain_through_sharp_waypoint() -> void:
	var road_type: RoadType = _make_road_type("curved", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 0.0))
	var waypoint: RoadNode = _make_node(Vector3(10.0, 0.0, 0.0), true)
	var finish: RoadNode = _make_node(Vector3(10.0, 0.0, -10.0))

	var first_curve: Curve3D = _make_cubic_curve(
		Vector3(0.0, 0.0, 0.0),
		Vector3(2.0, 0.0, -3.0),
		Vector3(8.0, 0.0, 0.0),
		Vector3(10.0, 0.0, 0.0))
	var second_curve: Curve3D = _make_cubic_curve(
		Vector3(10.0, 0.0, 0.0),
		Vector3(10.0, 0.0, -2.0),
		Vector3(10.0, 0.0, -8.0),
		Vector3(10.0, 0.0, -10.0))
	var first: RoadSegment = _connect_curve(start, waypoint, road_type, first_curve)
	_connect_curve(waypoint, finish, road_type, second_curve)

	# This waypoint has a 90-degree direction change. The old is_pass_through()
	# angle predicate rejects it, but it is still an ordinary degree-two waypoint
	# and must not be mistaken for a junction merely because the same road curves.
	_expect(not waypoint.is_pass_through(), "sharp waypoint demonstrates why angle-based pass-through is unsuitable")
	var first_length: float = CurveMathScript.get_arc_length(first_curve)
	var second_length: float = CurveMathScript.get_arc_length(second_curve)
	var chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(chain.get_segment_count() == 2, "curved chain continues through a sharp ordinary waypoint")
	_expect(absf(chain.total_length - (first_length + second_length)) < 0.001, "curved chain preserves each source span length")

	var before: Dictionary = chain.sample_at_distance(first_length - 0.1)
	var expected_before: Dictionary = CurveMathScript.sample_at_distance(first_curve, first_length - 0.1)
	_expect(bool(before.get("valid", false)), "sample before curved waypoint is valid")
	if bool(before.get("valid", false)) and bool(expected_before.get("valid", false)):
		var before_position: Vector3 = before["position"]
		_expect(before_position.distance_to(expected_before["position"]) < 0.001, "pre-waypoint sample matches original Bezier")

	var after: Dictionary = chain.sample_at_distance(first_length + 0.1)
	var expected_after: Dictionary = CurveMathScript.sample_at_distance(second_curve, 0.1)
	_expect(bool(after.get("valid", false)), "sample after curved waypoint is valid")
	if bool(after.get("valid", false)) and bool(expected_after.get("valid", false)):
		var after_position: Vector3 = after["position"]
		var after_tangent: Vector3 = after["tangent"]
		var expected_tangent: Vector3 = expected_after["tangent"]
		_expect(after_position.distance_to(expected_after["position"]) < 0.001, "post-waypoint sample matches next original Bezier")
		_expect(after_tangent.distance_to(expected_tangent) < 0.001, "post-waypoint tangent comes from next source segment")


func _test_reversed_segment_direction() -> void:
	var first_type: RoadType = _make_road_type("same_profile", "FFB")
	var reversed_type: RoadType = _make_road_type("same_profile", "FBB")
	var junction: RoadNode = _make_node(Vector3(0.0, 0.0, 0.0))
	var waypoint: RoadNode = _make_node(Vector3(10.0, 0.0, 0.0), true)
	var finish: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	var first: RoadSegment = _connect_line(junction, waypoint, first_type)
	# This next segment is stored in the opposite direction: finish -> waypoint.
	_connect_line(finish, waypoint, reversed_type)

	var chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(chain.get_segment_count() == 2, "reversed segment joins when its oriented lane profile is compatible")
	var sample: Dictionary = chain.sample_at_distance(15.0)
	_expect(bool(sample.get("valid", false)), "reversed-segment sample is valid")
	if bool(sample.get("valid", false)):
		var position: Vector3 = sample["position"]
		var tangent: Vector3 = sample["tangent"]
		_expect(position.distance_to(Vector3(15.0, 0.0, 0.0)) < 0.001, "reversed segment position follows virtual path direction")
		_expect(tangent.distance_to(Vector3.RIGHT) < 0.001, "reversed segment tangent is reoriented along virtual path")
		_expect(not bool(sample["segment_from_is_start"]), "sample reports reversed native segment traversal")
		_expect(is_equal_approx(float(sample["native_lateral_offset_sign"]), -1.0), "reversed traversal inverts native lateral offset sign")


func _test_elevated_chain_uses_true_3d_length() -> void:
	var road_type: RoadType = _make_road_type("elevated", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 0.0))
	var waypoint: RoadNode = _make_node(Vector3(10.0, 5.0, 0.0), true)
	var finish: RoadNode = _make_node(Vector3(20.0, 5.0, 0.0))
	var first: RoadSegment = _connect_line(start, waypoint, road_type)
	_connect_line(waypoint, finish, road_type)

	var expected_length: float = Vector3(10.0, 5.0, 0.0).length() + 10.0
	var chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(absf(chain.total_length - expected_length) < 0.001, "elevated chain uses true 3D arc length")
	var sample: Dictionary = chain.sample_at_distance(Vector3(10.0, 5.0, 0.0).length() * 0.5)
	_expect(bool(sample.get("valid", false)), "elevated chain sample is valid")
	if bool(sample.get("valid", false)):
		var position: Vector3 = sample["position"]
		var tangent: Vector3 = sample["tangent"]
		_expect(position.distance_to(Vector3(5.0, 2.5, 0.0)) < 0.01, "elevated sample preserves road height")
		_expect(tangent.distance_to(Vector3(10.0, 5.0, 0.0).normalized()) < 0.001, "elevated tangent retains grade")


func _test_profile_change_stops_chain() -> void:
	var first_type: RoadType = _make_road_type("local", "FB")
	var next_type: RoadType = _make_road_type("arterial", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 0.0))
	var waypoint: RoadNode = _make_node(Vector3(10.0, 0.0, 0.0), true)
	var finish: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	var first: RoadSegment = _connect_line(start, waypoint, first_type)
	_connect_line(waypoint, finish, next_type)

	var chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(chain.get_segment_count() == 1, "road-type transition stops the virtual chain")
	_expect(chain.stop_reason == "road_profile_mismatch", "profile stop reason is reported")


func _test_junction_and_forced_waypoint_stop_chain() -> void:
	var road_type: RoadType = _make_road_type("local", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 0.0))
	var junction: RoadNode = _make_node(Vector3(10.0, 0.0, 0.0), true)
	var finish: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	var branch_end: RoadNode = _make_node(Vector3(10.0, 0.0, -10.0))
	var first: RoadSegment = _connect_line(start, junction, road_type)
	_connect_line(junction, finish, road_type)
	_connect_line(junction, branch_end, road_type)

	var junction_chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(junction_chain.get_segment_count() == 1, "degree-three junction terminates the chain")
	_expect(junction_chain.stop_reason == "node_degree_is_not_two", "junction stop reason is reported")

	var forced_start: RoadNode = _make_node(Vector3(0.0, 0.0, 20.0))
	var forced_waypoint: RoadNode = _make_node(Vector3(10.0, 0.0, 20.0), true)
	var forced_finish: RoadNode = _make_node(Vector3(20.0, 0.0, 20.0))
	var forced_first: RoadSegment = _connect_line(forced_start, forced_waypoint, road_type)
	_connect_line(forced_waypoint, forced_finish, road_type)
	forced_waypoint.forced_junction = true
	var forced_chain: VirtualRoadPath = VirtualRoadPathScript.build(forced_first, true)
	_expect(forced_chain.get_segment_count() == 1, "forced junction waypoint terminates the chain")
	_expect(forced_chain.stop_reason == "forced_or_promoted_junction", "forced junction stop reason is reported")


func _test_entry_label_and_demand_waypoints_stop_chain() -> void:
	var road_type: RoadType = _make_road_type("local", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 40.0))
	var entry_node: RoadNode = _make_node(Vector3(10.0, 0.0, 40.0), true)
	var finish: RoadNode = _make_node(Vector3(20.0, 0.0, 40.0))
	var first: RoadSegment = _connect_line(start, entry_node, road_type)
	_connect_line(entry_node, finish, road_type)
	entry_node.is_entry = true
	var entry_chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(entry_chain.get_segment_count() == 1, "entry node terminates the chain")

	var label_start: RoadNode = _make_node(Vector3(0.0, 0.0, 60.0))
	var label_node: RoadNode = _make_node(Vector3(10.0, 0.0, 60.0), true)
	var label_finish: RoadNode = _make_node(Vector3(20.0, 0.0, 60.0))
	var label_first: RoadSegment = _connect_line(label_start, label_node, road_type)
	_connect_line(label_node, label_finish, road_type)
	label_node.map_label = "Checkpoint"
	var label_chain: VirtualRoadPath = VirtualRoadPathScript.build(label_first, true)
	_expect(label_chain.get_segment_count() == 1, "labelled node terminates the chain")

	var demand_start: RoadNode = _make_node(Vector3(0.0, 0.0, 80.0))
	var demand_node: RoadNode = _make_node(Vector3(10.0, 0.0, 80.0), true)
	var demand_finish: RoadNode = _make_node(Vector3(20.0, 0.0, 80.0))
	var demand_first: RoadSegment = _connect_line(demand_start, demand_node, road_type)
	_connect_line(demand_node, demand_finish, road_type)
	demand_node.demand["residential"] = 5
	var demand_chain: VirtualRoadPath = VirtualRoadPathScript.build(demand_first, true)
	_expect(demand_chain.get_segment_count() == 1, "demand waypoint terminates the chain")


func _test_elevation_port_discontinuity_stops_chain() -> void:
	var road_type: RoadType = _make_road_type("local", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 100.0))
	var waypoint: RoadNode = _make_node(Vector3(10.0, 0.0, 100.0), true)
	var finish: RoadNode = _make_node(Vector3(20.0, 0.0, 100.0))
	var first: RoadSegment = _connect_line(start, waypoint, road_type)
	var mismatched_curve: Curve3D = _make_line_curve(
		Vector3(20.0, 2.0, 100.0), Vector3(10.0, 2.0, 100.0))
	_connect_curve(finish, waypoint, road_type, mismatched_curve)

	var chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	_expect(chain.get_segment_count() == 1, "physical elevation discontinuity stops the chain")
	_expect(chain.stop_reason == "physical_ports_do_not_match_waypoint", "elevation discontinuity reason is reported")


func _test_chain_is_read_only() -> void:
	var road_type: RoadType = _make_road_type("readonly", "FB")
	var start: RoadNode = _make_node(Vector3(0.0, 0.0, 120.0))
	var waypoint: RoadNode = _make_node(Vector3(10.0, 0.0, 120.0), true)
	var finish: RoadNode = _make_node(Vector3(20.0, 0.0, 120.0))
	var first: RoadSegment = _connect_line(start, waypoint, road_type)
	var second: RoadSegment = _connect_line(waypoint, finish, road_type)
	var first_degree: int = waypoint.segment_ends.size()
	var first_start: RoadNode = first.start_node
	var second_end: RoadNode = second.end_node

	var chain: VirtualRoadPath = VirtualRoadPathScript.build(first, true)
	var entries: Array[Dictionary] = chain.get_entries()
	entries.clear()
	_expect(chain.get_segment_count() == 2, "editing returned entry copy does not alter the chain")
	_expect(waypoint.segment_ends.size() == first_degree, "chain construction does not change waypoint connections")
	_expect(first.start_node == first_start and second.end_node == second_end, "chain construction does not change segment endpoints")


func _connect_line(start: RoadNode, finish: RoadNode, road_type: RoadType) -> RoadSegment:
	return _connect_curve(start, finish, road_type, _make_line_curve(start.position, finish.position))


func _connect_curve(
		start: RoadNode, finish: RoadNode, road_type: RoadType, curve: Curve3D) -> RoadSegment:
	var segment: RoadSegment = RoadSegmentScript.new()
	_test_segments.append(segment)
	segment.start_node = start
	segment.end_node = finish
	segment.road_type = road_type
	segment.curve = curve
	start.add_segment_end(segment, true)
	finish.add_segment_end(segment, false)
	return segment


func _make_node(position: Vector3, is_waypoint: bool = false) -> RoadNode:
	var node: RoadNode = RoadNodeScript.new(position, _next_node_id)
	_next_node_id += 1
	node.is_waypoint = is_waypoint
	_test_nodes.append(node)
	return node


func _make_road_type(profile_id: String, layout: String) -> RoadType:
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = profile_id
	road_type.display_name = profile_id
	road_type.lane_layout_string = layout
	road_type.lane_width = 3.2
	road_type.speed_limit_kmh = 50.0
	road_type.slab_thickness = 0.2
	_test_road_types.append(road_type)
	return road_type


func _make_line_curve(start: Vector3, finish: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	curve.add_point(start)
	curve.add_point(finish)
	_test_curves.append(curve)
	return curve


func _make_cubic_curve(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	curve.add_point(p0, Vector3.ZERO, p1 - p0)
	curve.add_point(p3, p2 - p3, Vector3.ZERO)
	_test_curves.append(curve)
	return curve


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)


func _cleanup_test_objects() -> void:
	# The test graph is cyclic: RoadNode references RoadSegment, and segments
	# reference their endpoint nodes. Break both directions first. RoadSegment
	# is a Node3D and is freed explicitly; RoadNode is RefCounted, so clearing
	# the tracking array releases it through normal reference counting.
	for node in _test_nodes:
		if is_instance_valid(node):
			node.segment_ends.clear()
	for segment in _test_segments:
		if not is_instance_valid(segment):
			continue
		segment.start_node = null
		segment.end_node = null
		segment.curve = null
		segment.road_type = null
		segment.free()
	_test_segments.clear()
	_test_nodes.clear()
	_test_curves.clear()
	_test_road_types.clear()
