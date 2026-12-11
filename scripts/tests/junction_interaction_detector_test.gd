extends SceneTree

const Detector = preload("res://scripts/core/junction_interaction_detector.gd")

var _failures: int = 0
var _nodes: Array[RoadNode] = []
var _segments: Array[RoadSegment] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_isolated_and_terminal_nodes()
	_test_straight_and_angle_threshold()
	_test_ordinary_curved_waypoint()
	_test_offset_ports()
	_test_profile_transition()
	_test_forced_promoted_and_branch_nodes()
	_test_proposed_endpoint_attachment()
	_test_attachment_to_waypoint_and_existing_junction()
	_test_read_only_classification()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_interaction_detector] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_interaction_detector] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_isolated_and_terminal_nodes() -> void:
	var isolated: RoadNode = _new_node(Vector3.ZERO)
	var isolated_result: Dictionary = Detector.classify_node(isolated)
	_expect(bool(isolated_result.get("valid", false)), "isolated node classification is valid")
	_expect(not bool(isolated_result.get("is_junction", true)), "isolated node is not a junction")

	var terminal: RoadNode = _new_node(Vector3.ZERO)
	var far: RoadNode = _new_node(Vector3(0.0, 0.0, -10.0))
	_add_segment(terminal, far, Vector3.ZERO, far.position, _new_type("FB", "urban"))
	var terminal_result: Dictionary = Detector.classify_node(terminal)
	_expect(not bool(terminal_result.get("is_junction", true)), "single-road endpoint is not a junction")


func _test_straight_and_angle_threshold() -> void:
	var straight_node: RoadNode = _make_two_approach_node(0.0, false)
	var straight_result: Dictionary = Detector.classify_node(straight_node)
	_expect(not bool(straight_result.get("is_junction", true)), "aligned independent approaches remain a continuation")
	_expect(str(straight_result.get("classification", "")) == "continuous_connection", "aligned connection has an explicit classification")

	var at_threshold: RoadNode = _make_two_approach_node(15.0, false)
	var threshold_result: Dictionary = Detector.classify_node(at_threshold)
	_expect(not bool(threshold_result.get("is_junction", true)), "exactly 15 degrees remains a continuation")

	var above_threshold: RoadNode = _make_two_approach_node(15.5, false)
	var above_result: Dictionary = Detector.classify_node(above_threshold)
	_expect(bool(above_result.get("is_junction", false)), "deviation above 15 degrees forms a junction")
	_expect(str(above_result.get("classification", "")) == "direction_change_junction", "angle junction reports direction-change reason")
	_expect(absf(float(above_result.get("angle_deviation_deg", 0.0)) - 15.5) < 0.02, "reported angle deviation is correct")


func _test_ordinary_curved_waypoint() -> void:
	var waypoint: RoadNode = _make_two_approach_node(42.0, true)
	var result: Dictionary = Detector.classify_node(waypoint)
	_expect(not bool(result.get("is_junction", true)), "sharp ordinary waypoint is not reclassified as a junction")
	_expect(str(result.get("classification", "")) == "ordinary_waypoint", "sharp waypoint is explicitly identified as same-road curvature")


func _test_offset_ports() -> void:
	var shared_offset: RoadNode = _new_node(Vector3.ZERO)
	var shared_port := Vector3(1.5, 0.0, 0.0)
	var type: RoadType = _new_type("FB", "urban")
	_add_segment(_new_node(Vector3(-8.5, 0.0, 0.0)), shared_offset, Vector3(-8.5, 0.0, 0.0), shared_port, type)
	_add_segment(shared_offset, _new_node(Vector3(11.5, 0.0, 0.0)), shared_port, Vector3(11.5, 0.0, 0.0), type)
	var shared_result: Dictionary = Detector.classify_node(shared_offset)
	_expect(bool(shared_result.get("is_junction", false)), "shared port offset from logical centre forms an offset junction")
	_expect(str(shared_result.get("classification", "")) == "offset_junction", "shared offset port has an offset-junction classification")

	var separated: RoadNode = _new_node(Vector3.ZERO)
	_add_segment(_new_node(Vector3(-9.0, 0.0, 0.0)), separated, Vector3(-9.0, 0.0, 0.0), Vector3(-1.0, 0.0, 0.0), type)
	_add_segment(separated, _new_node(Vector3(9.0, 0.0, 0.0)), Vector3(1.0, 0.0, 0.0), Vector3(9.0, 0.0, 0.0), type)
	var separated_result: Dictionary = Detector.classify_node(separated)
	_expect(bool(separated_result.get("is_junction", false)), "non-coincident physical ports form an offset junction")
	_expect(str(separated_result.get("reason", "")) == "physical_ports_do_not_coincide", "misaligned ports report the correct reason")


func _test_profile_transition() -> void:
	var node: RoadNode = _new_node(Vector3.ZERO)
	var west: RoadNode = _new_node(Vector3(-10.0, 0.0, 0.0))
	var east: RoadNode = _new_node(Vector3(10.0, 0.0, 0.0))
	_add_segment(west, node, west.position, node.position, _new_type("FB", "urban"))
	_add_segment(node, east, node.position, east.position, _new_type("FFB", "urban"))
	var result: Dictionary = Detector.classify_node(node)
	_expect(bool(result.get("is_junction", false)), "lane-layout transition forms a junction")
	_expect(str(result.get("classification", "")) == "profile_transition_junction", "profile transition reports its classification")


func _test_forced_promoted_and_branch_nodes() -> void:
	var forced: RoadNode = _make_two_approach_node(0.0, false)
	forced.forced_junction = true
	var forced_result: Dictionary = Detector.classify_node(forced)
	_expect(bool(forced_result.get("is_junction", false)), "manually forced node remains a junction")
	_expect(str(forced_result.get("classification", "")) == "forced_junction", "forced junction reason is explicit")
	var forced_single: RoadNode = _new_node(Vector3(30.0, 0.0, 0.0))
	forced_single.forced_junction = true
	var forced_single_result: Dictionary = Detector.classify_node(forced_single)
	_expect(bool(forced_single_result.get("is_junction", false)), "manually forced junction identity survives temporary low degree")

	var promoted: RoadNode = _make_two_approach_node(0.0, false)
	promoted.auto_promoted_to_junction = true
	var promoted_result: Dictionary = Detector.classify_node(promoted)
	_expect(bool(promoted_result.get("is_junction", false)), "automatically promoted node remains a junction")

	var branch: RoadNode = _new_node(Vector3.ZERO)
	var type: RoadType = _new_type("FB", "urban")
	_add_segment(branch, _new_node(Vector3(0.0, 0.0, -10.0)), Vector3.ZERO, Vector3(0.0, 0.0, -10.0), type)
	_add_segment(_new_node(Vector3(-10.0, 0.0, 0.0)), branch, Vector3(-10.0, 0.0, 0.0), Vector3.ZERO, type)
	_add_segment(branch, _new_node(Vector3(10.0, 0.0, 0.0)), Vector3.ZERO, Vector3(10.0, 0.0, 0.0), type)
	var branch_result: Dictionary = Detector.classify_node(branch)
	_expect(bool(branch_result.get("is_junction", false)), "three connected approaches form a junction")
	_expect(str(branch_result.get("classification", "")) == "branch_junction", "three-arm junction classification is explicit")


func _test_proposed_endpoint_attachment() -> void:
	var node: RoadNode = _new_node(Vector3.ZERO)
	_add_segment(_new_node(Vector3(-10.0, 0.0, 0.0)), node, Vector3(-10.0, 0.0, 0.0), Vector3.ZERO, _new_type("FB", "urban"))

	var aligned_curve: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(10.0, 0.0, 0.0))
	var aligned_result: Dictionary = Detector.classify_proposed_attachment(
		node, aligned_curve, _new_type("FB", "urban"), true)
	_expect(bool(aligned_result.get("valid", false)), "valid proposed endpoint can be classified")
	_expect(not bool(aligned_result.get("is_junction", true)), "aligned endpoint extension does not create a junction")
	_expect(str(aligned_result.get("classification", "")) == "continuous_connection", "aligned proposal is a continuous connection")

	var angled_curve: Curve3D = _make_line_curve(
		Vector3.ZERO,
		Vector3(cos(deg_to_rad(22.0)) * 10.0, 0.0, sin(deg_to_rad(22.0)) * 10.0))
	var angled_result: Dictionary = Detector.classify_proposed_attachment(
		node, angled_curve, _new_type("FB", "urban"), true)
	_expect(bool(angled_result.get("is_junction", false)), "independent endpoint turn above threshold creates a junction")
	_expect(str(angled_result.get("classification", "")) == "direction_change_junction", "proposed turn reports direction-change classification")

	var profile_curve: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(10.0, 0.0, 0.0))
	var profile_result: Dictionary = Detector.classify_proposed_attachment(
		node, profile_curve, _new_type("FFB", "urban"), true)
	_expect(bool(profile_result.get("is_junction", false)), "proposed incompatible road profile creates a junction")
	_expect(str(profile_result.get("classification", "")) == "profile_transition_junction", "proposal reports profile-transition classification")

	var end_attached_curve: Curve3D = _make_line_curve(Vector3(10.0, 0.0, 0.0), Vector3.ZERO)
	var end_attached_result: Dictionary = Detector.classify_proposed_attachment(
		node, end_attached_curve, _new_type("FB", "urban"), false)
	_expect(not bool(end_attached_result.get("is_junction", true)), "end-point attachment tangent is oriented into its road")

	var offset_node: RoadNode = _new_node(Vector3(25.0, 0.0, 0.0))
	var offset_port := Vector3(26.5, 0.0, 0.0)
	_add_segment(
		offset_node, _new_node(Vector3(36.5, 0.0, 0.0)),
		offset_port, Vector3(36.5, 0.0, 0.0), _new_type("FB", "urban"))
	var offset_curve: Curve3D = _make_line_curve(offset_port, Vector3(16.5, 0.0, 0.0))
	var offset_result: Dictionary = Detector.classify_proposed_attachment(
		offset_node, offset_curve, _new_type("FB", "urban"), true)
	_expect(bool(offset_result.get("is_junction", false)), "proposed aligned physical ports offset from node centre form an offset junction")
	_expect(str(offset_result.get("classification", "")) == "offset_junction", "proposed offset connection reports offset-junction classification")


func _test_attachment_to_waypoint_and_existing_junction() -> void:
	var waypoint: RoadNode = _make_two_approach_node(40.0, true)
	var branch_curve: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(0.0, 0.0, 10.0))
	var branch_result: Dictionary = Detector.classify_proposed_attachment(
		waypoint, branch_curve, _new_type("FB", "urban"), true)
	_expect(bool(branch_result.get("is_junction", false)), "adding a third approach to a curved waypoint creates a branch junction")
	_expect(str(branch_result.get("classification", "")) == "branch_junction", "waypoint promotion reports branch classification")

	var existing_junction: RoadNode = _make_two_approach_node(35.0, false)
	existing_junction.forced_junction = true
	var extension_curve: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(0.0, 0.0, 10.0))
	var extension_result: Dictionary = Detector.classify_proposed_attachment(
		existing_junction, extension_curve, _new_type("FB", "urban"), true)
	_expect(bool(extension_result.get("is_junction", false)), "connection to an existing junction remains junction membership")
	_expect(str(extension_result.get("classification", "")) == "existing_junction_extension", "existing junction attachment is classified as an extension")
	_expect(int(extension_result.get("existing_junction_node_id", -1)) == existing_junction.id, "extension retains the target junction identity")

	var unresolved_node: RoadNode = _new_node(Vector3(50.0, 0.0, 0.0))
	var unresolved_type: RoadType = _new_type("FB", "urban")
	_add_segment(unresolved_node, _new_node(unresolved_node.position), unresolved_node.position, unresolved_node.position, unresolved_type)
	_add_segment(_new_node(unresolved_node.position), unresolved_node, unresolved_node.position, unresolved_node.position, unresolved_type)
	var unresolved_node_result: Dictionary = Detector.classify_node(unresolved_node)
	_expect(
		str(unresolved_node_result.get("classification", "")) == "indeterminate",
		"zero-length existing approaches remain indeterminate without engine tangent baking")
	var unresolved_curve: Curve3D = _make_line_curve(unresolved_node.position, unresolved_node.position + Vector3(10.0, 0.0, 0.0))
	var unresolved_result: Dictionary = Detector.classify_proposed_attachment(
		unresolved_node, unresolved_curve, _new_type("FB", "urban"), true)
	_expect(bool(unresolved_result.get("requires_validation", false)), "proposal preserves an indeterminate existing-node classification")
	_expect(str(unresolved_result.get("classification", "")) == "indeterminate", "degenerate existing approaches are not mislabeled as a branch junction")


func _test_read_only_classification() -> void:
	var node: RoadNode = _make_two_approach_node(10.0, false)
	var before_connections: int = node.segment_ends.size()
	var before_first: RoadSegment = node.segment_ends[0]["segment"]
	var before_second: RoadSegment = node.segment_ends[1]["segment"]
	var candidate: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(0.0, 0.0, 8.0))
	Detector.classify_proposed_attachment(node, candidate, _new_type("FB", "urban"), true)
	_expect(node.segment_ends.size() == before_connections, "classification does not add graph connections")
	_expect(node.segment_ends[0]["segment"] == before_first and node.segment_ends[1]["segment"] == before_second, "classification preserves existing segment references")


func _make_two_approach_node(deviation_deg: float, is_waypoint: bool) -> RoadNode:
	var node: RoadNode = _new_node(Vector3.ZERO)
	node.is_waypoint = is_waypoint
	var type: RoadType = _new_type("FB", "urban")
	var first_outer := Vector3(-10.0, 0.0, 0.0)
	_add_segment(_new_node(first_outer), node, first_outer, Vector3.ZERO, type)
	var direction := Vector3(
		cos(deg_to_rad(deviation_deg)),
		0.0,
		sin(deg_to_rad(deviation_deg)))
	var second_outer: Vector3 = direction * 10.0
	_add_segment(node, _new_node(second_outer), Vector3.ZERO, second_outer, type)
	return node


func _new_node(position: Vector3) -> RoadNode:
	var node := RoadNode.new(position, _nodes.size() + 1)
	_nodes.append(node)
	return node


func _new_type(layout: String, profile_id: String) -> RoadType:
	var road_type := RoadType.new()
	road_type.id = profile_id
	road_type.display_name = profile_id
	road_type.lane_layout_string = layout
	road_type.lane_width = 3.2
	road_type.speed_limit_kmh = 50.0
	road_type.slab_thickness = 0.2
	_road_types.append(road_type)
	return road_type


func _add_segment(
		start_node: RoadNode,
		end_node: RoadNode,
		start_position: Vector3,
		end_position: Vector3,
		road_type: RoadType) -> RoadSegment:
	var segment := RoadSegment.new()
	segment.start_node = start_node
	segment.end_node = end_node
	segment.road_type = road_type
	segment.curve = _make_line_curve(start_position, end_position)
	segment.start_node.add_segment_end(segment, true)
	segment.end_node.add_segment_end(segment, false)
	_segments.append(segment)
	return segment


func _make_line_curve(start: Vector3, end: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	var delta: Vector3 = end - start
	curve.add_point(start, Vector3.ZERO, delta / 3.0)
	curve.add_point(end, -delta / 3.0, Vector3.ZERO)
	return curve


func _cleanup_test_objects() -> void:
	for segment in _segments:
		if is_instance_valid(segment):
			if segment.start_node != null:
				segment.start_node.segment_ends.clear()
			if segment.end_node != null:
				segment.end_node.segment_ends.clear()
			segment.curve = null
			segment.road_type = null
			segment.start_node = null
			segment.end_node = null
			segment.free()
	_segments.clear()
	for node in _nodes:
		if is_instance_valid(node):
			node.segment_ends.clear()
	_nodes.clear()
	for road_type in _road_types:
		if is_instance_valid(road_type):
			road_type._layout = null
	_road_types.clear()


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
