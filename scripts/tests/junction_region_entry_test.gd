extends SceneTree

const Detector = preload("res://scripts/core/road_geometric_interaction_detector.gd")

var _failures: int = 0
var _segments: Array[RoadSegment] = []
var _nodes: Array[RoadNode] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_endpoint_attachment_and_vertical_volume()
	_test_endpoint_edge_tolerance()
	_test_road_footprint_entry_without_endpoint_attachment()
	_test_grade_separated_entry_is_rejected()
	_test_non_junction_nodes_are_ignored()
	_test_distant_junction_is_not_selected()
	_test_overlapping_junctions_remain_distinct_and_ambiguous()
	_test_nearby_unconnected_junctions_remain_separate()
	_test_candidate_connecting_two_distinct_junctions()
	_test_direct_connector_does_not_merge_junctions()
	_test_invalid_duplicate_inputs()
	_test_detection_is_read_only()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_region_entry] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_region_entry] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_endpoint_attachment_and_vertical_volume() -> void:
	var road_type: RoadType = _make_road_type("junction_test")
	var junction: RoadNode = _make_junction(Vector3.ZERO, 100, road_type)
	var patch: Array[Vector3] = JunctionMesh.get_footprint(junction)
	_expect(patch.size() >= 3, "test junction produces a valid visible patch footprint")
	if patch.size() < 3:
		return
	var patch_surface_height: float = patch[0].y + JunctionMesh.JUNCTION_LIFT
	var candidate: Curve3D = _make_line_curve(
		Vector3(0.0, patch_surface_height + 3.5, 0.0),
		Vector3(14.0, patch_surface_height + 3.5, 8.0))
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [junction])
	_expect(bool(result.get("valid", false)), "endpoint attachment query is valid")
	_expect(int(result.get("match_count", 0)) == 1,
		"endpoint within the configured vertical attachment volume matches one junction")
	if int(result.get("match_count", 0)) == 1:
		var match_record: Dictionary = result["matches"][0]
		_expect(int(match_record.get("junction_node_id", -1)) == junction.id,
			"endpoint match retains the exact junction node identity")
		_expect(not match_record.get("endpoint_matches", []).is_empty(),
			"endpoint match identifies which endpoint enters the junction")
		_expect(bool(match_record.get("junction_identity_preserved", false)),
			"junction entry explicitly preserves identity")
		_expect(not bool(match_record.get("merge_with_other_junctions", true)),
			"endpoint attachment does not merge junction entities")
		var endpoint_match: Dictionary = match_record["endpoint_matches"][0]
		_expect(str(endpoint_match.get("topology_classification", "")) == "existing_junction_extension",
			"endpoint attachment also reports the Step 4A existing-junction extension classification")

	var outside_curve: Curve3D = _make_line_curve(
		Vector3(0.0, patch_surface_height + 3.51, 0.0),
		Vector3(14.0, patch_surface_height + 3.51, 8.0))
	var outside_result: Dictionary = Detector.detect_junction_region_entries(
		outside_curve, road_type, [junction])
	_expect(int(outside_result.get("match_count", -1)) == 0,
		"endpoint just outside the vertical attachment volume is rejected")


func _test_endpoint_edge_tolerance() -> void:
	var road_type: RoadType = _make_road_type("edge_test")
	var junction: RoadNode = _make_junction(Vector3.ZERO, 200, road_type)
	var patch: PackedVector2Array = JunctionMesh.get_footprint_xz(junction)
	_expect(patch.size() >= 3, "edge-tolerance junction footprint is valid")
	if patch.size() < 3:
		return
	var edge_point: Vector2 = patch[0]
	var center := Vector2.ZERO
	for point in patch:
		center += point
	center /= float(patch.size())
	var outward: Vector2 = (edge_point - center).normalized()
	var near_point: Vector2 = edge_point + outward * 0.1
	var far_point: Vector2 = edge_point + outward * 0.5
	var patch_height: float = JunctionMesh.get_footprint(junction)[0].y + JunctionMesh.JUNCTION_LIFT
	var options := {
		"minimum_overlap_area_m2": 1000000.0,
		"minimum_overlap_depth_m": 0.0,
	}
	var near_curve: Curve3D = _make_line_curve(
		Vector3(near_point.x, patch_height, near_point.y),
		Vector3(near_point.x + outward.x * 12.0, patch_height, near_point.y + outward.y * 12.0))
	var near_result: Dictionary = Detector.detect_junction_region_entries(
		near_curve, road_type, [junction], options)
	_expect(int(near_result.get("match_count", 0)) == 1,
		"endpoint within edge tolerance attaches to the junction")

	var far_curve: Curve3D = _make_line_curve(
		Vector3(far_point.x, patch_height, far_point.y),
		Vector3(far_point.x + outward.x * 12.0, patch_height, far_point.y + outward.y * 12.0))
	var far_result: Dictionary = Detector.detect_junction_region_entries(
		far_curve, road_type, [junction], options)
	_expect(int(far_result.get("match_count", -1)) == 0,
		"endpoint beyond edge tolerance is not treated as an endpoint snap")


func _test_road_footprint_entry_without_endpoint_attachment() -> void:
	var road_type: RoadType = _make_road_type("footprint_entry")
	var junction: RoadNode = _make_junction(Vector3.ZERO, 300, road_type)
	var patch: PackedVector2Array = JunctionMesh.get_footprint_xz(junction)
	var patch_center := Vector2.ZERO
	for point in patch:
		patch_center += point
	patch_center /= float(patch.size())
	# Build a road whose centreline runs parallel to and just outside one patch
	# edge. Its 6 m-wide physical footprint penetrates the patch, while the
	# centreline and both endpoints remain outside. The previous fixture chose
	# a radial direction from the furthest vertex and continued away from the
	# patch; that did not guarantee any polygon overlap.
	var longest_edge_index: int = 0
	var longest_edge_length_squared: float = -1.0
	for edge_index in range(patch.size()):
		var edge_vector: Vector2 = patch[(edge_index + 1) % patch.size()] - patch[edge_index]
		if edge_vector.length_squared() > longest_edge_length_squared:
			longest_edge_length_squared = edge_vector.length_squared()
			longest_edge_index = edge_index
	var edge_start: Vector2 = patch[longest_edge_index]
	var edge_end: Vector2 = patch[(longest_edge_index + 1) % patch.size()]
	var edge_direction: Vector2 = (edge_end - edge_start).normalized()
	var edge_midpoint: Vector2 = (edge_start + edge_end) * 0.5
	var outward: Vector2 = Vector2(-edge_direction.y, edge_direction.x)
	if outward.dot(edge_midpoint - patch_center) < 0.0:
		outward = -outward
	var candidate_center_offset: float = 1.0
	var endpoint_margin: float = 5.0
	var line_center: Vector2 = edge_midpoint + outward * candidate_center_offset
	var start_xz: Vector2 = line_center - edge_direction * endpoint_margin
	var end_xz: Vector2 = line_center + edge_direction * endpoint_margin
	var patch_height: float = JunctionMesh.get_footprint(junction)[0].y + JunctionMesh.JUNCTION_LIFT
	var candidate: Curve3D = _make_line_curve(
		Vector3(start_xz.x, patch_height, start_xz.y),
		Vector3(end_xz.x, patch_height, end_xz.y))
	var candidate_midpoint: Vector2 = (start_xz + end_xz) * 0.5
	var centreline_stays_outside: bool = true
	for sample_index in range(9):
		var sample_distance: float = candidate.get_baked_length() * float(sample_index) / 8.0
		var sample_position: Vector3 = candidate.sample_baked(sample_distance)
		if Geometry2D.is_point_in_polygon(Vector2(sample_position.x, sample_position.z), patch):
			centreline_stays_outside = false
			break
	_expect(centreline_stays_outside,
		"footprint-only fixture keeps its entire centreline outside the junction patch")
	_expect(JunctionMesh.distance_to_footprint_xz(junction, start_xz) > 0.25
		and JunctionMesh.distance_to_footprint_xz(junction, end_xz) > 0.25,
		"footprint-only fixture keeps both endpoints beyond endpoint attachment tolerance")
	var candidate_footprint: PackedVector2Array = RoadSegment.build_footprint_xz(
		candidate, road_type.total_width(), 2.0)
	var geometric_overlap: Array = Geometry2D.intersect_polygons(candidate_footprint, patch)
	_expect(not geometric_overlap.is_empty(),
		"footprint-only fixture creates a real road-surface overlap")
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [junction])
	_expect(bool(result.get("valid", false)), "footprint-entry query is valid")
	_expect(int(result.get("match_count", 0)) == 1,
		"road footprint entering a junction is detected even when its centreline and endpoints are outside")
	if int(result.get("match_count", 0)) == 1:
		var match_record: Dictionary = result["matches"][0]
		_expect(match_record.get("endpoint_matches", []).is_empty(),
			"footprint-only entry is not mislabeled as endpoint attachment")
		_expect(not match_record.get("overlap_regions", []).is_empty(),
			"footprint-only entry retains its overlap-region evidence")


func _test_grade_separated_entry_is_rejected() -> void:
	var road_type: RoadType = _make_road_type("grade_test")
	var junction: RoadNode = _make_junction(Vector3.ZERO, 400, road_type)
	var candidate: Curve3D = _make_line_curve(
		Vector3(0.0, 6.0, 0.0), Vector3(14.0, 6.0, 8.0))
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [junction])
	_expect(bool(result.get("valid", false)), "grade-separated junction query remains valid")
	_expect(int(result.get("match_count", -1)) == 0,
		"road crossing the patch footprint six metres above it is not attached")


func _test_non_junction_nodes_are_ignored() -> void:
	var road_type: RoadType = _make_road_type("waypoint_test")
	var junction: RoadNode = _make_junction(Vector3(30.0, 0.0, 0.0), 500, road_type)
	var waypoint: RoadNode = RoadNode.new(Vector3.ZERO, 501)
	var candidate: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(14.0, 0.0, 8.0))
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [waypoint, junction])
	_expect(int(result.get("non_junction_nodes", 0)) == 1,
		"ordinary waypoint is ignored as an attachment-region owner")
	_expect(int(result.get("match_count", -1)) == 0,
		"proximity to an ordinary waypoint does not create junction membership")


func _test_distant_junction_is_not_selected() -> void:
	var road_type: RoadType = _make_road_type("nearby_test")
	var first: RoadNode = _make_junction(Vector3.ZERO, 600, road_type)
	var distant: RoadNode = _make_junction(Vector3(30.0, 0.0, 0.0), 700, road_type)
	var candidate: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(14.0, 0.0, 8.0))
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [first, distant])
	_expect(int(result.get("match_count", 0)) == 1,
		"candidate enters only the nearby junction attachment region")
	_expect(int(result.get("junction_node_ids", []).size()) == 1,
		"distant independent junction is not pulled into the attachment")
	if int(result.get("match_count", 0)) == 1:
		_expect(int(result["matches"][0].get("junction_node_id", -1)) == first.id,
			"candidate is matched to the correct nearby junction")
	_expect(not bool(result.get("merge_junctions", true)),
		"detection never merges the nearby junction with the candidate target")


func _test_overlapping_junctions_remain_distinct_and_ambiguous() -> void:
	var road_type: RoadType = _make_road_type("overlap_pair")
	var first: RoadNode = _make_junction(Vector3.ZERO, 800, road_type)
	var second: RoadNode = _make_junction(Vector3(0.2, 0.0, 0.0), 900, road_type)
	var candidate: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(14.0, 0.0, 8.0))
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [first, second])
	_expect(int(result.get("match_count", 0)) == 2,
		"overlapping junction footprints are returned as two separate matches")
	_expect(bool(result.get("ambiguous_start_endpoint", false)),
		"endpoint inside two overlapping junction attachment regions is marked ambiguous")
	_expect(not bool(result.get("merge_junctions", true)),
		"overlapping patch footprints never merge their junction identities")
	_expect(bool(result.get("junction_identities_preserved", false)),
		"result explicitly preserves both junction identities")
	var ids: Array = result.get("junction_node_ids", [])
	_expect(ids.has(first.id) and ids.has(second.id),
		"both original junction node IDs remain in the result")

	var separation: Dictionary = Detector.analyze_junction_separation([first, second])
	_expect(int(separation.get("pair_count", 0)) == 1,
		"pairwise separation analysis reports the overlapping junction pair")
	if int(separation.get("pair_count", 0)) == 1:
		var pair: Dictionary = separation["pairs"][0]
		_expect(bool(pair.get("patches_overlap_xz", false)),
			"pairwise analysis confirms the XZ patch overlap")
		_expect(not bool(pair.get("merge_permitted", true)),
			"pairwise overlap is diagnostic only and cannot merge junctions")


func _test_nearby_unconnected_junctions_remain_separate() -> void:
	var road_type: RoadType = _make_road_type("nearby_independent")
	var first: RoadNode = _make_junction(Vector3.ZERO, 950, road_type)
	var second: RoadNode = _make_junction(Vector3(24.0, 0.0, 0.0), 970, road_type)
	var separation: Dictionary = Detector.analyze_junction_separation([first, second])
	_expect(int(separation.get("pair_count", 0)) == 1,
		"nearby independent junctions are included in separation diagnostics")
	if int(separation.get("pair_count", 0)) == 1:
		var pair: Dictionary = separation["pairs"][0]
		_expect(not bool(pair.get("patches_overlap_xz", true)),
			"nearby independent junction patches remain geometrically separate")
		_expect(not bool(pair.get("has_direct_connector_segment", true)),
			"nearby independent junctions have no inferred connector")
		_expect(str(pair.get("relationship", "")) == "distinct_junctions_no_direct_connector_detected",
			"nearby unconnected junction relationship is explicit")
		_expect(not bool(pair.get("merge_permitted", true)),
			"proximity without connectivity never permits a junction merge")
		_expect(bool(pair.get("junction_identities_preserved", false)),
			"both nearby junction identities are preserved")


func _test_candidate_connecting_two_distinct_junctions() -> void:
	var road_type: RoadType = _make_road_type("two_junction_targets")
	var first: RoadNode = _make_junction(Vector3.ZERO, 980, road_type)
	var second: RoadNode = _make_junction(Vector3(30.0, 0.0, 0.0), 990, road_type)
	var patch_height: float = JunctionMesh.get_footprint(first)[0].y + JunctionMesh.JUNCTION_LIFT
	var candidate: Curve3D = _make_line_curve(
		Vector3(0.0, patch_height, 0.0), Vector3(30.0, patch_height, 0.0))
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [first, second])
	_expect(bool(result.get("valid", false)), "two-junction candidate query is valid")
	_expect(bool(result.get("connects_distinct_junctions", false)),
		"candidate endpoints targeting different junctions are explicitly identified")
	_expect(not bool(result.get("merge_junctions", true)),
		"a road connecting two junctions does not merge their identities")
	var start_targets: Array = result.get("start_endpoint_junction_ids", [])
	var end_targets: Array = result.get("end_endpoint_junction_ids", [])
	_expect(start_targets.size() == 1 and int(start_targets[0]) == first.id,
		"candidate start endpoint retains the first junction identity")
	_expect(end_targets.size() == 1 and int(end_targets[0]) == second.id,
		"candidate end endpoint retains the second junction identity")


func _test_direct_connector_does_not_merge_junctions() -> void:
	var road_type: RoadType = _make_road_type("connector_test")
	var first: RoadNode = _make_junction(Vector3.ZERO, 1000, road_type)
	var second: RoadNode = _make_junction(Vector3(8.0, 0.0, 0.0), 1100, road_type)
	var connector: RoadSegment = _add_segment(
		first, second, _make_line_curve(first.position, second.position), road_type, 1200)
	var separation: Dictionary = Detector.analyze_junction_separation([first, second])
	_expect(int(separation.get("pair_count", 0)) == 1,
		"directly connected junctions are included in pairwise diagnostics")
	if int(separation.get("pair_count", 0)) == 1:
		var pair: Dictionary = separation["pairs"][0]
		_expect(bool(pair.get("has_direct_connector_segment", false)),
			"short road between junction nodes is identified explicitly")
		var connectors: Array = pair.get("direct_connector_segments", [])
		_expect(connectors.size() == 1 and int(connectors[0].get("segment_uid", -1)) == connector.uid,
			"connector segment identity and length metadata are retained")
		_expect(str(pair.get("relationship", "")) == "separate_junctions_connected_by_road_segment",
			"connected junctions remain separate entities")
		_expect(not bool(pair.get("merge_permitted", true)),
			"direct road connection does not automatically merge the junctions")


func _test_invalid_duplicate_inputs() -> void:
	var road_type: RoadType = _make_road_type("invalid_test")
	var junction: RoadNode = _make_junction(Vector3.ZERO, 1300, road_type)
	var candidate: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(14.0, 0.0, 8.0))
	var invalid_node := RoadNode.new(Vector3.ZERO, 1400)
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [junction, junction, invalid_node, null])
	_expect(int(result.get("match_count", 0)) == 1,
		"duplicate junction entries do not duplicate the match")
	_expect(int(result.get("duplicate_nodes", 0)) == 1,
		"duplicate junction input is counted")
	_expect(int(result.get("non_junction_nodes", 0)) >= 1,
		"unclassified ordinary node is ignored")
	_expect(int(result.get("invalid_nodes", 0)) >= 1,
		"null or invalid node input is reported")


func _test_detection_is_read_only() -> void:
	var road_type: RoadType = _make_road_type("readonly_test")
	var junction: RoadNode = _make_junction(Vector3.ZERO, 1500, road_type)
	var connection_count: int = junction.segment_ends.size()
	var segment_count: int = _segments.size()
	var candidate: Curve3D = _make_line_curve(Vector3.ZERO, Vector3(14.0, 0.0, 8.0))
	var result: Dictionary = Detector.detect_junction_region_entries(
		candidate, road_type, [junction])
	var pair_result: Dictionary = Detector.analyze_junction_separation([junction])
	_expect(bool(result.get("read_only", false)), "junction-entry detector declares read-only behavior")
	_expect(bool(pair_result.get("read_only", false)), "junction separation analysis declares read-only behavior")
	_expect(junction.segment_ends.size() == connection_count,
		"junction-entry detection does not change node connections")
	_expect(_segments.size() == segment_count,
		"junction-entry detection does not add or remove road segments")


func _make_junction(center: Vector3, id_base: int, road_type: RoadType) -> RoadNode:
	var junction := RoadNode.new(center, id_base)
	junction.forced_junction = true
	_nodes.append(junction)
	for arm_index in range(3):
		var angle: float = deg_to_rad(float(arm_index) * 120.0)
		var direction := Vector3(cos(angle), 0.0, sin(angle))
		var far_position: Vector3 = center + direction * 16.0
		var far_node := RoadNode.new(far_position, id_base + arm_index + 1)
		_nodes.append(far_node)
		_add_segment(junction, far_node, _make_line_curve(center, far_position), road_type,
			id_base * 10 + arm_index + 1)
	return junction


func _add_segment(
		start_node: RoadNode,
		end_node: RoadNode,
		curve: Curve3D,
		road_type: RoadType,
		uid: int) -> RoadSegment:
	var segment := RoadSegment.new()
	segment.uid = uid
	segment.start_node = start_node
	segment.end_node = end_node
	segment.curve = curve
	segment.road_type = road_type
	_segments.append(segment)
	start_node.add_segment_end(segment, true)
	end_node.add_segment_end(segment, false)
	return segment


func _make_road_type(identifier: String) -> RoadType:
	var road_type := RoadType.new()
	road_type.id = identifier
	road_type.display_name = identifier
	road_type.lane_layout_string = "FB"
	road_type.lane_width = 3.0
	_road_types.append(road_type)
	return road_type


func _make_line_curve(start: Vector3, finish: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	var delta: Vector3 = finish - start
	curve.add_point(start, Vector3.ZERO, delta / 3.0)
	curve.add_point(finish, -delta / 3.0, Vector3.ZERO)
	return curve


func _cleanup_test_objects() -> void:
	# Break node -> segment references before freeing the cyclic test graph.
	for node in _nodes:
		if is_instance_valid(node):
			node.segment_ends.clear()
	# RoadSegment extends Node3D, so it must be freed explicitly. RoadNode
	# extends RefCounted and must only have its references released.
	for segment in _segments:
		if is_instance_valid(segment):
			segment.curve = null
			segment.road_type = null
			segment.start_node = null
			segment.end_node = null
			segment.free()
	_segments.clear()
	_nodes.clear()
	_road_types.clear()

func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
