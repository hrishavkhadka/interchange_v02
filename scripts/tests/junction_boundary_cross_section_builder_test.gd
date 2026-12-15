extends SceneTree

const Builder = preload("res://scripts/core/junction_boundary_cross_section_builder.gd")
const Placer = preload("res://scripts/core/junction_boundary_setback_placer.gd")
const LocalValidator = preload("res://scripts/core/junction_boundary_setback_constraint_validator.gd")
const VirtualPath = preload("res://scripts/core/virtual_road_path.gd")
const RoadNodeScript = preload("res://scripts/core/road_node.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _next_node_id: int = 12000
var _nodes: Array[RoadNode] = []
var _segments: Array[RoadSegment] = []
var _curves: Array[Curve3D] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_builds_straight_road_cross_section_and_outer_edges()
	_test_lane_edges_are_sorted_and_shared_boundaries_are_preserved()
	_test_four_lane_layout_tiles_the_full_road_width()
	_test_reversed_native_traversal_maps_lane_indices_and_offsets()
	_test_curved_approach_uses_local_tangent_for_cross_section()
	_test_sloped_approach_preserves_grade_and_horizontal_lateral_edges()
	_test_boundary_after_waypoint_uses_the_sampled_source_segment()
	_test_negative_boundary_station_uses_the_inward_tangent()
	_test_local_step_7b_b1_failure_blocks_cross_section()
	_test_incomplete_adjacent_pair_scan_is_rejected()
	_test_rejected_adjacent_clearance_blocks_cross_section()
	_test_not_evaluated_adjacent_clearance_blocks_cross_section()
	_test_accepted_adjacent_clearance_allows_cross_section()
	_test_no_adjacent_chain_allows_cross_section_when_scan_is_complete()
	_test_missing_local_constraint_record_invalidates_snapshot()
	_test_stale_boundary_position_is_rejected()
	_test_stale_boundary_tangent_is_rejected()
	_test_stale_boundary_curve_metadata_is_rejected()
	_test_stale_road_profile_snapshot_is_rejected()
	_test_stale_lane_offset_snapshot_is_rejected()
	_test_reversed_lane_source_index_mapping_is_validated()
	_test_placement_rejection_is_not_misreported_as_not_evaluated()
	_test_unplaced_boundary_is_not_evaluated()
	_test_negative_tangent_extension_has_no_native_curve_station()
	_test_exact_waypoint_boundary_uses_next_path_segment()
	_test_duplicate_adjacent_node_result_is_rejected()
	_test_adjacent_result_unknown_status_is_rejected()
	_test_b2_pair_without_current_approach_identity_is_rejected()
	_test_one_sided_b2_rejection_without_local_candidates_does_not_invalidate_this_junction()
	_test_ambiguous_reverse_candidates_reject_the_implicated_local_approach()
	_test_unknown_reverse_candidate_approach_is_rejected()
	_test_one_sided_pair_without_either_side_identity_is_rejected()
	_test_b2_pair_record_must_be_read_only()
	_test_mutated_downstream_segment_invalidates_path_snapshot()
	_test_mutated_downstream_profile_invalidates_path_snapshot()
	_test_source_inputs_remain_unchanged()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_boundary_cross_section_builder] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_boundary_cross_section_builder] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_builds_straight_road_cross_section_and_outer_edges() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(bool(result.get("valid", false)), "straight cross-section result is structurally valid")
	_expect(str(section.get("cross_section_status", "")) == "built", "straight approach cross-section is built")
	_expect(absf(float(section.get("road_width_m", NAN)) - 6.4) < 0.001, "road width is taken from the boundary segment road profile")
	_expect(Vector3(section.get("centerline_position", Vector3.ZERO)).distance_to(Vector3(6.0, 0.0, 0.0)) < 0.01, "centreline position matches the accepted boundary station")
	_expect(Vector3(section.get("road_left_edge_position", Vector3.ZERO)).distance_to(Vector3(6.0, 0.0, -3.2)) < 0.01, "left road edge is calculated along the path-left normal")
	_expect(Vector3(section.get("road_right_edge_position", Vector3.ZERO)).distance_to(Vector3(6.0, 0.0, 3.2)) < 0.01, "right road edge is calculated along the path-right normal")
	_expect(bool(section.get("is_read_only", false)), "individual cross-section is marked read-only")
	_expect(not bool(result.get("ready_for_patch", true)), "cross-section result does not authorize patch construction")


func _test_lane_edges_are_sorted_and_shared_boundaries_are_preserved() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	var edges: Array = section.get("lateral_edges", [])
	_expect(edges.size() == 3, "two adjacent lanes produce three unique lateral edges")
	if edges.size() == 3:
		_expect(absf(float(edges[0]["offset_m"]) + 3.2) < 0.001, "leftmost lane edge is ordered first")
		_expect(absf(float(edges[1]["offset_m"])) < 0.001, "shared lane boundary is ordered between outer edges")
		_expect(absf(float(edges[2]["offset_m"]) - 3.2) < 0.001, "rightmost lane edge is ordered last")
		_expect(str(edges[1]["edge_role"]) == "lane_boundary", "shared internal edge is identified as a lane boundary")
		_expect(edges[1]["adjacent_lane_ids"].size() == 2, "shared boundary retains both adjacent lane identities")
	_expect(bool(section.get("edge_order_is_valid", false)), "lane and road edges have a validated continuous order")


func _test_four_lane_layout_tiles_the_full_road_width() -> void:
	var fixture: Dictionary = _make_fixture(
		Vector3.ZERO, Vector3(24.0, 0.0, 0.0), true, 6.0,
		Vector3.ZERO, Vector3.ZERO, 0.0, "FFBB")
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	var lanes: Array = section.get("lane_records", [])
	var edges: Array = section.get("lateral_edges", [])
	_expect(str(section.get("cross_section_status", "")) == "built", "four-lane road cross-section is built")
	_expect(lanes.size() == 4, "four-lane source profile produces four lane records")
	_expect(edges.size() == 5, "four adjacent lanes produce five unique lateral edges")
	_expect(absf(float(section.get("road_width_m", NAN)) - 12.8) < 0.001, "four-lane road width matches lane count and width")
	if edges.size() == 5:
		_expect(absf(float(edges[0]["offset_m"]) + 6.4) < 0.001, "four-lane left outer edge is ordered first")
		_expect(absf(float(edges[4]["offset_m"]) - 6.4) < 0.001, "four-lane right outer edge is ordered last")


func _test_reversed_native_traversal_maps_lane_indices_and_offsets() -> void:
	var fixture: Dictionary = _make_fixture(Vector3(-20.0, 0.0, 0.0), Vector3.ZERO, false, 6.0)
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	var lanes: Array = section.get("lane_records", [])
	_expect(str(section.get("cross_section_status", "")) == "built", "reversed native approach cross-section is built")
	_expect(Vector3(section.get("path_tangent", Vector3.ZERO)).dot(Vector3.LEFT) > 0.999, "reversed cross-section tangent points outward along virtual path")
	_expect(not bool(section.get("segment_from_is_start", true)), "reversed source traversal is preserved")
	_expect(lanes.size() == 2, "both reversed path lanes are retained")
	if lanes.size() == 2:
		var lane_zero: Dictionary = _find_lane(lanes, 0)
		var lane_one: Dictionary = _find_lane(lanes, 1)
		_expect(int(lane_zero.get("source_lane_index", -1)) == 1, "first path lane maps to the reversed native lane index")
		_expect(int(lane_one.get("source_lane_index", -1)) == 0, "second path lane maps to the first native lane index")
		_expect(absf(float(lane_zero.get("path_lateral_offset_m", NAN)) - 1.6) < 0.001, "reversed native offset is converted to path-right coordinates")
		_expect(absf(float(lane_one.get("path_lateral_offset_m", NAN)) + 1.6) < 0.001, "opposite reversed lane offset is preserved")


func _test_curved_approach_uses_local_tangent_for_cross_section() -> void:
	var fixture: Dictionary = _make_fixture(
		Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 7.0,
		Vector3(6.0, 0.0, -5.0), Vector3(-6.0, 0.0, -5.0))
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	var expected_sample: Dictionary = fixture["approach"]["path"].sample_at_distance(7.0)
	_expect(str(section.get("cross_section_status", "")) == "built", "curved approach cross-section is built")
	_expect(Vector3(section.get("path_tangent", Vector3.ZERO)).dot(Vector3(expected_sample["tangent"])) > 0.999,
		"cross-section uses the local curved-path tangent at the boundary station")
	_expect(absf(Vector3(section.get("right_vector", Vector3.ZERO)).dot(Vector3(section.get("path_tangent", Vector3.ZERO)))) < 0.0001,
		"cross-section right vector is perpendicular to the local 3D tangent")
	_expect(Vector3(section.get("centerline_position", Vector3.ZERO)).distance_to(Vector3(expected_sample["position"])) < 0.01,
		"curved cross-section centre matches the true arc-length path sample")


func _test_sloped_approach_preserves_grade_and_horizontal_lateral_edges() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 10.0, 0.0), true, 5.0)
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "built", "sloped approach cross-section is built")
	_expect(absf(float(section.get("grade_percent", NAN)) - 50.0) < 0.1, "cross-section reports signed rise/run grade in percent")
	_expect(absf(Vector3(section.get("right_vector", Vector3.ZERO)).y) < 0.0001, "lateral direction remains horizontal on a graded road")
	_expect(absf(Vector3(section.get("up_vector", Vector3.ZERO)).dot(Vector3(section.get("path_tangent", Vector3.ZERO)))) < 0.0001,
		"cross-section up axis is perpendicular to the 3D road tangent")
	_expect(absf(Vector3(section.get("road_left_edge_position", Vector3.ZERO)).y - Vector3(section.get("centerline_position", Vector3.ZERO)).y) < 0.0001,
		"road edge retains the local centreline elevation")
	var orientation: Basis = section.get("orientation_basis", Basis())
	_expect(absf(orientation.determinant() - 1.0) < 0.001,
		"sloped cross-section orientation basis remains right-handed")


func _test_boundary_after_waypoint_uses_the_sampled_source_segment() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(10.0, 0.0, 0.0), true, 12.0,
		Vector3.ZERO, Vector3.ZERO, 10.0)
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	var second_segment: RoadSegment = fixture["second_segment"]
	_expect(str(section.get("cross_section_status", "")) == "built", "waypoint-crossing boundary cross-section is built")
	_expect(section.get("boundary_segment") == second_segment, "cross-section uses the source segment containing the boundary station")
	_expect(int(section.get("boundary_path_entry_index", -1)) == 1, "cross-section retains the virtual path entry index")
	_expect(is_equal_approx(float(section.get("boundary_segment_station_m", NAN)), 2.0),
		"cross-section retains the local station on the second segment")


func _test_negative_boundary_station_uses_the_inward_tangent() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, -1.0)
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "built", "negative tangent boundary cross-section is built")
	_expect(str(section.get("sample_source", "")) == "finite_inward_tangent_extension", "negative boundary retains its tangent-extension source")
	_expect(Vector3(section.get("centerline_position", Vector3.ZERO)).distance_to(Vector3(-1.0, 0.0, 0.0)) < 0.01,
		"negative station cross-section is evaluated behind the physical port")
	_expect(int(section.get("boundary_path_entry_index", 0)) == -1,
		"tangent-extension boundary is not assigned a virtual path entry")
	_expect(is_nan(float(section.get("boundary_segment_station_m", 0.0))),
		"tangent-extension boundary does not claim a native curve station")


func _test_local_step_7b_b1_failure_blocks_cross_section() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["local_constraints"] = LocalValidator.validate(fixture["placement"], {
		"maximum_junction_extent_m": 4.0,
		"minimum_remaining_road_length_m": 0.0,
	})
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "rejected", "B1 local constraint failure blocks cross-section construction")
	_expect(str(section.get("reason", "")) == "step_7b_b1_local_constraints_not_accepted", "B1 rejection has a specific cross-section reason")
	_expect(int(result.get("built_approach_count", -1)) == 0, "B1-rejected boundary is not counted as built")


func _test_incomplete_adjacent_pair_scan_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var options: Dictionary = {"adjacent_pair_scan_complete": false}
	var result: Dictionary = Builder.build(
		fixture["placement"], fixture["enumeration"], fixture["local_constraints"], [], options)
	_expect(not bool(result.get("valid", false)), "incomplete B2 adjacent-pair scan is rejected")
	_expect(str(result.get("reason", "")) == "complete_step_7b_b2_adjacent_pair_scan_is_required",
		"missing adjacent scan completion has a specific diagnostic")


func _test_rejected_adjacent_clearance_blocks_cross_section() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Array = [_make_adjacent_result(700, 701, "approach_a", "remote_approach", "rejected")]
	var result: Dictionary = _build(fixture, adjacent)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "rejected", "rejected B2 clearance blocks cross-section construction")
	_expect(str(section.get("reason", "")) == "step_7b_b2_adjacent_clearance_not_accepted", "B2 rejection has a specific cross-section reason")


func _test_not_evaluated_adjacent_clearance_blocks_cross_section() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Array = [_make_adjacent_result(700, 701, "approach_a", "remote_approach", "not_evaluated")]
	var result: Dictionary = _build(fixture, adjacent)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "rejected", "not-evaluated B2 clearance blocks cross-section construction")


func _test_accepted_adjacent_clearance_allows_cross_section() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Array = [_make_adjacent_result(700, 701, "approach_a", "remote_approach", "accepted")]
	var result: Dictionary = _build(fixture, adjacent)
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "built",
		"accepted B2 adjacent clearance permits cross-section construction")


func _test_no_adjacent_chain_allows_cross_section_when_scan_is_complete() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var no_shared_chain_result: Dictionary = {
		"valid": true,
		"is_read_only": true,
		"status": "no_shared_approach_chains",
		"node_id_a": 700,
		"node_id_b": 701,
		"pair_results": [],
	}
	var result: Dictionary = _build(fixture, [no_shared_chain_result])
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "built",
		"complete scan with no shared chain does not invent an adjacent-junction restriction")


func _test_missing_local_constraint_record_invalidates_snapshot() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["local_constraints"]["approach_results"] = []
	var result: Dictionary = _build(fixture)
	_expect(not bool(result.get("valid", false)), "missing B1 approach record invalidates the cross-section input snapshot")


func _test_stale_boundary_position_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["placement"]["approach_results"][0]["boundary_position"] = Vector3(99.0, 0.0, 0.0)
	var result: Dictionary = _build(fixture)
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "rejected",
		"stale boundary position is rejected against the source path sample")


func _test_stale_boundary_tangent_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["placement"]["approach_results"][0]["path_tangent"] = Vector3.BACK
	var result: Dictionary = _build(fixture)
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "rejected",
		"stale boundary tangent is rejected against the source path tangent")


func _test_stale_boundary_curve_metadata_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["placement"]["approach_results"][0]["boundary_curve_t"] = 0.75
	var result: Dictionary = _build(fixture)
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "rejected",
		"stale Bezier parameter metadata is rejected against the source path sample")


func _test_stale_road_profile_snapshot_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["placement"]["approach_results"][0]["road_width_m"] = 99.0
	var result: Dictionary = _build(fixture)
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "rejected",
		"stale road width snapshot is rejected before lane edges are calculated")


func _test_stale_lane_offset_snapshot_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var enumeration: Dictionary = fixture["enumeration"]
	var approach: Dictionary = enumeration["approaches"][0]
	var lanes: Array = approach["lanes"]
	var lane_zero: Dictionary = lanes[0]
	var path_segments: Array = lane_zero["path_segments"]
	path_segments[0]["path_lateral_offset_m"] = 99.0
	lane_zero["path_segments"] = path_segments
	lanes[0] = lane_zero
	approach["lanes"] = lanes
	enumeration["approaches"] = [approach]
	fixture["enumeration"] = enumeration
	var result: Dictionary = _build(fixture)
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "rejected",
		"stale lane offset snapshot is rejected before edge positions are emitted")


func _test_reversed_lane_source_index_mapping_is_validated() -> void:
	var fixture: Dictionary = _make_fixture(Vector3(-20.0, 0.0, 0.0), Vector3.ZERO, false, 6.0)
	var enumeration: Dictionary = fixture["enumeration"]
	var approach: Dictionary = enumeration["approaches"][0]
	var lanes: Array = approach["lanes"]
	var lane_zero: Dictionary = lanes[0]
	var path_segments: Array = lane_zero["path_segments"]
	path_segments[0]["source_lane_index"] = 0
	lane_zero["path_segments"] = path_segments
	lanes[0] = lane_zero
	approach["lanes"] = lanes
	enumeration["approaches"] = [approach]
	fixture["enumeration"] = enumeration
	var result: Dictionary = _build(fixture)
	_expect(str(_find_approach(result, "approach_a").get("cross_section_status", "")) == "rejected",
		"reversed path lane cannot be remapped to the wrong native source lane")


func _test_placement_rejection_is_not_misreported_as_not_evaluated() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["placement"]["approach_results"][0]["placement_status"] = "rejected"
	fixture["placement"]["approach_results"][0]["reason"] = "synthetic_boundary_failure"
	fixture["local_constraints"] = LocalValidator.validate(fixture["placement"], {
		"maximum_junction_extent_m": 30.0,
		"minimum_remaining_road_length_m": 0.0,
	})
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "rejected",
		"explicitly rejected placement remains rejected in the cross-section result")
	_expect(str(section.get("reason", "")) == "synthetic_boundary_failure",
		"placement rejection reason is preserved")
	_expect(int(result.get("not_evaluated_approach_count", -1)) == 0,
		"rejected placement is not counted as not evaluated")


func _test_unplaced_boundary_is_not_evaluated() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	fixture["placement"]["approach_results"][0]["placement_status"] = "no_reference"
	fixture["local_constraints"] = LocalValidator.validate(fixture["placement"], {
		"maximum_junction_extent_m": 30.0,
		"minimum_remaining_road_length_m": 0.0,
	})
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "not_evaluated", "unplaced boundary remains not evaluated")
	_expect(int(result.get("not_evaluated_approach_count", 0)) == 1, "unplaced approach is counted as not evaluated")


func _test_negative_tangent_extension_has_no_native_curve_station() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, -1.0)
	var placement_approach: Dictionary = fixture["placement"]["approach_results"][0]
	_expect(int(placement_approach.get("boundary_path_entry_index", 0)) == -1,
		"placer records tangent-extension boundary without a path entry")
	_expect(is_nan(float(placement_approach.get("boundary_segment_station_m", 0.0))),
		"placer records no native curve station for tangent extension")


func _test_exact_waypoint_boundary_uses_next_path_segment() -> void:
	var fixture: Dictionary = _make_fixture(
		Vector3.ZERO, Vector3(10.0, 0.0, 0.0), true, 10.0,
		Vector3.ZERO, Vector3.ZERO, 10.0)
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "built",
		"cross-section at exact waypoint station is built")
	_expect(section.get("boundary_segment") == fixture["second_segment"],
		"right-continuous exact-waypoint sample selects the next segment")
	_expect(int(section.get("boundary_path_entry_index", -1)) == 1,
		"exact-waypoint boundary records the next path entry")
	_expect(absf(float(section.get("boundary_segment_station_m", NAN))) < 0.001,
		"exact-waypoint boundary has zero local station on the next segment")


func _test_duplicate_adjacent_node_result_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Array = [
		_make_adjacent_result(700, 701, "approach_a", "remote_approach", "accepted"),
		_make_adjacent_result(700, 701, "approach_a", "remote_approach", "accepted"),
	]
	var result: Dictionary = _build(fixture, adjacent)
	_expect(not bool(result.get("valid", false)),
		"duplicate adjacent-junction snapshots are rejected")
	_expect(str(result.get("reason", "")) == "adjacent_clearance_results_contain_a_duplicate_neighbour_node",
		"duplicate adjacent-junction snapshot has a specific diagnostic")


func _test_adjacent_result_unknown_status_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Dictionary = _make_adjacent_result(700, 701, "approach_a", "remote_approach", "accepted")
	adjacent["status"] = "clearance_maybe"
	var result: Dictionary = _build(fixture, [adjacent])
	_expect(not bool(result.get("valid", false)),
		"unknown adjacent-clearance result status is rejected")
	_expect(str(result.get("reason", "")) == "adjacent_clearance_result_has_an_unknown_status",
		"unknown B2 status has a specific diagnostic")


func _test_b2_pair_without_current_approach_identity_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Dictionary = _make_adjacent_result(700, 701, "approach_a", "remote_approach", "accepted")
	adjacent["pair_results"][0]["approach_id_a"] = ""
	var result: Dictionary = _build(fixture, [adjacent])
	_expect(not bool(result.get("valid", false)),
		"B2 pair without current-junction approach identity is rejected")
	_expect(str(result.get("reason", "")) == "adjacent_clearance_pair_has_no_approach_identity_for_this_junction",
		"unattributable B2 pair has a specific diagnostic")


func _test_one_sided_b2_rejection_without_local_candidates_does_not_invalidate_this_junction() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Dictionary = _make_adjacent_result(700, 701, "", "remote_approach", "rejected")
	adjacent["pair_results"][0]["candidate_reverse_approach_ids"] = []
	var result: Dictionary = _build(fixture, [adjacent])
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(bool(result.get("valid", false)), "one-sided unmatched B2 record with no local reverse candidates is structurally valid")
	_expect(str(section.get("cross_section_status", "")) == "built", "a B2 rejection belonging only to the neighbouring side does not block this junction")


func _test_ambiguous_reverse_candidates_reject_the_implicated_local_approach() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Dictionary = _make_adjacent_result(700, 701, "", "remote_approach", "rejected")
	adjacent["pair_results"][0]["candidate_reverse_approach_ids"] = ["approach_a"]
	var result: Dictionary = _build(fixture, [adjacent])
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(bool(result.get("valid", false)), "ambiguous reverse-path attribution retains a valid diagnostic result")
	_expect(str(section.get("cross_section_status", "")) == "rejected", "ambiguous reverse match blocks the implicated local approach")
	_expect(str(section.get("reason", "")) == "step_7b_b2_adjacent_clearance_not_accepted", "ambiguous reverse match has the standard adjacent-clearance rejection")


func _test_unknown_reverse_candidate_approach_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Dictionary = _make_adjacent_result(700, 701, "", "remote_approach", "rejected")
	adjacent["pair_results"][0]["candidate_reverse_approach_ids"] = ["missing_local_approach"]
	var result: Dictionary = _build(fixture, [adjacent])
	_expect(not bool(result.get("valid", false)), "unknown candidate reverse approach identity is rejected")
	_expect(str(result.get("reason", "")) == "adjacent_clearance_result_references_an_unknown_approach", "unknown reverse approach has a specific diagnostic")


func _test_one_sided_pair_without_either_side_identity_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Dictionary = _make_adjacent_result(700, 701, "", "", "rejected")
	adjacent["pair_results"][0]["candidate_reverse_approach_ids"] = []
	var result: Dictionary = _build(fixture, [adjacent])
	_expect(not bool(result.get("valid", false)), "pair without either direct approach identity is rejected")
	_expect(str(result.get("reason", "")) == "adjacent_clearance_pair_has_no_approach_identity_on_either_side", "fully unattributable pair has a specific diagnostic")


func _test_b2_pair_record_must_be_read_only() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var adjacent: Dictionary = _make_adjacent_result(700, 701, "approach_a", "remote_approach", "accepted")
	adjacent["pair_results"][0]["is_read_only"] = false
	var result: Dictionary = _build(fixture, [adjacent])
	_expect(not bool(result.get("valid", false)),
		"mutable B2 pair record is rejected")
	_expect(str(result.get("reason", "")) == "adjacent_clearance_pair_record_is_not_read_only",
		"mutable B2 pair has a specific diagnostic")


func _test_mutated_downstream_segment_invalidates_path_snapshot() -> void:
	var fixture: Dictionary = _make_fixture(
		Vector3.ZERO, Vector3(10.0, 0.0, 0.0), true, 6.0,
		Vector3.ZERO, Vector3.ZERO, 10.0)
	var second_segment: RoadSegment = fixture["second_segment"]
	second_segment.curve.set_point_out(0, Vector3(3.0, 0.0, 5.0))
	second_segment.curve.set_point_in(1, Vector3(-3.0, 0.0, -5.0))
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "rejected",
		"changed downstream source geometry invalidates the previously built virtual path snapshot")
	_expect(str(section.get("reason", "")) == "virtual_path_entry_geometry_or_cumulative_station_snapshot_is_stale",
		"stale virtual-path geometry has a specific diagnostic")


func _test_mutated_downstream_profile_invalidates_path_snapshot() -> void:
	var fixture: Dictionary = _make_fixture(
		Vector3.ZERO, Vector3(10.0, 0.0, 0.0), true, 6.0,
		Vector3.ZERO, Vector3.ZERO, 10.0)
	var second_segment: RoadSegment = fixture["second_segment"]
	second_segment.road_type.lane_layout_string = "BB"
	var result: Dictionary = _build(fixture)
	var section: Dictionary = _find_approach(result, "approach_a")
	_expect(str(section.get("cross_section_status", "")) == "rejected",
		"downstream lane-profile change invalidates the existing virtual path and lane mapping")
	_expect(str(section.get("reason", "")) == "virtual_path_live_chain_does_not_match_snapshot",
		"stale downstream profile has a specific live-chain diagnostic")


func _test_source_inputs_remain_unchanged() -> void:
	var fixture: Dictionary = _make_fixture(Vector3.ZERO, Vector3(20.0, 0.0, 0.0), true, 6.0)
	var original_position: Vector3 = fixture["placement"]["approach_results"][0]["boundary_position"]
	var original_station: float = fixture["placement"]["approach_results"][0]["boundary_station_m"]
	var result: Dictionary = _build(fixture)
	_expect(bool(result.get("valid", false)), "input immutability fixture builds successfully")
	_expect(Vector3(fixture["placement"]["approach_results"][0]["boundary_position"]) == original_position,
		"cross-section build does not modify the placement source position")
	_expect(is_equal_approx(float(fixture["placement"]["approach_results"][0]["boundary_station_m"]), original_station),
		"cross-section build does not modify the placement source station")


func _build(fixture: Dictionary, adjacent_results: Array = []) -> Dictionary:
	return Builder.build(
		fixture["placement"],
		fixture["enumeration"],
		fixture["local_constraints"],
		adjacent_results,
		{"adjacent_pair_scan_complete": true})


func _make_adjacent_result(
		node_a: int,
		node_b: int,
		approach_a: String,
		approach_b: String,
		evaluation_status: String) -> Dictionary:
	return {
		"valid": true,
		"is_read_only": true,
		"status": "clearance_accepted" if evaluation_status == "accepted" else "insufficient_clearance_or_pair_validation_failed",
		"node_id_a": node_a,
		"node_id_b": node_b,
		"pair_results": [{
			"approach_id_a": approach_a,
			"approach_id_b": approach_b,
			"evaluation_status": evaluation_status,
			"is_read_only": true,
			"boundary_station_a_m": 6.0,
			"boundary_station_b_m": 6.0,
			"node_id_a": node_a,
			"node_id_b": node_b,
			"reason": "test_pair_%s" % evaluation_status,
		}],
	}


func _make_fixture(
		start_position: Vector3,
		end_position: Vector3,
		endpoint_is_start: bool,
		boundary_station_m: float,
		start_out: Vector3 = Vector3.ZERO,
		end_in: Vector3 = Vector3.ZERO,
		second_segment_length_m: float = 0.0,
		lane_layout_string: String = "FB") -> Dictionary:
	var junction_position: Vector3 = start_position if endpoint_is_start else end_position
	var far_position: Vector3 = end_position if endpoint_is_start else start_position
	var junction: RoadNode = _make_node(junction_position)
	var far: RoadNode = _make_node(far_position, second_segment_length_m > 0.0)
	var road_type: RoadType = _make_road_type(lane_layout_string, "test_profile")
	var native_start_node: RoadNode = junction if endpoint_is_start else far
	var native_end_node: RoadNode = far if endpoint_is_start else junction
	var first_segment: RoadSegment = _connect_segment(start_position, end_position, road_type, start_out, end_in, native_start_node, native_end_node, endpoint_is_start)
	var segments: Array[RoadSegment] = [first_segment]
	var second_segment: RoadSegment = null
	var second_road_type: RoadType = null
	if second_segment_length_m > 0.0:
		var direction: Vector3 = (far_position - junction_position).normalized()
		var second_far_position: Vector3 = far_position + direction * second_segment_length_m
		var second_far: RoadNode = _make_node(second_far_position)
		second_road_type = _make_road_type(lane_layout_string, "test_profile")
		if endpoint_is_start:
			second_segment = _connect_segment(far_position, second_far_position, second_road_type, Vector3.ZERO, Vector3.ZERO, far, second_far, true)
		else:
			second_segment = _connect_segment(second_far_position, far_position, second_road_type, Vector3.ZERO, Vector3.ZERO, second_far, far, false)
		segments.append(second_segment)
	var path: VirtualRoadPath = VirtualPath.build(first_segment, endpoint_is_start)
	var approach_id: String = "approach_a"
	var lanes: Array[Dictionary] = _make_lane_descriptors(approach_id, path, road_type)
	var approach: Dictionary = {
		"approach_id": approach_id,
		"segment": first_segment,
		"segment_uid": first_segment.uid,
		"endpoint_is_start": endpoint_is_start,
		"physical_port": first_segment.get_endpoint_position(endpoint_is_start),
		"outward_tangent": first_segment.get_endpoint_outward_tangent(endpoint_is_start),
		"path": path,
		"path_total_length_m": path.total_length,
		"path_stop_reason": path.stop_reason,
		"lanes": lanes,
	}
	var enumeration: Dictionary = {
		"valid": true,
		"is_junction": true,
		"status": "enumerated",
		"node_id": 700,
		"approaches": [approach],
		"is_read_only": true,
	}
	var entries: Array[Dictionary] = path.get_entries()
	var selected_approach: Dictionary = {
		"approach_id": approach_id,
		"segment": first_segment,
		"segment_uid": first_segment.uid,
		"endpoint_is_start": endpoint_is_start,
		"physical_port": approach["physical_port"],
		"outward_tangent": approach["outward_tangent"],
		"physical_segment_length_m": float(entries[0]["length"]),
		"path_total_length_m": path.total_length,
		"selection_status": "selected",
		"selection_rule": "furthest_inside_physical_segment",
		"selected_reference": {
			"candidate_id": "candidate_approach_a",
			"pair_id": "pair_approach_a",
			"approach_id": approach_id,
			"candidate_kind": "intersection",
			"station_m": boundary_station_m - 2.0,
		},
		"reference_station_m": boundary_station_m - 2.0,
		"is_read_only": true,
	}
	var selection: Dictionary = {
		"valid": true,
		"status": "selected",
		"node_id": 700,
		"approach_results": [selected_approach],
		"tangent_extension_m": 8.0,
		"is_read_only": true,
	}
	var placement: Dictionary = Placer.place(selection, enumeration)
	var local_constraints: Dictionary = LocalValidator.validate(placement, {
		"maximum_junction_extent_m": 30.0,
		"minimum_remaining_road_length_m": 0.0,
	})
	return {
		"enumeration": enumeration,
		"placement": placement,
		"local_constraints": local_constraints,
		"approach": approach,
		"first_segment": first_segment,
		"second_segment": second_segment,
		"second_road_type": second_road_type,
	}


func _make_lane_descriptors(
		approach_id: String,
		path: VirtualRoadPath,
		first_road_type: RoadType) -> Array[Dictionary]:
	var entries: Array[Dictionary] = path.get_entries()
	var first_follows_native: bool = bool(entries[0].get("from_is_start", false))
	var first_layout: LaneLayout = first_road_type.layout()
	var path_layout: Array[String] = []
	for lane_index in range(first_road_type.lane_count()):
		var source_index: int = lane_index if first_follows_native else first_road_type.lane_count() - 1 - lane_index
		var source_direction: String = first_layout.lanes[source_index]
		path_layout.append(source_direction if first_follows_native else _flip(source_direction))
	var lanes: Array[Dictionary] = []
	for path_lane_index in range(path_layout.size()):
		var path_direction: String = path_layout[path_lane_index]
		var path_segments: Array[Dictionary] = []
		for entry in entries:
			var segment: RoadSegment = entry["segment"]
			var from_is_start: bool = bool(entry["from_is_start"])
			var segment_layout: LaneLayout = segment.road_type.layout()
			var source_index: int = path_lane_index if from_is_start else segment.road_type.lane_count() - 1 - path_lane_index
			var source_direction: String = segment_layout.lanes[source_index]
			var segment_path_direction: String = source_direction if from_is_start else _flip(source_direction)
			var native_offset: float = segment.road_type.lane_right_offset(source_index)
			path_segments.append({
				"segment": segment,
				"segment_uid": segment.uid,
				"curve": segment.curve,
				"segment_from_is_start": from_is_start,
				"source_lane_index": source_index,
				"source_lane_direction": source_direction,
				"path_lane_direction": segment_path_direction,
				"native_lateral_offset_m": native_offset,
				"native_lateral_offset_sign": 1.0 if from_is_start else -1.0,
				"path_lateral_offset_m": native_offset * (1.0 if from_is_start else -1.0),
				"path_start_distance_m": float(entry.get("start_distance", 0.0)),
				"path_end_distance_m": float(entry.get("end_distance", 0.0)),
				"segment_length_m": float(entry.get("length", 0.0)),
				"span_count": maxi(0, segment.curve.point_count - 1),
			})
		lanes.append({
			"lane_id": "%s:lane:%d" % [approach_id, path_lane_index],
			"approach_id": approach_id,
			"path_lane_index": path_lane_index,
			"path_lane_direction": path_direction,
			"movement_role": "outgoing" if path_direction == "F" else "incoming",
			"path_segments": path_segments,
		})
	return lanes


func _connect_segment(
		start_position: Vector3,
		end_position: Vector3,
		road_type: RoadType,
		start_out: Vector3,
		end_in: Vector3,
		start_node: RoadNode,
		end_node: RoadNode,
		endpoint_is_start: bool) -> RoadSegment:
	var curve := Curve3D.new()
	var delta: Vector3 = end_position - start_position
	curve.add_point(start_position)
	curve.add_point(end_position)
	curve.set_point_out(0, delta / 3.0 if start_out == Vector3.ZERO else start_out)
	curve.set_point_in(1, -delta / 3.0 if end_in == Vector3.ZERO else end_in)
	_curves.append(curve)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.start_node = start_node
	segment.end_node = end_node
	segment.road_type = road_type
	segment.curve = curve
	segment.uid = 5000 + _segments.size()
	_segments.append(segment)
	start_node.add_segment_end(segment, true)
	end_node.add_segment_end(segment, false)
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


func _flip(direction: String) -> String:
	return "B" if direction == "F" else "F"


func _find_approach(result: Dictionary, approach_id: String) -> Dictionary:
	for value in result.get("approach_results", []):
		if str(value.get("approach_id", "")) == approach_id:
			return value
	return {}


func _find_lane(lanes: Array, path_lane_index: int) -> Dictionary:
	for value in lanes:
		if int(value.get("path_lane_index", -1)) == path_lane_index:
			return value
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
