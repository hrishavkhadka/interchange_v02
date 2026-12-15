extends SceneTree

const Visualizer = preload("res://scripts/core/junction_boundary_debug_visualizer.gd")

var _failures: int = 0
var _visualizer


func _initialize() -> void:
	call_deferred("_run")


func _run() -> void:
	_visualizer = Visualizer.new()
	root.add_child(_visualizer)
	await process_frame
	_test_built_cross_section_creates_road_lane_and_tangent_diagnostics()
	_test_diagnostic_categories_can_be_toggled_independently()
	_test_missing_optional_numeric_diagnostics_are_null_not_nan()
	_test_render_mesh_uses_visible_ribbon_triangles()
	_test_diagnostic_surface_lift_and_world_bounds_cover_all_nodes()
	_test_grade_direction_is_reported_for_sloped_cross_sections()
	_test_selected_reference_and_setback_are_drawn()
	_test_invalid_reference_tangent_uses_safe_approach_fallback()
	_test_unknown_rejected_candidate_side_is_not_misdrawn_as_outgoing()
	_test_rejected_and_grade_separated_candidates_remain_visible()
	_test_rejected_approach_and_not_evaluated_port_are_marked()
	_test_stale_approach_snapshot_is_rejected()
	_test_invalid_mutable_snapshot_is_rejected_without_replacing_current_overlay()
	_test_visibility_toggle_and_clear()
	if is_instance_valid(_visualizer):
		_visualizer.queue_free()
	await process_frame
	if _failures == 0:
		print("[junction_boundary_debug_visualizer] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_boundary_debug_visualizer] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_built_cross_section_creates_road_lane_and_tangent_diagnostics() -> void:
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()], [], [], [])
	var summary: Dictionary = _visualizer.get_debug_summary()
	_expect(bool(result.get("valid", false)), "valid Step 7C cross-section snapshot is accepted")
	_expect(int(summary.get("built_cross_section_count", 0)) == 1, "one built approach cross-section is drawn")
	_expect(int(summary.get("lane_edge_marker_count", 0)) == 3, "all unique road/lane edge positions are drawn")
	_expect(int(summary.get("lane_center_marker_count", 0)) == 2, "both lane centres are drawn")
	_expect(int(summary.get("tangent_arrow_count", 0)) == 1, "local path tangent arrow is drawn")
	_expect(int(summary.get("cross_section_orientation_count", 0)) == 1, "horizontal cross-section orientation arrow is drawn")
	_expect(int(summary.get("line_segment_count", 0)) > 10, "diagnostic overlay builds a non-empty line mesh")


func _test_render_mesh_uses_visible_ribbon_triangles() -> void:
	_visualizer.set_diagnostic_results([_make_cross_section_result()])
	var summary: Dictionary = _visualizer.get_debug_summary()
	var expected_vertices: int = int(summary.get("line_segment_count", 0)) * 6
	_expect(int(summary.get("render_mesh_surface_count", 0)) == 1, "overlay creates one triangle surface for robust 3D line ribbons")
	_expect(int(summary.get("render_mesh_vertex_count", 0)) == expected_vertices, "each diagnostic segment expands into six visible ribbon vertices")
	_expect(float(summary.get("line_render_width_m", 0.0)) > 0.0, "diagnostic ribbon width is non-zero")


func _test_diagnostic_surface_lift_and_world_bounds_cover_all_nodes() -> void:
	var first_cross: Dictionary = _make_cross_section_result()
	var second_cross: Dictionary = _make_cross_section_result()
	second_cross["node_id"] = 9702
	var second_approach: Dictionary = second_cross["approach_results"][0]
	second_approach["centerline_position"] = Vector3(500.0, 12.0, -300.0)
	second_approach["road_left_edge_position"] = Vector3(500.0, 12.0, -296.8)
	second_approach["road_right_edge_position"] = Vector3(500.0, 12.0, -303.2)
	second_approach["lateral_edges"] = [
		{"position": Vector3(500.0, 12.0, -296.8), "offset_m": -3.2, "edge_role": "road_outer_edge", "adjacent_lane_ids": []},
		{"position": Vector3(500.0, 12.0, -300.0), "offset_m": 0.0, "edge_role": "lane_boundary", "adjacent_lane_ids": ["lane_0", "lane_1"]},
		{"position": Vector3(500.0, 12.0, -303.2), "offset_m": 3.2, "edge_role": "road_outer_edge", "adjacent_lane_ids": []},
	]
	var lane_records: Array = second_approach["lane_records"]
	for lane_index in range(lane_records.size()):
		var lane: Dictionary = lane_records[lane_index]
		lane["center_position"] = Vector3(500.0, 12.0, -301.6 if lane_index == 0 else -298.4)
		lane_records[lane_index] = lane
	second_approach["lane_records"] = lane_records
	second_cross["approach_results"][0] = second_approach
	var result: Dictionary = _visualizer.set_diagnostic_results([first_cross, second_cross])
	var bounds: AABB = _visualizer.get_debug_bounds()
	var summary: Dictionary = _visualizer.get_debug_summary()
	_expect(bool(result.get("valid", false)), "multi-node diagnostic snapshots are accepted")
	_expect(bounds.position.x <= -0.99 and bounds.position.x + bounds.size.x > 500.0, "diagnostic world bounds include distant junctions in both map directions")
	_expect(bounds.position.z < -300.0 and bounds.position.z + bounds.size.z > 1.0, "diagnostic world bounds include the full network depth")
	_expect(bounds.position.y < 0.0 and bounds.position.y + bounds.size.y > 12.0, "diagnostic world bounds include ground and elevated junctions")
	_expect(is_equal_approx(float(summary.get("diagnostic_surface_lift_m", 0.0)), 0.18), "diagnostic strokes have an explicit 18 cm render-only lift")


func _test_missing_optional_numeric_diagnostics_are_null_not_nan() -> void:
	var cross_section: Dictionary = _make_cross_section_result()
	var cross_approach: Dictionary = cross_section["approach_results"][0]
	cross_approach.erase("boundary_station_m")
	cross_approach.erase("grade_angle_deg")
	cross_section["approach_results"][0] = cross_approach
	var selection: Dictionary = _make_selection_result()
	var selected: Dictionary = selection["approach_results"][0]["selected_reference"]
	selected.erase("signed_lateral_residual_m")
	selection["approach_results"][0]["selected_reference"] = selected
	selection["approach_results"][0]["candidates"] = [selected]
	var placement: Dictionary = _make_placement_result()
	var placed_approach: Dictionary = placement["approach_results"][0]
	placed_approach.erase("setback_distance_m")
	placed_approach.erase("remaining_path_length_m")
	placement["approach_results"][0] = placed_approach
	var result: Dictionary = _visualizer.set_diagnostic_results([cross_section], [selection], [placement], [])
	var summary: Dictionary = _visualizer.get_debug_summary()
	var station_records: Array = summary.get("station_diagnostics", [])
	var cross_records: Array = summary.get("cross_section_diagnostics", [])
	_expect(bool(result.get("valid", false)), "missing optional numeric values do not invalidate the snapshot")
	_expect(station_records.size() == 1 and station_records[0].get("signed_lateral_residual_m", "missing") == null, "missing lateral residual is reported as unavailable rather than NaN")
	_expect(station_records.size() == 1 and station_records[0].get("setback_distance_m", "missing") == null, "missing setback distance is reported as unavailable rather than NaN")
	_expect(station_records.size() == 1 and station_records[0].get("remaining_path_length_m", "missing") == null, "missing remaining path length is reported as unavailable rather than NaN")
	_expect(cross_records.size() == 1 and is_equal_approx(float(cross_records[0].get("boundary_station_m", NAN)), 5.0), "cross-section boundary station falls back to the paired placement record")
	_expect(cross_records.size() == 1 and cross_records[0].get("grade_angle_deg", "missing") == null, "missing grade angle is reported as unavailable rather than NaN")


func _test_diagnostic_categories_can_be_toggled_independently() -> void:
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()], [_make_selection_result()], [_make_placement_result()], [_make_consolidated_result()])
	var full_summary: Dictionary = _visualizer.get_debug_summary()
	var full_rendered: int = int(full_summary.get("rendered_line_segment_count", 0))
	var raw_count: int = int(full_summary.get("line_segment_count", 0))
	_expect(bool(result.get("valid", false)) and full_rendered == raw_count, "all diagnostic categories are visible by default")
	_expect(_visualizer.set_category_enabled("candidates", false), "known diagnostic category can be hidden")
	var hidden_summary: Dictionary = _visualizer.get_debug_summary()
	var hidden_rendered: int = int(hidden_summary.get("rendered_line_segment_count", -1))
	_expect(hidden_rendered < full_rendered, "hiding candidate diagnostics reduces visible strokes")
	_expect(int(hidden_summary.get("line_segment_count", 0)) == raw_count, "category visibility does not delete the source diagnostic records")
	_expect(int(hidden_summary.get("render_mesh_vertex_count", 0)) == hidden_rendered * 6, "mesh vertex diagnostics reflect only visible strokes")
	_expect(_visualizer.set_category_enabled("candidates", true), "hidden diagnostic category can be restored")
	_expect(int(_visualizer.get_debug_summary().get("rendered_line_segment_count", 0)) == full_rendered, "restoring a category restores the complete overlay")
	_expect(not _visualizer.set_category_enabled("unknown_category", false), "unknown category names are rejected")


func _test_grade_direction_is_reported_for_sloped_cross_sections() -> void:
	var cross_section := _make_cross_section_result()
	var approach: Dictionary = cross_section["approach_results"][0]
	approach["path_tangent"] = Vector3(1.0, -0.05, 0.0).normalized()
	approach["grade_percent"] = -5.0
	approach["grade_angle_deg"] = -2.86
	cross_section["approach_results"][0] = approach
	var result: Dictionary = _visualizer.set_diagnostic_results([cross_section])
	var diagnostics: Array = _visualizer.get_debug_summary().get("cross_section_diagnostics", [])
	_expect(bool(result.get("valid", false)), "sloped cross-section snapshot is accepted")
	_expect(diagnostics.size() == 1 and str(diagnostics[0].get("grade_direction", "")) == "downhill", "negative grade is reported as downhill")
	_expect(int(_visualizer.get_debug_summary().get("grade_indicator_count", 0)) == 1, "sloped approach receives a grade direction indicator")


func _test_selected_reference_and_setback_are_drawn() -> void:
	var selection: Dictionary = _make_selection_result()
	var placement: Dictionary = _make_placement_result()
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()], [selection], [placement], [])
	var summary: Dictionary = _visualizer.get_debug_summary()
	var station_diagnostics: Array = summary.get("station_diagnostics", [])
	_expect(bool(result.get("valid", false)), "selection and placement snapshots are accepted")
	_expect(int(summary.get("selected_reference_count", 0)) == 1, "selected candidate side is highlighted")
	_expect(int(summary.get("physical_port_marker_count", 0)) == 1, "physical approach port is marked")
	_expect(int(summary.get("setback_vector_count", 0)) == 1, "reference-to-boundary setback chord is drawn")
	_expect(station_diagnostics.size() == 1 and is_equal_approx(float(station_diagnostics[0].get("reference_station_m", NAN)), 3.0), "reference station is retained in diagnostic summary")
	_expect(station_diagnostics.size() == 1 and is_equal_approx(float(station_diagnostics[0].get("boundary_station_m", NAN)), 5.0), "final boundary station is retained in diagnostic summary")
	_expect(station_diagnostics.size() == 1 and is_equal_approx(float(station_diagnostics[0].get("setback_distance_m", NAN)), 2.0), "setback distance is retained in diagnostic summary")
	_expect(station_diagnostics.size() == 1 and str(station_diagnostics[0].get("setback_visualization", "")) == "straight_chord_from_reference_projection_to_boundary", "summary labels the setback drawing as a chord rather than an exact curved path")


func _test_invalid_reference_tangent_uses_safe_approach_fallback() -> void:
	var selection: Dictionary = _make_selection_result()
	var selected: Dictionary = selection["approach_results"][0]["selected_reference"]
	selected["path_tangent"] = "invalid_tangent_value"
	selection["approach_results"][0]["selected_reference"] = selected
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()], [selection], [_make_placement_result()], [])
	var summary: Dictionary = _visualizer.get_debug_summary()
	_expect(bool(result.get("valid", false)), "invalid optional reference tangent does not invalidate diagnostic snapshot")
	_expect(int(summary.get("setback_vector_count", 0)) == 1, "invalid reference tangent safely falls back to the approach tangent")


func _test_unknown_rejected_candidate_side_is_not_misdrawn_as_outgoing() -> void:
	var selection: Dictionary = _make_selection_result()
	selection["approach_results"] = [
		{
			"approach_id": "demo:west",
			"selection_status": "no_candidate",
			"candidates": [],
			"selected_reference": {},
			"is_read_only": true,
		},
	]
	selection["rejected_candidate_sides"] = [
		{"candidate_id": "candidate:rejected", "side": "unknown", "reasons": ["bad_side"]},
	]
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()], [selection], [], [])
	var summary: Dictionary = _visualizer.get_debug_summary()
	_expect(bool(result.get("valid", false)), "unknown rejection side remains diagnostic data")
	_expect(int(summary.get("rejected_candidate_side_count", 0)) == 1, "unknown rejected side is retained in diagnostics")
	_expect(int(summary.get("marker_count", 0)) == 1, "unknown rejected side does not create an incoming or outgoing marker")


func _test_rejected_and_grade_separated_candidates_remain_visible() -> void:
	var consolidated: Dictionary = _make_consolidated_result()
	var selection: Dictionary = _make_selection_result()
	selection["rejected_candidate_sides"] = [
		{"candidate_id": "candidate:rejected", "side": "incoming", "reasons": ["projection_failed"]},
	]
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()], [selection], [], [consolidated])
	var summary: Dictionary = _visualizer.get_debug_summary()
	_expect(bool(result.get("valid", false)), "consolidation diagnostics are accepted")
	_expect(int(summary.get("rejected_candidate_count", 0)) == 1, "rejected candidate and both source points are drawn")
	_expect(int(summary.get("rejected_candidate_side_count", 0)) == 1, "candidate-side projection rejection is retained separately")
	_expect(int(summary.get("grade_separated_candidate_count", 0)) == 1, "grade-separated candidate pair remains visible")


func _test_rejected_approach_and_not_evaluated_port_are_marked() -> void:
	var cross_section := _make_cross_section_result()
	cross_section["approach_results"] = [
		{
			"approach_id": "demo:rejected",
			"cross_section_status": "rejected",
			"reason": "local_constraint_failed",
			"is_read_only": true,
		},
		{
			"approach_id": "demo:not-evaluated",
			"cross_section_status": "not_evaluated",
			"reason": "no_reference",
			"is_read_only": true,
		},
	]
	var selection := _make_selection_result()
	selection["approach_results"] = [
		{
			"approach_id": "demo:rejected",
			"physical_port": Vector3(6.0, 0.0, 0.0),
			"selection_status": "selected",
			"candidates": [],
			"selected_reference": {},
			"is_read_only": true,
		},
		{
			"approach_id": "demo:not-evaluated",
			"physical_port": Vector3(-6.0, 0.0, 0.0),
			"selection_status": "no_elevation_compatible_candidate",
			"candidates": [],
			"selected_reference": {},
			"is_read_only": true,
		},
	]
	var result: Dictionary = _visualizer.set_diagnostic_results([cross_section], [selection], [], [])
	var summary: Dictionary = _visualizer.get_debug_summary()
	_expect(bool(result.get("valid", false)), "rejected and not-evaluated records are accepted")
	_expect(int(summary.get("rejected_approach_marker_count", 0)) == 1, "rejected approach port is marked red")
	_expect(int(summary.get("not_evaluated_approach_marker_count", 0)) == 1, "not-evaluated approach port is marked amber")


func _test_stale_approach_snapshot_is_rejected() -> void:
	var selection: Dictionary = _make_selection_result()
	selection["approach_results"] = [
		{
			"approach_id": "stale:approach",
			"physical_port": Vector3.ZERO,
			"selection_status": "selected",
			"candidates": [],
			"selected_reference": {},
			"is_read_only": true,
		},
	]
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()], [selection], [], [])
	_expect(not bool(result.get("valid", true)), "selection snapshot with an unknown approach identity is rejected")
	_expect(str(result.get("reason", "")).contains("unknown_or_duplicated_approach_id"), "stale approach rejection has a specific diagnostic")


func _test_invalid_mutable_snapshot_is_rejected_without_replacing_current_overlay() -> void:
	var before: Dictionary = _visualizer.get_debug_summary()
	var mutable_result := _make_cross_section_result()
	mutable_result["is_read_only"] = false
	var result: Dictionary = _visualizer.set_diagnostic_results([mutable_result])
	var after: Dictionary = _visualizer.get_debug_summary()
	_expect(not bool(result.get("valid", true)), "mutable cross-section snapshot is rejected")
	_expect(int(after.get("line_segment_count", 0)) == int(before.get("line_segment_count", 0)), "invalid update leaves the existing overlay intact")


func _test_visibility_toggle_and_clear() -> void:
	_visualizer.set_overlay_enabled(true)
	_expect(_visualizer.visible, "overlay can be shown when diagnostic data exists")
	_visualizer.set_overlay_enabled(false)
	_expect(not _visualizer.visible, "overlay can be hidden independently of its data")
	_visualizer.clear_diagnostic_results()
	_expect(not _visualizer.has_diagnostic_data(), "clear removes the diagnostic snapshot")
	_expect(int(_visualizer.get_debug_summary().get("line_segment_count", -1)) == 0, "clear removes rendered lines")


func _make_cross_section_result() -> Dictionary:
	var lane_a := {
		"lane_id": "demo:lane:0",
		"center_position": Vector3(0.0, 0.0, -1.6),
		"left_edge_position": Vector3(0.0, 0.0, -3.2),
		"right_edge_position": Vector3(0.0, 0.0, 0.0),
	}
	var lane_b := {
		"lane_id": "demo:lane:1",
		"center_position": Vector3(0.0, 0.0, 1.6),
		"left_edge_position": Vector3(0.0, 0.0, 0.0),
		"right_edge_position": Vector3(0.0, 0.0, 3.2),
	}
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"status": "built",
		"approach_results": [
			{
				"approach_id": "demo:west",
				"cross_section_status": "built",
				"centerline_position": Vector3.ZERO,
				"path_tangent": Vector3.RIGHT,
				"right_vector": Vector3.BACK,
				"up_vector": Vector3.UP,
				"road_left_edge_position": Vector3(0.0, 0.0, -3.2),
				"road_right_edge_position": Vector3(0.0, 0.0, 3.2),
				"grade_percent": 0.0,
				"lane_records": [lane_a, lane_b],
				"lateral_edges": [
					{"position": Vector3(0.0, 0.0, -3.2), "edge_role": "road_outer_edge"},
					{"position": Vector3.ZERO, "edge_role": "lane_boundary"},
					{"position": Vector3(0.0, 0.0, 3.2), "edge_role": "road_outer_edge"},
				],
				"is_read_only": true,
			},
		],
	}


func _make_selection_result() -> Dictionary:
	var selected := {
		"candidate_id": "candidate:selected",
		"candidate_side": "incoming",
		"candidate_position": Vector3(-2.0, 0.0, -1.5),
		"projected_centerline_position": Vector3(-2.0, 0.0, 0.0),
		"station_m": 3.0,
		"candidate_kind": "intersection",
	}
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"approach_results": [
			{
				"approach_id": "demo:west",
				"physical_port": Vector3(-5.0, 0.0, 0.0),
				"outward_tangent": Vector3.RIGHT,
				"selection_status": "selected",
				"candidates": [selected],
				"selected_reference": selected,
				"is_read_only": true,
			},
		],
	}


func _make_placement_result() -> Dictionary:
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"approach_results": [
			{
				"approach_id": "demo:west",
				"placement_status": "placed",
				"setback_distance_m": 2.0,
				"boundary_position": Vector3(0.0, 0.0, 0.0),
				"boundary_station_m": 5.0,
				"is_read_only": true,
			},
		],
	}


func _make_consolidated_result() -> Dictionary:
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"rejected_candidates": [
			{
				"candidate_id": "candidate:rejected",
				"reasons": ["sample_rejection_reason"],
				"candidate": {
					"position_incoming": Vector3(2.0, 0.0, -4.0),
					"position_outgoing": Vector3(2.2, 0.0, -4.1),
				},
			},
		],
		"grade_separated_candidates": [
			{
				"position_incoming": Vector3(2.0, 4.0, 4.0),
				"position_outgoing": Vector3(2.0, 0.0, 4.0),
			},
		],
	}


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] ", description)
	else:
		_failures += 1
		push_error("[FAIL] " + description)
