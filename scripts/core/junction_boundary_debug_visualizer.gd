class_name JunctionBoundaryDebugVisualizer
extends Node3D

## Read-only diagnostic rendering for Step 7A-7C results.
## This node only draws supplied snapshots; it never runs geometry solvers or
## changes the road graph, source curves, junction meshes, or lane connectors.

const MARKER_SIZE_M: float = 0.22
const LINE_RENDER_WIDTH_M: float = 0.045
const MARKER_LIFT_M: float = 0.035
const DIAGNOSTIC_SURFACE_LIFT_M: float = 0.18
const LANE_EDGE_TICK_HEIGHT_M: float = 0.7
const LANE_CENTER_TICK_HALF_WIDTH_M: float = 0.28
const TANGENT_ARROW_LENGTH_M: float = 3.0
const ARROW_HEAD_LENGTH_M: float = 0.65
const ARROW_HEAD_HALF_WIDTH_M: float = 0.28

const COLOR_ROAD_CROSS_SECTION := Color(0.05, 0.95, 1.0, 1.0)
const COLOR_LANE_EDGE := Color(1.0, 0.78, 0.08, 1.0)
const COLOR_LANE_CENTER := Color(0.2, 0.95, 0.45, 1.0)
const COLOR_TANGENT := Color(0.2, 0.55, 1.0, 1.0)
const COLOR_SELECTED_REFERENCE := Color(0.1, 1.0, 0.25, 1.0)
const COLOR_OTHER_CANDIDATE := Color(0.72, 0.78, 0.86, 0.9)
const COLOR_PROJECTION := Color(0.25, 0.85, 1.0, 1.0)
const COLOR_SETBACK := Color(1.0, 0.48, 0.08, 1.0)
const COLOR_REJECTED := Color(1.0, 0.12, 0.12, 1.0)
const COLOR_NOT_EVALUATED := Color(1.0, 0.72, 0.12, 1.0)
const COLOR_GRADE_SEPARATED := Color(0.95, 0.2, 1.0, 1.0)
const COLOR_PHYSICAL_PORT := Color(1.0, 1.0, 1.0, 1.0)

const DIAGNOSTIC_CATEGORIES: Array[String] = [
	"cross_section", "lanes", "orientation", "candidates", "setback", "status"
]

var _line_mesh_instance: MeshInstance3D
var _line_material: StandardMaterial3D
var _line_segments: Array[Dictionary] = []
var _summary: Dictionary = {}
var _has_diagnostic_data: bool = false
var _last_camera_global_transform: Transform3D = Transform3D.IDENTITY
var _has_last_camera_global_transform: bool = false
var _category_visibility: Dictionary = {
	"cross_section": true,
	"lanes": true,
	"orientation": true,
	"candidates": true,
	"setback": true,
	"status": true,
}


func _ready() -> void:
	visible = false
	_line_material = StandardMaterial3D.new()
	_line_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_line_material.vertex_color_use_as_albedo = true
	_line_material.albedo_color = Color.WHITE
	_line_material.cull_mode = BaseMaterial3D.CULL_DISABLED
	# Keep normal depth testing, but draw the lifted diagnostic surface after
	# ordinary road/junction materials at the same depth range.
	_line_material.render_priority = 10
	_line_mesh_instance = MeshInstance3D.new()
	_line_mesh_instance.name = "BoundaryDiagnosticLines"
	_line_mesh_instance.material_override = _line_material
	_line_mesh_instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(_line_mesh_instance)
	_reset_summary()


func _process(_delta: float) -> void:
	if not visible or not _has_diagnostic_data or not is_inside_tree():
		return
	var camera: Camera3D = get_viewport().get_camera_3d()
	if camera == null:
		return
	var current_transform: Transform3D = camera.global_transform
	if not _camera_transform_matches(current_transform, _last_camera_global_transform):
		_rebuild_line_mesh()


static func _camera_transform_matches(a: Transform3D, b: Transform3D) -> bool:
	if a.origin.distance_squared_to(b.origin) > 0.0001:
		return false
	return a.basis.x.dot(b.basis.x) > 0.99999 \
			and a.basis.y.dot(b.basis.y) > 0.99999 \
			and a.basis.z.dot(b.basis.z) > 0.99999


## Stores one or more matching per-node Step 7C results plus their upstream
## selection, placement, and consolidation snapshots. Arrays may be empty when
## that diagnostic layer is intentionally unavailable. All supplied snapshots
## must be read-only and their approach IDs must match the cross-section result.
func set_diagnostic_results(
		cross_section_results: Array,
		selection_results: Array = [],
		placement_results: Array = [],
		consolidated_results: Array = []) -> Dictionary:
	var validation: Dictionary = _validate_result_collections(
		cross_section_results, selection_results, placement_results, consolidated_results)
	if not bool(validation.get("valid", false)):
		return {
			"valid": false,
			"reason": str(validation.get("reason", "diagnostic_result_input_is_invalid")),
			"is_read_only": true,
		}

	_line_segments.clear()
	_reset_summary()
	var selection_by_node: Dictionary = validation["selection_by_node"]
	var placement_by_node: Dictionary = validation["placement_by_node"]
	var consolidated_by_node: Dictionary = validation["consolidated_by_node"]

	for cross_section_value in cross_section_results:
		var cross_section_result: Dictionary = cross_section_value
		var node_id: int = int(cross_section_result.get("node_id", -1))
		var selection_result: Dictionary = selection_by_node.get(node_id, {})
		var placement_result: Dictionary = placement_by_node.get(node_id, {})
		var consolidated_result: Dictionary = consolidated_by_node.get(node_id, {})
		_draw_selection_result(selection_result, placement_result, consolidated_result)
		_draw_consolidated_diagnostics(consolidated_result)
		_draw_cross_section_result(cross_section_result, selection_result, placement_result)

	_rebuild_line_mesh()
	_has_diagnostic_data = true
	_summary["line_segment_count"] = _line_segments.size()
	_summary["node_count"] = cross_section_results.size()
	_summary["is_read_only"] = true
	return {
		"valid": true,
		"status": "rendered" if not _line_segments.is_empty() else "no_drawable_diagnostics",
		"summary": get_debug_summary(),
		"is_read_only": true,
	}


func clear_diagnostic_results() -> void:
	_line_segments.clear()
	_reset_summary()
	_has_diagnostic_data = false
	_has_last_camera_global_transform = false
	_rebuild_line_mesh()


func set_overlay_enabled(enabled: bool) -> void:
	visible = enabled and _has_diagnostic_data


func has_diagnostic_data() -> bool:
	return _has_diagnostic_data


func set_category_enabled(category: String, enabled: bool) -> bool:
	if not DIAGNOSTIC_CATEGORIES.has(category):
		return false
	_category_visibility[category] = enabled
	_rebuild_line_mesh()
	return true


func get_category_visibility() -> Dictionary:
	return _category_visibility.duplicate(true)


func refresh_view_facing_ribbons() -> void:
	if _has_diagnostic_data:
		_rebuild_line_mesh()


func get_debug_summary() -> Dictionary:
	return _summary.duplicate(true)


## Returns a world-space AABB around all stored diagnostic strokes, including
## currently hidden categories. The source snapshots are never modified.
func get_debug_bounds() -> AABB:
	if _line_segments.is_empty():
		return AABB()
	var first: Dictionary = _line_segments[0]
	var bounds := AABB(Vector3(first["start"]), Vector3.ZERO)
	for segment_value in _line_segments:
		if not (segment_value is Dictionary):
			continue
		var segment: Dictionary = segment_value
		bounds = bounds.expand(Vector3(segment["start"]))
		bounds = bounds.expand(Vector3(segment["end"]))
	return bounds.grow(1.0)


func _validate_result_collections(
		cross_section_results: Array,
		selection_results: Array,
		placement_results: Array,
		consolidated_results: Array) -> Dictionary:
	if cross_section_results.is_empty():
		return {"valid": false, "reason": "at_least_one_cross_section_result_is_required"}
	var cross_nodes: Dictionary = {}
	var cross_approach_ids_by_node: Dictionary = {}
	for value in cross_section_results:
		if not (value is Dictionary):
			return {"valid": false, "reason": "cross_section_collection_contains_non_dictionary"}
		var cross_section_result: Dictionary = value
		var node_id: int = int(cross_section_result.get("node_id", -1))
		if node_id < 0 or cross_nodes.has(node_id) \
				or not bool(cross_section_result.get("valid", false)) \
				or not bool(cross_section_result.get("is_read_only", false)):
			return {"valid": false, "reason": "cross_section_result_is_invalid_mutable_or_duplicated"}
		var approaches_value: Variant = cross_section_result.get("approach_results", null)
		if typeof(approaches_value) != TYPE_ARRAY:
			return {"valid": false, "reason": "cross_section_result_has_no_approach_array"}
		cross_nodes[node_id] = true
		var approach_ids: Dictionary = {}
		for approach_value in approaches_value:
			if not (approach_value is Dictionary):
				return {"valid": false, "reason": "cross_section_approach_is_not_a_dictionary"}
			var approach: Dictionary = approach_value
			var approach_id: String = str(approach.get("approach_id", ""))
			if approach_id.is_empty() or approach_ids.has(approach_id):
				return {"valid": false, "reason": "cross_section_approach_id_is_empty_or_duplicated"}
			approach_ids[approach_id] = true
			if not bool(approach.get("is_read_only", false)):
				return {"valid": false, "reason": "cross_section_approach_is_not_read_only"}
			var cross_section_status: String = str(approach.get("cross_section_status", ""))
			if cross_section_status not in ["built", "rejected", "not_evaluated"]:
				return {"valid": false, "reason": "cross_section_approach_has_an_unknown_status"}
			if cross_section_status == "built":
				if not _valid_built_cross_section(approach):
					return {"valid": false, "reason": "built_cross_section_has_invalid_render_geometry"}
		cross_approach_ids_by_node[node_id] = approach_ids

	var collection_maps: Array[Dictionary] = []
	var collection_values: Array = [selection_results, placement_results, consolidated_results]
	var collection_labels: Array[String] = ["selection", "placement", "consolidated"]
	for collection_index in range(collection_values.size()):
		var source_collection: Array = collection_values[collection_index]
		var indexed: Dictionary = {}
		for value in source_collection:
			if not (value is Dictionary):
				return {"valid": false, "reason": "%s_collection_contains_non_dictionary" % collection_labels[collection_index]}
			var layer_result: Dictionary = value
			var node_id: int = int(layer_result.get("node_id", -1))
			if node_id < 0 or indexed.has(node_id) \
					or not bool(layer_result.get("valid", false)) \
					or not bool(layer_result.get("is_read_only", false)):
				return {"valid": false, "reason": "%s_result_is_invalid_mutable_or_duplicated" % collection_labels[collection_index]}
			if not cross_nodes.has(node_id):
				return {"valid": false, "reason": "%s_result_references_an_unknown_node" % collection_labels[collection_index]}
			var nested_key: String = "approach_results" if collection_index < 2 else "grade_separated_candidates"
			if collection_index < 2:
				var nested_value: Variant = layer_result.get(nested_key, [])
				if typeof(nested_value) != TYPE_ARRAY:
					return {"valid": false, "reason": "%s_result_has_invalid_approach_array" % collection_labels[collection_index]}
				if collection_index == 0 and typeof(layer_result.get("rejected_candidate_sides", [])) != TYPE_ARRAY:
					return {"valid": false, "reason": "selection_result_has_invalid_rejected_candidate_sides_array"}
				var nested_ids: Dictionary = {}
				for nested_record in nested_value:
					if not (nested_record is Dictionary):
						return {"valid": false, "reason": "%s_result_contains_non_dictionary_approach" % collection_labels[collection_index]}
					var nested_approach: Dictionary = nested_record
					var approach_id: String = str(nested_approach.get("approach_id", ""))
					if approach_id.is_empty() or nested_ids.has(approach_id) \
							or not cross_approach_ids_by_node[node_id].has(approach_id):
						return {"valid": false, "reason": "%s_result_has_an_unknown_or_duplicated_approach_id" % collection_labels[collection_index]}
					if not bool(nested_approach.get("is_read_only", false)):
						return {"valid": false, "reason": "%s_approach_record_is_not_read_only" % collection_labels[collection_index]}
					nested_ids[approach_id] = true
			else:
				for candidate_key in ["candidates", "rejected_candidates", "grade_separated_candidates"]:
					if typeof(layer_result.get(candidate_key, [])) != TYPE_ARRAY:
						return {"valid": false, "reason": "consolidated_result_has_invalid_%s_array" % candidate_key}
			indexed[node_id] = layer_result
		collection_maps.append(indexed)
	return {
		"valid": true,
		"selection_by_node": collection_maps[0],
		"placement_by_node": collection_maps[1],
		"consolidated_by_node": collection_maps[2],
	}


func _valid_built_cross_section(approach: Dictionary) -> bool:
	for key in ["centerline_position", "path_tangent", "right_vector", "up_vector", \
			"road_left_edge_position", "road_right_edge_position"]:
		if typeof(approach.get(key, null)) != TYPE_VECTOR3 \
				or not _is_finite_vector3(Vector3(approach[key])):
			return false
	if Vector3(approach["road_left_edge_position"]).distance_to( \
			Vector3(approach["road_right_edge_position"])) <= 0.001:
		return false
	var lanes_value: Variant = approach.get("lane_records", null)
	var edges_value: Variant = approach.get("lateral_edges", null)
	if typeof(lanes_value) != TYPE_ARRAY or typeof(edges_value) != TYPE_ARRAY \
			or lanes_value.is_empty() or edges_value.size() < 2:
		return false
	if Vector3(approach["path_tangent"]).length_squared() <= 0.000001 \
			or Vector3(approach["right_vector"]).length_squared() <= 0.000001 \
			or Vector3(approach["up_vector"]).length_squared() <= 0.000001:
		return false
	for lane_value in lanes_value:
		if not (lane_value is Dictionary):
			return false
		var lane: Dictionary = lane_value
		for key in ["center_position", "left_edge_position", "right_edge_position"]:
			if typeof(lane.get(key, null)) != TYPE_VECTOR3 \
					or not _is_finite_vector3(Vector3(lane[key])):
				return false
	for edge_value in edges_value:
		if not (edge_value is Dictionary) \
				or typeof(edge_value.get("position", null)) != TYPE_VECTOR3 \
				or not _is_finite_vector3(Vector3(edge_value["position"])):
			return false
	return true


func _draw_selection_result(
		selection_result: Dictionary,
		placement_result: Dictionary,
		consolidated_result: Dictionary) -> void:
	if selection_result.is_empty():
		return
	var candidate_sources_by_id: Dictionary = {}
	for candidate_value in consolidated_result.get("candidates", []):
		if candidate_value is Dictionary:
			var candidate_source: Dictionary = candidate_value
			candidate_sources_by_id[str(candidate_source.get("candidate_id", ""))] = candidate_source
	for rejected_value in consolidated_result.get("rejected_candidates", []):
		if not (rejected_value is Dictionary):
			continue
		var rejected_candidate: Dictionary = rejected_value
		var source_value: Variant = rejected_candidate.get("candidate", null)
		if source_value is Dictionary:
			candidate_sources_by_id[str(rejected_candidate.get("candidate_id", ""))] = source_value
	_draw_rejected_candidate_sides(selection_result, candidate_sources_by_id)

	var placement_by_id: Dictionary = {}
	for placement_value in placement_result.get("approach_results", []):
		if placement_value is Dictionary:
			placement_by_id[str(placement_value.get("approach_id", ""))] = placement_value

	for approach_value in selection_result.get("approach_results", []):
		if not (approach_value is Dictionary):
			continue
		var approach: Dictionary = approach_value
		var approach_id: String = str(approach.get("approach_id", ""))
		var physical_port_value: Variant = approach.get("physical_port", null)
		var physical_port_valid: bool = typeof(physical_port_value) == TYPE_VECTOR3 \
				and _is_finite_vector3(Vector3(physical_port_value))
		if physical_port_valid:
			_add_cross_marker(Vector3(physical_port_value), 0.16, COLOR_PHYSICAL_PORT, "status")
			_summary["physical_port_marker_count"] += 1

		var selected_reference_value: Variant = approach.get("selected_reference", {})
		var selected_reference: Dictionary = selected_reference_value if selected_reference_value is Dictionary else {}
		var selected_candidate_id: String = str(selected_reference.get("candidate_id", ""))
		var selected_candidate_side: String = str(selected_reference.get("candidate_side", ""))
		var selected_station_diagnostic: Dictionary = {}
		var candidate_records: Variant = approach.get("candidates", [])
		if candidate_records is Array:
			for candidate_value in candidate_records:
				if not (candidate_value is Dictionary):
					continue
				var candidate: Dictionary = candidate_value
				var candidate_position_value: Variant = candidate.get("candidate_position", null)
				var projection_position_value: Variant = candidate.get("projected_centerline_position", null)
				if typeof(candidate_position_value) != TYPE_VECTOR3 \
						or typeof(projection_position_value) != TYPE_VECTOR3:
					continue
				var candidate_position: Vector3 = candidate_position_value
				var projection_position: Vector3 = projection_position_value
				if not _is_finite_vector3(candidate_position) or not _is_finite_vector3(projection_position):
					continue
				var is_selected: bool = str(candidate.get("candidate_id", "")) == selected_candidate_id \
						and str(candidate.get("candidate_side", "")) == selected_candidate_side \
						and not selected_candidate_id.is_empty()
				var candidate_color: Color = COLOR_SELECTED_REFERENCE if is_selected else COLOR_OTHER_CANDIDATE
				_add_cross_marker(candidate_position, 0.19 if is_selected else 0.12, candidate_color, "candidates")
				_add_cross_marker(projection_position, 0.13, COLOR_PROJECTION, "candidates")
				_add_line(candidate_position, projection_position, candidate_color, "candidates")
				_summary["candidate_side_marker_count"] += 1
				if is_selected:
					_summary["selected_reference_count"] += 1
					selected_station_diagnostic = {
						"node_id": int(selection_result.get("node_id", -1)),
						"approach_id": approach_id,
						"candidate_id": selected_candidate_id,
						"candidate_side": selected_candidate_side,
						"candidate_kind": str(candidate.get("candidate_kind", "")),
						"reference_station_m": _diagnostic_number_or_null(candidate.get("station_m", null)),
						"signed_lateral_residual_m": _diagnostic_number_or_null(candidate.get("signed_lateral_residual_m", null)),
						"candidate_position": candidate_position,
						"projected_centerline_position": projection_position,
					}
					if physical_port_valid:
						_add_line(Vector3(physical_port_value), projection_position, COLOR_SELECTED_REFERENCE, "candidates")
						_add_station_tick(Vector3(physical_port_value), projection_position, COLOR_SELECTED_REFERENCE, "candidates")

		var placement: Dictionary = placement_by_id.get(approach_id, {})
		var placement_status: String = str(placement.get("placement_status", ""))
		if placement_status == "placed":
			var boundary_position_value: Variant = placement.get("boundary_position", null)
			if typeof(boundary_position_value) == TYPE_VECTOR3 \
					and _is_finite_vector3(Vector3(boundary_position_value)):
				var boundary_position: Vector3 = boundary_position_value
				if not selected_reference.is_empty():
					var reference_position_value: Variant = selected_reference.get("projected_centerline_position", null)
					if typeof(reference_position_value) == TYPE_VECTOR3 \
							and _is_finite_vector3(Vector3(reference_position_value)):
						var reference_tangent: Vector3 = _safe_normalized_vector3(
							selected_reference.get("path_tangent", null),
							approach.get("outward_tangent", Vector3.RIGHT))
						var setback_right_hint: Vector3 = Vector3(-reference_tangent.z, 0.0, reference_tangent.x)
						if setback_right_hint.length_squared() <= 0.000001:
							setback_right_hint = Vector3.RIGHT
						_add_arrow(Vector3(reference_position_value), boundary_position, \
								setback_right_hint, COLOR_SETBACK, "setback")
						_summary["setback_vector_count"] += 1
						selected_station_diagnostic["setback_visualization"] = "straight_chord_from_reference_projection_to_boundary"
				_add_cross_marker(boundary_position, 0.24, COLOR_SETBACK, "setback")
				selected_station_diagnostic["setback_distance_m"] = _diagnostic_number_or_null(placement.get("setback_distance_m", null))
				selected_station_diagnostic["boundary_station_m"] = _diagnostic_number_or_null(placement.get("boundary_station_m", null))
				selected_station_diagnostic["boundary_position"] = boundary_position
				selected_station_diagnostic["sample_source"] = str(placement.get("sample_source", ""))
				selected_station_diagnostic["remaining_path_length_m"] = _diagnostic_number_or_null(placement.get("remaining_path_length_m", null))
		elif not selected_station_diagnostic.is_empty():
			selected_station_diagnostic["placement_status"] = placement_status
			selected_station_diagnostic["placement_reason"] = str(placement.get("reason", ""))
		if not selected_station_diagnostic.is_empty():
			_summary["station_diagnostics"].append(selected_station_diagnostic)


func _draw_rejected_candidate_sides(
		selection_result: Dictionary,
		candidate_sources_by_id: Dictionary) -> void:
	for rejection_value in selection_result.get("rejected_candidate_sides", []):
		if not (rejection_value is Dictionary):
			continue
		var rejection: Dictionary = rejection_value
		var candidate_id: String = str(rejection.get("candidate_id", ""))
		var side: String = str(rejection.get("side", ""))
		var reasons_value: Variant = rejection.get("reasons", [])
		var reasons: Array = reasons_value if reasons_value is Array else []
		var is_grade_exclusion: bool = reasons.has("candidate_is_not_elevation_compatible")
		if not is_grade_exclusion and side in ["incoming", "outgoing"] \
				and candidate_sources_by_id.has(candidate_id):
			var source_candidate: Dictionary = candidate_sources_by_id[candidate_id]
			var position_key: String = "position_incoming" if side == "incoming" else "position_outgoing"
			var position_value: Variant = source_candidate.get(position_key, null)
			if typeof(position_value) == TYPE_VECTOR3 and _is_finite_vector3(Vector3(position_value)):
				_add_cross_marker(Vector3(position_value), 0.18, COLOR_REJECTED, "status")
		_summary["rejected_candidate_side_count"] += 1
		_summary["rejection_diagnostics"].append({
			"node_id": int(selection_result.get("node_id", -1)),
			"candidate_id": candidate_id,
			"candidate_side": side,
			"reasons": reasons.duplicate(),
		})


func _draw_consolidated_diagnostics(consolidated_result: Dictionary) -> void:
	if consolidated_result.is_empty():
		return
	for rejected_value in consolidated_result.get("rejected_candidates", []):
		if not (rejected_value is Dictionary):
			continue
		var rejected_record: Dictionary = rejected_value
		var candidate_value: Variant = rejected_record.get("candidate", null)
		var candidate: Dictionary = candidate_value if candidate_value is Dictionary else {}
		var incoming_value: Variant = candidate.get("position_incoming", null)
		var outgoing_value: Variant = candidate.get("position_outgoing", null)
		if typeof(incoming_value) == TYPE_VECTOR3 and _is_finite_vector3(Vector3(incoming_value)):
			_add_cross_marker(Vector3(incoming_value), 0.2, COLOR_REJECTED, "status")
		if typeof(outgoing_value) == TYPE_VECTOR3 and _is_finite_vector3(Vector3(outgoing_value)):
			_add_cross_marker(Vector3(outgoing_value), 0.2, COLOR_REJECTED, "status")
		if typeof(incoming_value) == TYPE_VECTOR3 and typeof(outgoing_value) == TYPE_VECTOR3 \
				and _is_finite_vector3(Vector3(incoming_value)) \
				and _is_finite_vector3(Vector3(outgoing_value)):
			_add_line(Vector3(incoming_value), Vector3(outgoing_value), COLOR_REJECTED, "status")
		_summary["rejected_candidate_count"] += 1
		_summary["rejection_diagnostics"].append({
			"candidate_id": str(rejected_record.get("candidate_id", "")),
			"pair_id": str(rejected_record.get("pair_id", "")),
			"reasons": rejected_record.get("reasons", []),
		})

	for grade_value in consolidated_result.get("grade_separated_candidates", []):
		if not (grade_value is Dictionary):
			continue
		var grade_candidate: Dictionary = grade_value
		var grade_incoming_value: Variant = grade_candidate.get("position_incoming", null)
		var grade_outgoing_value: Variant = grade_candidate.get("position_outgoing", null)
		if typeof(grade_incoming_value) != TYPE_VECTOR3 or typeof(grade_outgoing_value) != TYPE_VECTOR3 \
				or not _is_finite_vector3(Vector3(grade_incoming_value)) \
				or not _is_finite_vector3(Vector3(grade_outgoing_value)):
			continue
		_add_cross_marker(Vector3(grade_incoming_value), 0.22, COLOR_GRADE_SEPARATED, "status")
		_add_cross_marker(Vector3(grade_outgoing_value), 0.22, COLOR_GRADE_SEPARATED, "status")
		_add_line(Vector3(grade_incoming_value), Vector3(grade_outgoing_value), COLOR_GRADE_SEPARATED, "status")
		_summary["grade_separated_candidate_count"] += 1
		var vertical_separation: Variant = _diagnostic_number_or_null(
			grade_candidate.get("vertical_separation_m", null))
		if vertical_separation == null:
			vertical_separation = absf(Vector3(grade_incoming_value).y - Vector3(grade_outgoing_value).y)
		_summary["grade_separated_diagnostics"].append({
			"candidate_id": str(grade_candidate.get("candidate_id", "")),
			"vertical_separation_m": vertical_separation,
			"candidate_kind": str(grade_candidate.get("candidate_kind", "")),
		})


func _draw_cross_section_result(
		cross_section_result: Dictionary,
		selection_result: Dictionary,
		placement_result: Dictionary) -> void:
	var selection_by_id: Dictionary = {}
	for selection_value in selection_result.get("approach_results", []):
		if selection_value is Dictionary:
			selection_by_id[str(selection_value.get("approach_id", ""))] = selection_value
	var placement_by_id: Dictionary = {}
	for placement_value in placement_result.get("approach_results", []):
		if placement_value is Dictionary:
			placement_by_id[str(placement_value.get("approach_id", ""))] = placement_value

	for approach_value in cross_section_result.get("approach_results", []):
		if not (approach_value is Dictionary):
			continue
		var approach: Dictionary = approach_value
		var approach_id: String = str(approach.get("approach_id", ""))
		if str(approach.get("cross_section_status", "")) != "built":
			var selection_approach: Dictionary = selection_by_id.get(approach_id, {})
			var port_value: Variant = selection_approach.get("physical_port", null)
			if typeof(port_value) == TYPE_VECTOR3 and _is_finite_vector3(Vector3(port_value)):
				var marker_color: Color = COLOR_REJECTED if str(approach.get("cross_section_status", "")) == "rejected" else COLOR_NOT_EVALUATED
				_add_cross_marker(Vector3(port_value), 0.3, marker_color, "status")
			if str(approach.get("cross_section_status", "")) == "rejected":
				_summary["rejected_approach_marker_count"] += 1
				_summary["rejection_diagnostics"].append({
					"node_id": int(cross_section_result.get("node_id", -1)),
					"approach_id": approach_id,
					"reason": str(approach.get("reason", "rejected")),
				})
			else:
				_summary["not_evaluated_approach_marker_count"] += 1
			var placement: Dictionary = placement_by_id.get(approach_id, {})
			var rejected_boundary_value: Variant = placement.get("boundary_position", null)
			if typeof(rejected_boundary_value) == TYPE_VECTOR3 \
					and _is_finite_vector3(Vector3(rejected_boundary_value)):
				_add_cross_marker(Vector3(rejected_boundary_value), 0.24, COLOR_REJECTED, "status")
			continue

		var centerline: Vector3 = approach["centerline_position"]
		var tangent: Vector3 = Vector3(approach["path_tangent"]).normalized()
		var right: Vector3 = Vector3(approach["right_vector"]).normalized()
		var up: Vector3 = Vector3(approach["up_vector"]).normalized()
		var left_edge: Vector3 = approach["road_left_edge_position"]
		var right_edge: Vector3 = approach["road_right_edge_position"]
		_add_line(left_edge + up * MARKER_LIFT_M, right_edge + up * MARKER_LIFT_M, COLOR_ROAD_CROSS_SECTION, "cross_section")
		_add_cross_marker(centerline, 0.25, COLOR_ROAD_CROSS_SECTION, "cross_section")
		_summary["built_cross_section_count"] += 1
		_add_arrow(centerline, centerline + tangent * TANGENT_ARROW_LENGTH_M, right, COLOR_TANGENT, "orientation")
		_summary["tangent_arrow_count"] += 1
		_add_arrow(centerline + up * MARKER_LIFT_M, centerline + right * 1.8 + up * MARKER_LIFT_M, \
			tangent, COLOR_ROAD_CROSS_SECTION, "orientation")
		_summary["cross_section_orientation_count"] += 1

		for edge_value in approach.get("lateral_edges", []):
			if not (edge_value is Dictionary):
				continue
			var edge: Dictionary = edge_value
			var edge_position: Vector3 = edge["position"]
			var edge_color: Color = COLOR_ROAD_CROSS_SECTION if str(edge.get("edge_role", "")) == "road_outer_edge" else COLOR_LANE_EDGE
			_add_line(edge_position, edge_position + Vector3.UP * LANE_EDGE_TICK_HEIGHT_M, edge_color, "lanes")
			_summary["lane_edge_marker_count"] += 1

		for lane_value in approach.get("lane_records", []):
			if not (lane_value is Dictionary):
				continue
			var lane: Dictionary = lane_value
			var lane_center: Vector3 = lane["center_position"]
			_add_line(lane_center - right * LANE_CENTER_TICK_HALF_WIDTH_M, \
				lane_center + right * LANE_CENTER_TICK_HALF_WIDTH_M, COLOR_LANE_CENTER, "lanes")
			_summary["lane_center_marker_count"] += 1

		var grade_percent_metric: Variant = _diagnostic_number_or_null(approach.get("grade_percent", null))
		var grade_percent: float = float(grade_percent_metric) if grade_percent_metric != null else 0.0
		if absf(grade_percent) > 0.001:
			var grade_sign: float = 1.0 if grade_percent > 0.0 else -1.0
			var grade_end: Vector3 = centerline + Vector3.UP * 0.9 * grade_sign
			_add_arrow(centerline + right * 0.35, grade_end + right * 0.35, right, COLOR_SETBACK, "orientation")
			_summary["grade_indicator_count"] += 1
		var grade_direction: String = "level"
		if grade_percent > 0.001:
			grade_direction = "uphill"
		elif grade_percent < -0.001:
			grade_direction = "downhill"
		_summary["cross_section_diagnostics"].append({
			"node_id": int(cross_section_result.get("node_id", -1)),
			"approach_id": approach_id,
			"boundary_station_m": _diagnostic_number_or_null(approach.get(
				"boundary_station_m", placement_by_id.get(approach_id, {}).get("boundary_station_m", null))),
			"grade_percent": grade_percent_metric,
			"grade_angle_deg": _diagnostic_number_or_null(approach.get("grade_angle_deg", null)),
			"grade_direction": grade_direction,
			"cross_section_width_m": left_edge.distance_to(right_edge),
			"path_tangent": tangent,
			"right_vector": right,
		})


func _add_station_tick(start: Vector3, end: Vector3, color: Color, category: String = "status") -> void:
	var direction: Vector3 = end - start
	if direction.length_squared() <= 0.000001:
		return
	var lateral := Vector3(direction.z, 0.0, -direction.x).normalized() * 0.18
	for fraction in [0.25, 0.5, 0.75]:
		var point: Vector3 = start.lerp(end, float(fraction))
		_add_line(point - lateral, point + lateral, color, category)


func _add_cross_marker(position: Vector3, radius: float, color: Color, category: String = "status") -> void:
	var center: Vector3 = position + Vector3.UP * MARKER_LIFT_M
	_add_line(center - Vector3.RIGHT * radius, center + Vector3.RIGHT * radius, color, category)
	_add_line(center - Vector3.FORWARD * radius, center + Vector3.FORWARD * radius, color, category)
	_add_line(center - Vector3.UP * radius, center + Vector3.UP * radius, color, category)
	_summary["marker_count"] += 1


func _add_arrow(start: Vector3, end: Vector3, right_hint: Vector3, color: Color, category: String = "status") -> void:
	var direction: Vector3 = end - start
	if direction.length_squared() <= 0.000001:
		return
	var normalized_direction: Vector3 = direction.normalized()
	var side: Vector3 = right_hint - normalized_direction * right_hint.dot(normalized_direction)
	if side.length_squared() <= 0.000001:
		side = normalized_direction.cross(Vector3.UP)
	if side.length_squared() <= 0.000001:
		side = normalized_direction.cross(Vector3.RIGHT)
	if side.length_squared() <= 0.000001:
		_add_line(start, end, color, category)
		return
	side = side.normalized() * ARROW_HEAD_HALF_WIDTH_M
	var head_back: Vector3 = end - normalized_direction * ARROW_HEAD_LENGTH_M
	_add_line(start, end, color, category)
	_add_line(end, head_back + side, color, category)
	_add_line(end, head_back - side, color, category)


func _add_line(start: Vector3, end: Vector3, color: Color, category: String = "status") -> void:
	if not _is_finite_vector3(start) or not _is_finite_vector3(end) \
			or start.distance_squared_to(end) <= 0.0000001:
		return
	var render_lift: Vector3 = Vector3.UP * DIAGNOSTIC_SURFACE_LIFT_M
	_line_segments.append({
		"start": start + render_lift,
		"end": end + render_lift,
		"color": color,
		"category": category,
	})


func _rebuild_line_mesh() -> void:
	if _line_mesh_instance == null:
		return
	var visible_segments: Array[Dictionary] = []
	var stored_counts_by_category: Dictionary = {}
	var visible_counts_by_category: Dictionary = {}
	for segment_value in _line_segments:
		if not (segment_value is Dictionary):
			continue
		var segment: Dictionary = segment_value
		var category: String = str(segment.get("category", "status"))
		stored_counts_by_category[category] = int(stored_counts_by_category.get(category, 0)) + 1
		if bool(_category_visibility.get(category, true)):
			visible_segments.append(segment)
			visible_counts_by_category[category] = int(visible_counts_by_category.get(category, 0)) + 1
	_summary["rendered_line_segment_count"] = visible_segments.size()
	_summary["category_visibility"] = _category_visibility.duplicate(true)
	_summary["line_segment_counts_by_category"] = stored_counts_by_category
	_summary["rendered_line_segment_counts_by_category"] = visible_counts_by_category
	if visible_segments.is_empty():
		_line_mesh_instance.mesh = null
		_summary["render_mesh_surface_count"] = 0
		_summary["render_mesh_vertex_count"] = 0
		_update_last_camera_transform()
		return
	var mesh := ImmediateMesh.new()
	var rendered_vertex_count: int = 0
	mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES, _line_material)
	for segment_value in visible_segments:
		var segment: Dictionary = segment_value
		var start: Vector3 = segment["start"]
		var end: Vector3 = segment["end"]
		var width_offset: Vector3 = _get_line_width_offset(start, end)
		if width_offset.length_squared() <= 0.0000001:
			continue
		var start_left: Vector3 = to_local(start + width_offset)
		var start_right: Vector3 = to_local(start - width_offset)
		var end_left: Vector3 = to_local(end + width_offset)
		var end_right: Vector3 = to_local(end - width_offset)
		var color: Color = segment["color"]
		_add_colored_vertex(mesh, start_left, color)
		_add_colored_vertex(mesh, start_right, color)
		_add_colored_vertex(mesh, end_left, color)
		_add_colored_vertex(mesh, end_left, color)
		_add_colored_vertex(mesh, start_right, color)
		_add_colored_vertex(mesh, end_right, color)
		rendered_vertex_count += 6
	mesh.surface_end()
	_line_mesh_instance.mesh = mesh if rendered_vertex_count > 0 else null
	_line_mesh_instance.extra_cull_margin = 1.0
	_summary["render_mesh_surface_count"] = mesh.get_surface_count() if rendered_vertex_count > 0 else 0
	_summary["render_mesh_vertex_count"] = rendered_vertex_count
	_summary["line_render_width_m"] = LINE_RENDER_WIDTH_M * 2.0
	_summary["diagnostic_surface_lift_m"] = DIAGNOSTIC_SURFACE_LIFT_M
	_update_last_camera_transform()


func _update_last_camera_transform() -> void:
	if not is_inside_tree():
		_has_last_camera_global_transform = false
		return
	var camera: Camera3D = get_viewport().get_camera_3d()
	if camera == null:
		_has_last_camera_global_transform = false
		return
	_last_camera_global_transform = camera.global_transform
	_has_last_camera_global_transform = true


func _add_colored_vertex(mesh: ImmediateMesh, position: Vector3, color: Color) -> void:
	mesh.surface_set_color(color)
	mesh.surface_add_vertex(position)


func _get_line_width_offset(start: Vector3, end: Vector3) -> Vector3:
	var direction: Vector3 = end - start
	if direction.length_squared() <= 0.0000001:
		return Vector3.ZERO
	var view_direction := Vector3.UP
	if is_inside_tree():
		var camera: Camera3D = get_viewport().get_camera_3d()
		if camera != null:
			if camera.projection == Camera3D.PROJECTION_ORTHOGONAL:
				view_direction = camera.global_transform.basis.z.normalized()
			else:
				var camera_delta: Vector3 = camera.global_position - (start + end) * 0.5
				if camera_delta.length_squared() > 0.000001:
					view_direction = camera_delta.normalized()
	var side: Vector3 = direction.normalized().cross(view_direction)
	if side.length_squared() <= 0.000001:
		side = direction.normalized().cross(Vector3.UP)
	if side.length_squared() <= 0.000001:
		side = direction.normalized().cross(Vector3.RIGHT)
	if side.length_squared() <= 0.000001:
		return Vector3.ZERO
	return side.normalized() * LINE_RENDER_WIDTH_M


func _reset_summary() -> void:
	_summary = {
		"node_count": 0,
		"built_cross_section_count": 0,
		"candidate_side_marker_count": 0,
		"selected_reference_count": 0,
		"physical_port_marker_count": 0,
		"setback_vector_count": 0,
		"rejected_candidate_count": 0,
		"rejected_candidate_side_count": 0,
		"grade_separated_candidate_count": 0,
		"rejected_approach_marker_count": 0,
		"not_evaluated_approach_marker_count": 0,
		"lane_edge_marker_count": 0,
		"lane_center_marker_count": 0,
		"tangent_arrow_count": 0,
		"cross_section_orientation_count": 0,
		"grade_indicator_count": 0,
		"marker_count": 0,
		"line_segment_count": 0,
		"rendered_line_segment_count": 0,
		"line_segment_counts_by_category": {},
		"rendered_line_segment_counts_by_category": {},
		"render_mesh_surface_count": 0,
		"render_mesh_vertex_count": 0,
		"line_render_width_m": LINE_RENDER_WIDTH_M * 2.0,
		"diagnostic_surface_lift_m": DIAGNOSTIC_SURFACE_LIFT_M,
		"station_diagnostics": [],
		"cross_section_diagnostics": [],
		"rejection_diagnostics": [],
		"grade_separated_diagnostics": [],
		"is_read_only": true,
	}


func _diagnostic_number_or_null(value: Variant) -> Variant:
	if typeof(value) != TYPE_INT and typeof(value) != TYPE_FLOAT:
		return null
	var number: float = float(value)
	if is_nan(number) or is_inf(number):
		return null
	return number


func _safe_normalized_vector3(value: Variant, fallback_value: Variant) -> Vector3:
	if typeof(value) == TYPE_VECTOR3:
		var vector_value: Vector3 = value
		if _is_finite_vector3(vector_value) and vector_value.length_squared() > 0.000001:
			return vector_value.normalized()
	if typeof(fallback_value) == TYPE_VECTOR3:
		var fallback_vector: Vector3 = fallback_value
		if _is_finite_vector3(fallback_vector) and fallback_vector.length_squared() > 0.000001:
			return fallback_vector.normalized()
	return Vector3.RIGHT


func _is_finite_vector3(value: Vector3) -> bool:
	return not is_nan(value.x) and not is_inf(value.x) \
			and not is_nan(value.y) and not is_inf(value.y) \
			and not is_nan(value.z) and not is_inf(value.z)
