class_name JunctionBoundaryCandidateSelector
extends RefCounted

## Read-only Step 7A selection of one lane-pair candidate reference per physical
## approach. Candidate side points are projected onto their source approach's
## centreline path; the original candidate point and lateral residual are kept.
## This stage does not apply setback, build cross-sections, or modify roads.

const DEFAULT_PROJECTION_SAMPLES_PER_SPAN: int = 64
const DEFAULT_PROJECTION_REFINEMENT_ITERATIONS: int = 36
const DEFAULT_STATION_TOLERANCE_M: float = 0.001
const DEFAULT_RESIDUAL_TIE_TOLERANCE_M: float = 0.001
const EPSILON: float = 0.000001
const CURVE_OFFSET_GEOMETRY = preload("res://scripts/core/offset_curve_geometry.gd")
const CURVE_MATH = preload("res://scripts/core/curve_math.gd")


## Selects one reference candidate for each physical approach.
##
## For candidates inside the physical port segment [0, segment_length], the
## greatest positive centreline station wins. If there is no candidate inside,
## the candidate nearest that interval wins; perpendicular residual breaks ties.
## Only elevation-compatible candidates are eligible. Grade-separated results
## remain in the returned diagnostics and are never used as boundary references.
static func select(
		enumeration_result: Dictionary,
		consolidated_result: Dictionary,
		options: Dictionary = {}) -> Dictionary:
	if not bool(enumeration_result.get("valid", false)):
		return _invalid_result("lane_pair_enumeration_result_is_invalid")
	if not bool(consolidated_result.get("valid", false)):
		return _invalid_result("lane_candidate_consolidation_result_is_invalid")
	if int(enumeration_result.get("node_id", -1)) != int(consolidated_result.get("node_id", -1)):
		return _invalid_result("enumeration_and_consolidation_node_ids_do_not_match")
	if str(enumeration_result.get("status", "")) == "not_a_junction" \
			or str(consolidated_result.get("status", "")) == "not_a_junction":
		return {
			"valid": true,
			"status": "not_a_junction",
			"node_id": int(enumeration_result.get("node_id", -1)),
			"approach_results": [],
			"selected_approach_count": 0,
			"missing_approach_count": 0,
			"candidate_side_count": 0,
			"rejected_candidate_side_count": 0,
			"grade_separated_candidate_count": int(
				consolidated_result.get("grade_separated_candidate_count", 0)),
			"grade_separated_candidates": consolidated_result.get("grade_separated_candidates", []),
			"is_read_only": true,
		}
	if not bool(enumeration_result.get("is_read_only", false)) \
			or not bool(consolidated_result.get("is_read_only", false)):
		return _invalid_result("step_6_inputs_must_be_read_only_results")

	var approach_values: Variant = enumeration_result.get("approaches")
	if typeof(approach_values) != TYPE_ARRAY:
		return _invalid_result("enumeration_result_has_no_approaches_array")
	var candidates_value: Variant = consolidated_result.get("elevation_compatible_candidates")
	if typeof(candidates_value) != TYPE_ARRAY:
		return _invalid_result("consolidation_result_has_no_elevation_compatible_candidates")

	var tangent_extension_m: float = float(consolidated_result.get("tangent_extension_m", NAN))
	if not _is_finite_float(tangent_extension_m) or tangent_extension_m <= EPSILON:
		return _invalid_result("consolidation_result_has_no_positive_tangent_extension")

	var projection_samples: int = int(options.get(
		"projection_samples_per_span", DEFAULT_PROJECTION_SAMPLES_PER_SPAN))
	var refinement_iterations: int = int(options.get(
		"projection_refinement_iterations", DEFAULT_PROJECTION_REFINEMENT_ITERATIONS))
	if projection_samples < 8 or projection_samples > 256:
		return _invalid_result("projection_samples_per_span_must_be_between_8_and_256")
	if refinement_iterations < 8 or refinement_iterations > 64:
		return _invalid_result("projection_refinement_iterations_must_be_between_8_and_64")
	var station_tolerance_m: float = float(options.get(
		"station_tolerance_m", DEFAULT_STATION_TOLERANCE_M))
	var residual_tie_tolerance_m: float = float(options.get(
		"residual_tie_tolerance_m", DEFAULT_RESIDUAL_TIE_TOLERANCE_M))
	if not _is_finite_float(station_tolerance_m) or station_tolerance_m < 0.0 \
			or not _is_finite_float(residual_tie_tolerance_m) or residual_tie_tolerance_m < 0.0:
		return _invalid_result("selection_tolerances_must_be_non_negative_and_finite")

	var approaches_by_id: Dictionary = {}
	var side_records_by_approach: Dictionary = {}
	var ordered_approach_ids: Array[String] = []
	for approach_value in approach_values:
		if not (approach_value is Dictionary):
			return _invalid_result("enumeration_result_contains_a_non_dictionary_approach")
		var approach: Dictionary = approach_value
		var approach_id: String = str(approach.get("approach_id", ""))
		if approach_id.is_empty() or approaches_by_id.has(approach_id):
			return _invalid_result("approach_id_is_missing_or_duplicated")
		var approach_validation: Dictionary = _validate_approach(approach)
		if not bool(approach_validation.get("valid", false)):
			return _invalid_result("approach_%s_is_invalid:%s" % [
				approach_id, str(approach_validation.get("reason", "unknown"))])
		approaches_by_id[approach_id] = {
			"record": approach,
			"path": approach_validation["path"],
			"path_entries": approach_validation["path_entries"],
			"physical_segment_length_m": float(approach_validation["physical_segment_length_m"]),
			"path_total_length_m": float(approach_validation["path_total_length_m"]),
		}
		side_records_by_approach[approach_id] = []
		ordered_approach_ids.append(approach_id)
	ordered_approach_ids.sort()

	var rejected_candidate_sides: Array[Dictionary] = []
	var source_candidates: Array = candidates_value
	var candidate_side_count: int = source_candidates.size() * 2
	for candidate_index in range(source_candidates.size()):
		var candidate_value: Variant = source_candidates[candidate_index]
		if not (candidate_value is Dictionary):
			for invalid_side in ["incoming", "outgoing"]:
				rejected_candidate_sides.append({
					"candidate_index": candidate_index,
					"candidate_id": "",
					"side": invalid_side,
					"reasons": ["candidate_record_is_not_a_dictionary"],
				})
			continue
		var candidate: Dictionary = candidate_value
		var candidate_id: String = str(candidate.get("candidate_id", ""))
		var candidate_kind: String = str(candidate.get("candidate_kind", ""))
		if candidate_id.is_empty() or not _is_valid_candidate_kind(candidate_kind):
			for invalid_side in ["incoming", "outgoing"]:
				rejected_candidate_sides.append({
					"candidate_index": candidate_index,
					"candidate_id": candidate_id,
					"side": invalid_side,
					"reasons": ["candidate_id_or_kind_is_invalid"],
				})
			continue
		if not bool(candidate.get("is_elevation_compatible", false)) \
				or bool(candidate.get("is_grade_separated", true)):
			for non_eligible_side in ["incoming", "outgoing"]:
				rejected_candidate_sides.append({
					"candidate_index": candidate_index,
					"candidate_id": candidate_id,
					"side": non_eligible_side,
					"reasons": ["candidate_is_not_elevation_compatible"],
				})
			continue

		for side in ["incoming", "outgoing"]:
			var is_incoming: bool = side == "incoming"
			var source_key: String = "source_incoming" if is_incoming else "source_outgoing"
			var position_key: String = "position_incoming" if is_incoming else "position_outgoing"
			var approach_key: String = "incoming_approach_id" if is_incoming else "outgoing_approach_id"
			var lane_key: String = "incoming_lane_id" if is_incoming else "outgoing_lane_id"
			var expected_role: String = "incoming" if is_incoming else "outgoing"
			var source_value: Variant = candidate.get(source_key)
			var position_value: Variant = candidate.get(position_key)
			if not (source_value is Dictionary) or typeof(position_value) != TYPE_VECTOR3:
				rejected_candidate_sides.append(_make_side_rejection(
					candidate_index, candidate_id, side, "candidate_side_source_or_position_is_invalid"))
				continue
			var source: Dictionary = source_value
			var approach_id: String = str(candidate.get(approach_key, ""))
			if approach_id.is_empty() or approach_id != str(source.get("approach_id", "")):
				rejected_candidate_sides.append(_make_side_rejection(
					candidate_index, candidate_id, side, "candidate_source_approach_identity_mismatch"))
				continue
			if str(source.get("lane_id", "")) != str(candidate.get(lane_key, "")) \
					or str(source.get("movement_role", "")) != expected_role:
				rejected_candidate_sides.append(_make_side_rejection(
					candidate_index, candidate_id, side, "candidate_source_lane_or_role_mismatch"))
				continue
			if not approaches_by_id.has(approach_id):
				rejected_candidate_sides.append(_make_side_rejection(
					candidate_index, candidate_id, side, "candidate_references_an_unknown_approach"))
				continue

			var approach_context: Dictionary = approaches_by_id[approach_id]
			var projected: Dictionary = _project_candidate_to_approach(
				position_value, source, approach_context, tangent_extension_m,
				projection_samples, refinement_iterations)
			if not bool(projected.get("valid", false)):
				rejected_candidate_sides.append(_make_side_rejection(
					candidate_index, candidate_id, side,
					str(projected.get("reason", "candidate_projection_failed"))))
				continue

			var segment_length: float = float(approach_context["physical_segment_length_m"])
			var station_m: float = float(projected["station_m"])
			var within_segment: bool = station_m >= -station_tolerance_m \
				and station_m <= segment_length + station_tolerance_m
			var interval_distance: float = 0.0
			if station_m < 0.0:
				interval_distance = -station_m
			elif station_m > segment_length:
				interval_distance = station_m - segment_length
			var side_record: Dictionary = {
				"candidate_id": candidate_id,
				"pair_id": str(candidate.get("pair_id", "")),
				"candidate_kind": candidate_kind,
				"is_actual_intersection": bool(candidate.get("is_actual_intersection", false)),
				"is_coincident_interval": bool(candidate.get("is_coincident_interval", false)),
				"approach_id": approach_id,
				"lane_id": str(source.get("lane_id", "")),
				"movement_role": expected_role,
				"candidate_side": side,
				"candidate_position": position_value,
				"projected_centerline_position": projected["projected_centerline_position"],
				"path_tangent": projected["path_tangent"],
				"station_m": station_m,
				"source_path_station_m": float(source.get("path_station_m", NAN)),
				"projection_parameter_t": float(projected.get("projection_parameter_t", NAN)),
				"signed_lateral_residual_m": float(projected["signed_lateral_residual_m"]),
				"horizontal_perpendicular_residual_m": float(projected["horizontal_perpendicular_residual_m"]),
				"vertical_residual_m": float(projected["vertical_residual_m"]),
				"perpendicular_residual_m": float(projected["perpendicular_residual_m"]),
				"longitudinal_residual_m": float(projected["longitudinal_residual_m"]),
				"within_physical_segment": within_segment,
				"distance_to_physical_segment_interval_m": interval_distance,
				"source_geometry_type": str(source.get("geometry_type", "")),
				"source_reference": source.duplicate(false),
				"source_candidate": candidate,
			}
			side_records_by_approach[approach_id].append(side_record)

	var station_tolerance: float = maxf(station_tolerance_m, EPSILON)
	var residual_tolerance: float = maxf(residual_tie_tolerance_m, EPSILON)
	var approach_results: Array[Dictionary] = []
	var selected_approach_count: int = 0
	var missing_approach_count: int = 0
	var accepted_side_count: int = 0
	for approach_id in ordered_approach_ids:
		var approach_context: Dictionary = approaches_by_id[approach_id]
		var approach: Dictionary = approach_context["record"]
		var side_records: Array = side_records_by_approach[approach_id]
		side_records.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
			if not is_equal_approx(float(a["station_m"]), float(b["station_m"])):
				return float(a["station_m"]) < float(b["station_m"])
			return str(a["candidate_id"]) < str(b["candidate_id"])
		)
		accepted_side_count += side_records.size()
		var inside_records: Array[Dictionary] = []
		var outside_records: Array[Dictionary] = []
		for side_record_value in side_records:
			var side_record: Dictionary = side_record_value
			if bool(side_record["within_physical_segment"]):
				inside_records.append(side_record)
			else:
				outside_records.append(side_record)

		var selected_reference: Dictionary = {}
		var selection_rule: String = "none"
		if not inside_records.is_empty():
			selected_reference = _select_furthest_inside(
				inside_records, station_tolerance, residual_tolerance)
			selection_rule = "furthest_inside_physical_segment"
		elif not outside_records.is_empty():
			selected_reference = _select_nearest_segment_interval(
				outside_records, station_tolerance, residual_tolerance)
			selection_rule = "nearest_to_physical_segment_interval"

		var has_selection: bool = not selected_reference.is_empty()
		if has_selection:
			selected_approach_count += 1
		else:
			missing_approach_count += 1
		approach_results.append({
			"approach_id": approach_id,
			"segment": approach.get("segment"),
			"segment_uid": int(approach.get("segment_uid", 0)),
			"endpoint_is_start": bool(approach.get("endpoint_is_start", false)),
			"physical_port": approach.get("physical_port", Vector3.ZERO),
			"outward_tangent": approach.get("outward_tangent", Vector3.ZERO),
			"physical_segment_length_m": float(approach_context["physical_segment_length_m"]),
			"path_total_length_m": float(approach_context["path_total_length_m"]),
			"candidate_side_count": side_records.size(),
			"inside_candidate_count": inside_records.size(),
			"outside_candidate_count": outside_records.size(),
			"candidates": side_records,
			"selection_status": "selected" if has_selection else "no_elevation_compatible_candidate",
			"selection_rule": selection_rule,
			"selected_reference": selected_reference,
			"reference_station_m": float(selected_reference.get("station_m", NAN)) if has_selection else NAN,
			"is_read_only": true,
		})

	var overall_status: String = "selected"
	if selected_approach_count == 0:
		overall_status = "no_compatible_candidates"
	elif missing_approach_count > 0:
		overall_status = "partially_selected"
	if not rejected_candidate_sides.is_empty():
		overall_status += "_with_rejections"
	return {
		"valid": true,
		"status": overall_status,
		"node_id": int(enumeration_result.get("node_id", -1)),
		"approach_results": approach_results,
		"approach_count": approach_results.size(),
		"selected_approach_count": selected_approach_count,
		"missing_approach_count": missing_approach_count,
		"source_candidate_count": source_candidates.size(),
		"candidate_side_count": candidate_side_count,
		"accepted_candidate_side_count": accepted_side_count,
		"rejected_candidate_side_count": rejected_candidate_sides.size(),
		"rejected_candidate_sides": rejected_candidate_sides,
		"grade_separated_candidate_count": int(
			consolidated_result.get("grade_separated_candidate_count", 0)),
		"grade_separated_candidates": consolidated_result.get("grade_separated_candidates", []),
		"vertical_tolerance_m": float(consolidated_result.get("vertical_tolerance_m", 5.0)),
		"tangent_extension_m": tangent_extension_m,
		"projection_samples_per_span": projection_samples,
		"projection_refinement_iterations": refinement_iterations,
		"is_read_only": true,
	}


static func _validate_approach(approach: Dictionary) -> Dictionary:
	var approach_id: String = str(approach.get("approach_id", ""))
	var segment_value: Variant = approach.get("segment")
	if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
		return {"valid": false, "reason": "physical_segment_is_invalid"}
	var segment: RoadSegment = segment_value
	var path_value: Variant = approach.get("path")
	if not (path_value is VirtualRoadPath) or not is_instance_valid(path_value):
		return {"valid": false, "reason": "virtual_approach_path_is_invalid"}
	var path: VirtualRoadPath = path_value
	if not path.is_valid:
		return {"valid": false, "reason": "virtual_approach_path_is_invalid"}
	var path_entries: Array = path.get_entries()
	if path_entries.is_empty():
		return {"valid": false, "reason": "virtual_approach_path_has_no_entries"}
	var first_entry: Dictionary = path_entries[0]
	if first_entry.get("segment") != segment:
		return {"valid": false, "reason": "path_first_segment_does_not_match_physical_approach"}
	var endpoint_is_start: bool = bool(approach.get("endpoint_is_start", false))
	if bool(first_entry.get("from_is_start", false)) != endpoint_is_start:
		return {"valid": false, "reason": "path_direction_does_not_match_physical_approach_endpoint"}
	var physical_port_value: Variant = approach.get("physical_port")
	var outward_tangent_value: Variant = approach.get("outward_tangent")
	if typeof(physical_port_value) != TYPE_VECTOR3 \
			or not _is_finite_vector3(physical_port_value):
		return {"valid": false, "reason": "physical_port_is_not_a_finite_vector"}
	if typeof(outward_tangent_value) != TYPE_VECTOR3 \
			or not _is_finite_vector3(outward_tangent_value) \
			or outward_tangent_value.length_squared() <= EPSILON * EPSILON:
		return {"valid": false, "reason": "outward_tangent_is_invalid"}
	var port_sample: Dictionary = path.sample_at_distance(0.0)
	if not bool(port_sample.get("valid", false)) \
			or port_sample["position"].distance_to(physical_port_value) > 0.01:
		return {"valid": false, "reason": "virtual_path_origin_does_not_match_physical_port"}
	var expected_tangent: Vector3 = outward_tangent_value
	expected_tangent = expected_tangent.normalized()
	var sampled_tangent: Vector3 = port_sample.get("tangent", Vector3.ZERO)
	sampled_tangent = sampled_tangent.normalized()
	if sampled_tangent.length_squared() <= EPSILON * EPSILON \
			or sampled_tangent.dot(expected_tangent) < 0.98:
		return {"valid": false, "reason": "approach_outward_tangent_does_not_match_virtual_path"}
	var first_length: float = float(first_entry.get("length", NAN))
	var total_length: float = path.total_length
	if not _is_finite_float(first_length) or first_length <= EPSILON \
			or not _is_finite_float(total_length) or total_length < first_length - 0.01:
		return {"valid": false, "reason": "approach_path_length_is_invalid"}
	return {
		"valid": true,
		"path": path_value,
		"path_entries": path_entries,
		"physical_segment_length_m": first_length,
		"path_total_length_m": total_length,
	}


static func _project_candidate_to_approach(
		candidate_position: Vector3,
		source: Dictionary,
		approach_context: Dictionary,
		tangent_extension_m: float,
		projection_samples: int,
		refinement_iterations: int) -> Dictionary:
	if not _is_finite_vector3(candidate_position):
		return {"valid": false, "reason": "candidate_position_is_not_finite"}
	var approach: Dictionary = approach_context["record"]
	var path_total_length: float = float(approach_context["path_total_length_m"])
	var geometry_type: String = str(source.get("geometry_type", ""))
	var projected_position: Vector3 = Vector3.ZERO
	var path_tangent: Vector3 = Vector3.ZERO
	var station_m: float = NAN
	var projection_t: float = NAN
	var source_path_station_m: float = float(source.get("path_station_m", NAN))
	if not _is_finite_float(source_path_station_m):
		return {"valid": false, "reason": "source_path_station_is_not_finite"}

	if geometry_type == "junction_port_tangent":
		var tangent_station: float = float(source.get("tangent_station_m", NAN))
		if not _is_finite_float(tangent_station) or tangent_station < -EPSILON \
				or tangent_station > tangent_extension_m + 0.01:
			return {"valid": false, "reason": "source_tangent_station_is_outside_finite_extension"}
		if absf(source_path_station_m + tangent_station) > 0.01:
			return {"valid": false, "reason": "tangent_source_path_station_is_inconsistent"}
		var source_segment_value: Variant = source.get("segment")
		var approach_segment_value: Variant = approach.get("segment")
		if not (source_segment_value is RoadSegment) \
				or not is_instance_valid(source_segment_value) \
				or source_segment_value != approach_segment_value:
			return {"valid": false, "reason": "tangent_source_segment_does_not_match_approach_port"}
		var source_instance_id: int = int(source.get("segment_instance_id", 0))
		if source_instance_id != 0 and source_instance_id != source_segment_value.get_instance_id():
			return {"valid": false, "reason": "tangent_source_segment_instance_id_is_stale"}
		var port: Vector3 = approach["physical_port"]
		var outward_tangent: Vector3 = approach["outward_tangent"]
		path_tangent = outward_tangent.normalized()
		station_m = (candidate_position - port).dot(path_tangent)
		projected_position = port + path_tangent * station_m
		if station_m < -tangent_extension_m - 0.01 \
				or station_m > path_total_length + 0.01:
			return {"valid": false, "reason": "projected_tangent_station_is_outside_approach_bounds"}
	elif geometry_type == "offset_curve_span":
		var source_segment_value: Variant = source.get("segment")
		if not (source_segment_value is RoadSegment) or not is_instance_valid(source_segment_value):
			return {"valid": false, "reason": "source_curve_segment_is_invalid"}
		var source_segment: RoadSegment = source_segment_value
		if source_segment.curve == null:
			return {"valid": false, "reason": "source_curve_is_missing"}
		var segment_path_index: int = int(source.get("segment_path_index", -1))
		var path_entries: Array = approach_context["path_entries"]
		if segment_path_index < 0 or segment_path_index >= path_entries.size():
			return {"valid": false, "reason": "source_segment_path_index_is_out_of_range"}
		var path_entry: Dictionary = path_entries[segment_path_index]
		if path_entry.get("segment") != source_segment:
			return {"valid": false, "reason": "source_segment_does_not_match_virtual_path_entry"}
		var follows_native: bool = bool(source.get("segment_from_is_start", true))
		if follows_native != bool(path_entry.get("from_is_start", false)):
			return {"valid": false, "reason": "source_curve_direction_does_not_match_virtual_path"}
		var span_index: int = int(source.get("source_span_index", -1))
		if span_index < 0 or span_index >= source_segment.curve.point_count - 1:
			return {"valid": false, "reason": "source_curve_span_index_is_out_of_range"}
		var source_t: float = float(source.get("curve_t", NAN))
		if not _is_finite_float(source_t) or source_t < -EPSILON or source_t > 1.0 + EPSILON:
			return {"valid": false, "reason": "source_curve_parameter_is_invalid"}
		var projection: Dictionary = _project_to_centerline_span(
			source_segment.curve, span_index, candidate_position, clampf(source_t, 0.0, 1.0),
			projection_samples, refinement_iterations)
		if not bool(projection.get("valid", false)):
			return projection
		projection_t = float(projection["t"])
		projected_position = projection["position"]
		var native_distance: float = CURVE_MATH.parameter_to_distance(
			source_segment.curve, span_index, projection_t)
		if not _is_finite_float(native_distance) or native_distance < 0.0:
			return {"valid": false, "reason": "projected_centerline_arc_distance_is_invalid"}
		var entry_start: float = float(path_entry.get("start_distance", NAN))
		var entry_end: float = float(path_entry.get("end_distance", NAN))
		var entry_length: float = float(path_entry.get("length", NAN))
		if not _is_finite_float(entry_start) or not _is_finite_float(entry_end) \
				or not _is_finite_float(entry_length):
			return {"valid": false, "reason": "virtual_path_entry_station_data_is_invalid"}
		station_m = entry_start + native_distance if follows_native \
			else entry_start + entry_length - native_distance
		path_tangent = Vector3(projection["derivative"])
		if not follows_native:
			path_tangent = -path_tangent
		if path_tangent.length_squared() <= EPSILON * EPSILON:
			return {"valid": false, "reason": "projected_centerline_tangent_is_degenerate"}
		path_tangent = path_tangent.normalized()
		if station_m < entry_start - 0.01 or station_m > entry_end + 0.01:
			return {"valid": false, "reason": "projected_station_is_outside_source_path_entry"}
	else:
		return {"valid": false, "reason": "unsupported_candidate_source_geometry_type"}

	if not _is_finite_float(station_m) or station_m < -tangent_extension_m - 0.01 \
			or station_m > path_total_length + 0.01:
		return {"valid": false, "reason": "projected_station_is_outside_approach_bounds"}
	var delta: Vector3 = candidate_position - projected_position
	var tangent_xz: Vector2 = Vector2(path_tangent.x, path_tangent.z)
	if tangent_xz.length_squared() <= EPSILON * EPSILON:
		return {"valid": false, "reason": "projected_tangent_has_no_horizontal_component"}
	tangent_xz = tangent_xz.normalized()
	var right_normal: Vector2 = Vector2(-tangent_xz.y, tangent_xz.x)
	var delta_xz: Vector2 = Vector2(delta.x, delta.z)
	var signed_lateral: float = delta_xz.dot(right_normal)
	var longitudinal: float = delta_xz.dot(tangent_xz)
	var horizontal_perpendicular: float = absf(signed_lateral)
	var vertical_residual: float = delta.y
	return {
		"valid": true,
		"station_m": station_m,
		"projected_centerline_position": projected_position,
		"path_tangent": path_tangent,
		"projection_parameter_t": projection_t,
		"source_path_station_m": source_path_station_m,
		"signed_lateral_residual_m": signed_lateral,
		"horizontal_perpendicular_residual_m": horizontal_perpendicular,
		"vertical_residual_m": vertical_residual,
		"perpendicular_residual_m": Vector2(horizontal_perpendicular, vertical_residual).length(),
		"longitudinal_residual_m": longitudinal,
	}


static func _project_to_centerline_span(
		curve: Curve3D,
		span_index: int,
		target: Vector3,
		hint_t: float,
		sample_count: int,
		refinement_iterations: int) -> Dictionary:
	var samples: Array[Dictionary] = []
	for sample_index in range(sample_count + 1):
		var sample_t: float = float(sample_index) / float(sample_count)
		var sample: Dictionary = _evaluate_centerline_sample(curve, span_index, sample_t, target)
		if not bool(sample.get("valid", false)):
			samples.append({"valid": false, "t": sample_t, "distance_squared": INF})
		else:
			samples.append(sample)

	var best: Dictionary = {}
	for sample_index in range(samples.size()):
		var current: Dictionary = samples[sample_index]
		if not bool(current.get("valid", false)):
			continue
		var previous_distance: float = INF
		var next_distance: float = INF
		if sample_index > 0 and bool(samples[sample_index - 1].get("valid", false)):
			previous_distance = float(samples[sample_index - 1]["distance_squared"])
		if sample_index < samples.size() - 1 and bool(samples[sample_index + 1].get("valid", false)):
			next_distance = float(samples[sample_index + 1]["distance_squared"])
		if float(current["distance_squared"]) > previous_distance + 0.0000000001 \
				or float(current["distance_squared"]) > next_distance + 0.0000000001:
			continue
		var candidate_projection: Dictionary = current
		if sample_index > 0 and sample_index < samples.size() - 1:
			var left_t: float = float(samples[sample_index - 1]["t"])
			var right_t: float = float(samples[sample_index + 1]["t"])
			candidate_projection = _refine_centerline_projection(
				curve, span_index, target, left_t, right_t, refinement_iterations)
		if not bool(candidate_projection.get("valid", false)):
			continue
		if _projection_is_better(candidate_projection, best, hint_t):
			best = candidate_projection

	if best.is_empty():
		return {"valid": false, "reason": "no_valid_centerline_projection_on_source_span"}
	return best


static func _refine_centerline_projection(
		curve: Curve3D,
		span_index: int,
		target: Vector3,
		left_t: float,
		right_t: float,
		iterations: int) -> Dictionary:
	const GOLDEN_RATIO: float = 0.6180339887498949
	var left: float = clampf(left_t, 0.0, 1.0)
	var right: float = clampf(right_t, 0.0, 1.0)
	if right - left <= 0.0000001:
		return _evaluate_centerline_sample(curve, span_index, (left + right) * 0.5, target)
	var c: float = right - GOLDEN_RATIO * (right - left)
	var d: float = left + GOLDEN_RATIO * (right - left)
	var sample_c: Dictionary = _evaluate_centerline_sample(curve, span_index, c, target)
	var sample_d: Dictionary = _evaluate_centerline_sample(curve, span_index, d, target)
	for _iteration in range(iterations):
		var distance_c: float = float(sample_c.get("distance_squared", INF))
		var distance_d: float = float(sample_d.get("distance_squared", INF))
		if distance_c <= distance_d:
			right = d
			d = c
			sample_d = sample_c
			c = right - GOLDEN_RATIO * (right - left)
			sample_c = _evaluate_centerline_sample(curve, span_index, c, target)
		else:
			left = c
			c = d
			sample_c = sample_d
			d = left + GOLDEN_RATIO * (right - left)
			sample_d = _evaluate_centerline_sample(curve, span_index, d, target)
	var middle_t: float = (left + right) * 0.5
	return _evaluate_centerline_sample(curve, span_index, middle_t, target)


static func _evaluate_centerline_sample(
		curve: Curve3D, span_index: int, t: float, target: Vector3) -> Dictionary:
	var evaluated: Dictionary = CURVE_OFFSET_GEOMETRY.evaluate(curve, span_index, t, 0.0)
	if not bool(evaluated.get("valid", false)):
		return {"valid": false, "reason": str(evaluated.get("reason", "centerline_evaluation_failed"))}
	var position: Vector3 = evaluated["center_position"]
	var derivative: Vector3 = evaluated["centerline_derivative"]
	return {
		"valid": true,
		"t": t,
		"position": position,
		"derivative": derivative,
		"distance_squared": position.distance_squared_to(target),
	}


static func _projection_is_better(candidate: Dictionary, current: Dictionary, hint_t: float) -> bool:
	if current.is_empty():
		return true
	var candidate_distance: float = float(candidate["distance_squared"])
	var current_distance: float = float(current["distance_squared"])
	if candidate_distance < current_distance - 0.0000000001:
		return true
	if candidate_distance > current_distance + 0.0000000001:
		return false
	var candidate_hint_distance: float = absf(float(candidate["t"]) - hint_t)
	var current_hint_distance: float = absf(float(current["t"]) - hint_t)
	if candidate_hint_distance < current_hint_distance - 0.0000001:
		return true
	if candidate_hint_distance > current_hint_distance + 0.0000001:
		return false
	return float(candidate["t"]) < float(current["t"])


static func _select_furthest_inside(
		candidates: Array[Dictionary],
		station_tolerance: float,
		residual_tolerance: float) -> Dictionary:
	var selected: Dictionary = {}
	for candidate in candidates:
		if selected.is_empty() or _is_better_inside(candidate, selected, station_tolerance, residual_tolerance):
			selected = candidate
	return selected


static func _is_better_inside(
		candidate: Dictionary,
		current: Dictionary,
		station_tolerance: float,
		residual_tolerance: float) -> bool:
	var candidate_station: float = float(candidate["station_m"])
	var current_station: float = float(current["station_m"])
	if candidate_station > current_station + station_tolerance:
		return true
	if candidate_station < current_station - station_tolerance:
		return false
	return _tie_break_candidate(candidate, current, residual_tolerance)


static func _select_nearest_segment_interval(
		candidates: Array[Dictionary],
		station_tolerance: float,
		residual_tolerance: float) -> Dictionary:
	var selected: Dictionary = {}
	for candidate in candidates:
		if selected.is_empty() or _is_better_outside(candidate, selected, station_tolerance, residual_tolerance):
			selected = candidate
	return selected


static func _is_better_outside(
		candidate: Dictionary,
		current: Dictionary,
		station_tolerance: float,
		residual_tolerance: float) -> bool:
	var candidate_distance: float = float(candidate["distance_to_physical_segment_interval_m"])
	var current_distance: float = float(current["distance_to_physical_segment_interval_m"])
	if candidate_distance < current_distance - station_tolerance:
		return true
	if candidate_distance > current_distance + station_tolerance:
		return false
	return _tie_break_candidate(candidate, current, residual_tolerance)


static func _tie_break_candidate(
		candidate: Dictionary,
		current: Dictionary,
		residual_tolerance: float) -> bool:
	var candidate_residual: float = float(candidate["perpendicular_residual_m"])
	var current_residual: float = float(current["perpendicular_residual_m"])
	if candidate_residual < current_residual - residual_tolerance:
		return true
	if candidate_residual > current_residual + residual_tolerance:
		return false
	var candidate_priority: int = _candidate_kind_priority(str(candidate.get("candidate_kind", "")))
	var current_priority: int = _candidate_kind_priority(str(current.get("candidate_kind", "")))
	if candidate_priority != current_priority:
		return candidate_priority < current_priority
	return str(candidate.get("candidate_id", "")) < str(current.get("candidate_id", ""))


static func _candidate_kind_priority(kind: String) -> int:
	match kind:
		"intersection":
			return 0
		"coincident_interval":
			return 1
		"closest_approach":
			return 2
	return 99


static func _is_valid_candidate_kind(kind: String) -> bool:
	return kind == "intersection" or kind == "coincident_interval" or kind == "closest_approach"


static func _make_side_rejection(
		candidate_index: int,
		candidate_id: String,
		side: String,
		reason: String) -> Dictionary:
	return {
		"candidate_index": candidate_index,
		"candidate_id": candidate_id,
		"side": side,
		"reasons": [reason],
	}


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"approach_results": [],
		"selected_approach_count": 0,
		"missing_approach_count": 0,
		"is_read_only": true,
	}


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)


static func _is_finite_vector3(value: Vector3) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y) and _is_finite_float(value.z)
