class_name JunctionBoundarySetbackPlacer
extends RefCounted

## Read-only Step 7B-A placement of a boundary station along each physical
## approach. The selected Step 7A reference station is moved outward by D,
## then evaluated on either the finite port tangent or the VirtualRoadPath.
## This stage does not enforce neighbouring-junction constraints, construct a
## cross-section, or modify the road graph.

const DEFAULT_SETBACK_DISTANCE_M: float = 2.0
const STATION_TOLERANCE_M: float = 0.001
const VECTOR_EPSILON: float = 0.000001


## Places one setback station for every selected physical approach.
##
## `selection_result` is the read-only Step 7A selector result. The matching
## `enumeration_result` supplies the original VirtualRoadPath and lane/profile
## metadata. The boundary station is `reference_station_m + setback_distance_m`.
## Negative stations are evaluated on the finite outward tangent extension;
## non-negative stations are sampled on the complete virtual approach chain.
static func place(
		selection_result: Dictionary,
		enumeration_result: Dictionary,
		options: Dictionary = {}) -> Dictionary:
	if not bool(selection_result.get("valid", false)):
		return _invalid_result("boundary_candidate_selection_result_is_invalid")
	if not bool(enumeration_result.get("valid", false)):
		return _invalid_result("lane_pair_enumeration_result_is_invalid")
	var node_id: int = int(selection_result.get("node_id", -1))
	if node_id != int(enumeration_result.get("node_id", -1)):
		return _invalid_result("selection_and_enumeration_node_ids_do_not_match")
	if str(selection_result.get("status", "")) == "not_a_junction" \
			or str(enumeration_result.get("status", "")) == "not_a_junction":
		return {
			"valid": true,
			"status": "not_a_junction",
			"node_id": node_id,
			"approach_results": [],
			"approach_count": 0,
			"placed_approach_count": 0,
			"missing_reference_approach_count": 0,
			"rejected_approach_count": 0,
			"is_read_only": true,
		}
	if not bool(selection_result.get("is_read_only", false)) \
			or not bool(enumeration_result.get("is_read_only", false)):
		return _invalid_result("step_7a_and_step_6a_inputs_must_be_read_only_results")

	var setback_distance_m: float = float(options.get(
		"setback_distance_m", DEFAULT_SETBACK_DISTANCE_M))
	if not _is_finite_float(setback_distance_m) or setback_distance_m < 0.0:
		return _invalid_result("setback_distance_must_be_finite_and_non_negative")
	var tangent_extension_m: float = float(selection_result.get("tangent_extension_m", NAN))
	if not _is_finite_float(tangent_extension_m) or tangent_extension_m <= VECTOR_EPSILON:
		return _invalid_result("selection_result_has_no_valid_tangent_extension")

	var enumerated_approaches_value: Variant = enumeration_result.get("approaches")
	var selected_approaches_value: Variant = selection_result.get("approach_results")
	if typeof(enumerated_approaches_value) != TYPE_ARRAY \
			or typeof(selected_approaches_value) != TYPE_ARRAY:
		return _invalid_result("approach_results_are_missing_or_not_arrays")
	var enumerated_by_id: Dictionary = {}
	for approach_value in enumerated_approaches_value:
		if not (approach_value is Dictionary):
			return _invalid_result("enumeration_contains_a_non_dictionary_approach")
		var approach: Dictionary = approach_value
		var approach_id: String = str(approach.get("approach_id", ""))
		if approach_id.is_empty() or enumerated_by_id.has(approach_id):
			return _invalid_result("enumeration_contains_an_empty_or_duplicate_approach_id")
		enumerated_by_id[approach_id] = approach

	if selected_approaches_value.size() != enumerated_by_id.size():
		return _invalid_result("selection_and_enumeration_approach_counts_do_not_match")

	var approach_results: Array[Dictionary] = []
	var placed_count: int = 0
	var missing_count: int = 0
	var rejected_count: int = 0
	var seen_selected_ids: Dictionary = {}
	for selected_value in selected_approaches_value:
		if not (selected_value is Dictionary):
			return _invalid_result("selection_contains_a_non_dictionary_approach_result")
		var selected_approach: Dictionary = selected_value
		var approach_id: String = str(selected_approach.get("approach_id", ""))
		if approach_id.is_empty() or seen_selected_ids.has(approach_id):
			return _invalid_result("selection_contains_an_empty_or_duplicate_approach_id")
		seen_selected_ids[approach_id] = true
		if not enumerated_by_id.has(approach_id):
			approach_results.append(_rejected_approach(
				approach_id, "selection_references_an_unknown_approach"))
			rejected_count += 1
			continue
		var enumerated_approach: Dictionary = enumerated_by_id[approach_id]
		var context: Dictionary = _validate_approach_context(
			selected_approach, enumerated_approach)
		if not bool(context.get("valid", false)):
			approach_results.append(_rejected_approach(
				approach_id, str(context.get("reason", "approach_context_is_invalid"))))
			rejected_count += 1
			continue

		if str(selected_approach.get("selection_status", "")) != "selected":
			approach_results.append({
				"approach_id": approach_id,
				"placement_status": "no_reference",
				"reason": "approach_has_no_selected_reference_candidate",
				"selection_rule": str(selected_approach.get("selection_rule", "none")),
				"is_read_only": true,
			})
			missing_count += 1
			continue

		var reference_value: Variant = selected_approach.get("selected_reference")
		if not (reference_value is Dictionary):
			approach_results.append(_rejected_approach(
				approach_id, "selected_reference_is_not_a_dictionary"))
			rejected_count += 1
			continue
		var reference: Dictionary = reference_value
		if str(reference.get("candidate_id", "")).is_empty():
			approach_results.append(_rejected_approach(
				approach_id, "selected_reference_candidate_id_is_empty"))
			rejected_count += 1
			continue
		if str(reference.get("approach_id", "")) != approach_id:
			approach_results.append(_rejected_approach(
				approach_id, "selected_reference_approach_id_does_not_match"))
			rejected_count += 1
			continue
		var candidate_kind: String = str(reference.get("candidate_kind", ""))
		if candidate_kind not in ["intersection", "coincident_interval", "closest_approach"]:
			approach_results.append(_rejected_approach(
				approach_id, "selected_reference_candidate_kind_is_invalid"))
			rejected_count += 1
			continue
		var reference_station_m: float = float(selected_approach.get(
			"reference_station_m", reference.get("station_m", NAN)))
		var record_station_m: float = float(reference.get("station_m", NAN))
		if not _is_finite_float(reference_station_m) or not _is_finite_float(record_station_m) \
				or absf(reference_station_m - record_station_m) > STATION_TOLERANCE_M:
			approach_results.append(_rejected_approach(
				approach_id, "selected_reference_station_is_invalid_or_inconsistent"))
			rejected_count += 1
			continue

		var boundary_station_m: float = reference_station_m + setback_distance_m
		var placed: Dictionary = _evaluate_boundary_station(
			approach_id, selected_approach, enumerated_approach, context,
			reference, reference_station_m, boundary_station_m,
			setback_distance_m, tangent_extension_m)
		if not bool(placed.get("valid", false)):
			approach_results.append(_rejected_approach(
				approach_id, str(placed.get("reason", "boundary_station_evaluation_failed")), {
					"reference_station_m": reference_station_m,
					"boundary_station_m": boundary_station_m,
					"setback_distance_m": setback_distance_m,
				}))
			rejected_count += 1
			continue
		approach_results.append(placed)
		placed_count += 1

	var missing_or_rejected: int = missing_count + rejected_count
	var status: String = "placed"
	if placed_count == 0:
		status = "no_placements"
	elif missing_or_rejected > 0:
		status = "partially_placed"
	return {
		"valid": true,
		"status": status,
		"node_id": node_id,
		"setback_distance_m": setback_distance_m,
		"tangent_extension_m": tangent_extension_m,
		"approach_results": approach_results,
		"approach_count": selected_approaches_value.size(),
		"placed_approach_count": placed_count,
		"missing_reference_approach_count": missing_count,
		"rejected_approach_count": rejected_count,
		"is_read_only": true,
	}


static func _validate_approach_context(
		selected_approach: Dictionary,
		enumerated_approach: Dictionary) -> Dictionary:
	var segment_value: Variant = enumerated_approach.get("segment")
	if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
		return {"valid": false, "reason": "enumerated_physical_segment_is_invalid"}
	var segment: RoadSegment = segment_value
	if segment.curve == null or segment.road_type == null:
		return {"valid": false, "reason": "physical_segment_has_no_curve_or_road_type"}
	var path_value: Variant = enumerated_approach.get("path")
	if not (path_value is VirtualRoadPath) or not is_instance_valid(path_value):
		return {"valid": false, "reason": "enumerated_virtual_road_path_is_invalid"}
	var path: VirtualRoadPath = path_value
	if not path.is_valid:
		return {"valid": false, "reason": "enumerated_virtual_road_path_is_not_valid"}
	var entries: Array[Dictionary] = path.get_entries()
	if entries.is_empty() or entries[0].get("segment") != segment:
		return {"valid": false, "reason": "virtual_path_first_entry_does_not_match_physical_segment"}
	var endpoint_is_start: bool = bool(enumerated_approach.get("endpoint_is_start", false))
	if bool(entries[0].get("from_is_start", false)) != endpoint_is_start:
		return {"valid": false, "reason": "virtual_path_origin_direction_does_not_match_physical_port"}
	if selected_approach.get("segment") != segment \
			or int(selected_approach.get("segment_uid", -1)) != int(enumerated_approach.get("segment_uid", segment.uid)) \
			or bool(selected_approach.get("endpoint_is_start", false)) != endpoint_is_start:
		return {"valid": false, "reason": "selected_and_enumerated_physical_approach_identity_mismatch"}
	var physical_port_value: Variant = enumerated_approach.get("physical_port")
	var outward_value: Variant = enumerated_approach.get("outward_tangent")
	if typeof(physical_port_value) != TYPE_VECTOR3 or typeof(outward_value) != TYPE_VECTOR3:
		return {"valid": false, "reason": "approach_port_or_tangent_is_not_a_vector3"}
	var physical_port: Vector3 = Vector3(physical_port_value)
	var outward_tangent: Vector3 = Vector3(outward_value)
	if not _is_finite_vector3(physical_port) or not _is_finite_vector3(outward_tangent) \
			or outward_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
		return {"valid": false, "reason": "approach_port_or_tangent_is_invalid"}
	if typeof(selected_approach.get("physical_port")) != TYPE_VECTOR3 \
			or Vector3(selected_approach["physical_port"]).distance_to(physical_port) > 0.01:
		return {"valid": false, "reason": "selected_and_enumerated_physical_ports_do_not_match"}
	var selected_tangent_value: Variant = selected_approach.get("outward_tangent")
	if typeof(selected_tangent_value) != TYPE_VECTOR3 \
			or Vector3(selected_tangent_value).normalized().dot(outward_tangent.normalized()) < 0.98:
		return {"valid": false, "reason": "selected_and_enumerated_outward_tangents_do_not_match"}
	var path_origin: Dictionary = path.sample_at_distance(0.0)
	if not bool(path_origin.get("valid", false)) \
			or Vector3(path_origin.get("position", Vector3.ZERO)).distance_to(physical_port) > 0.01:
		return {"valid": false, "reason": "virtual_path_origin_does_not_match_physical_port"}
	var expected_tangent: Vector3 = outward_tangent.normalized()
	var sampled_tangent: Vector3 = Vector3(path_origin.get("tangent", Vector3.ZERO)).normalized()
	if sampled_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON \
			or sampled_tangent.dot(expected_tangent) < 0.98:
		return {"valid": false, "reason": "virtual_path_origin_tangent_does_not_match_outward_tangent"}
	var first_length: float = float(entries[0].get("length", NAN))
	var path_total: float = path.total_length
	if not _is_finite_float(first_length) or first_length <= VECTOR_EPSILON \
			or not _is_finite_float(path_total) or path_total < first_length - 0.01:
		return {"valid": false, "reason": "virtual_path_lengths_are_invalid"}
	var enumerated_path_total: float = float(enumerated_approach.get("path_total_length_m", NAN))
	if not _is_finite_float(enumerated_path_total) \
			or absf(enumerated_path_total - path_total) > 0.01:
		return {"valid": false, "reason": "enumerated_path_length_snapshot_is_stale"}
	var selected_first_length: float = float(selected_approach.get("physical_segment_length_m", NAN))
	var selected_path_total: float = float(selected_approach.get("path_total_length_m", NAN))
	if not _is_finite_float(selected_first_length) or not _is_finite_float(selected_path_total) \
			or absf(selected_first_length - first_length) > 0.01 \
			or absf(selected_path_total - path_total) > 0.01:
		return {"valid": false, "reason": "selected_path_length_snapshot_is_stale"}
	return {
		"valid": true,
		"segment": segment,
		"path": path,
		"entries": entries,
		"physical_port": physical_port,
		"outward_tangent": expected_tangent,
		"physical_segment_length_m": first_length,
		"path_total_length_m": path_total,
	}


static func _evaluate_boundary_station(
		approach_id: String,
		selected_approach: Dictionary,
		enumerated_approach: Dictionary,
		context: Dictionary,
		reference: Dictionary,
		reference_station_m: float,
		boundary_station_m: float,
		setback_distance_m: float,
		tangent_extension_m: float) -> Dictionary:
	if reference_station_m < -tangent_extension_m - STATION_TOLERANCE_M \
			or reference_station_m > float(context["path_total_length_m"]) + STATION_TOLERANCE_M:
		return {"valid": false, "reason": "reference_station_is_outside_finite_approach_bounds"}
	if boundary_station_m < -tangent_extension_m - STATION_TOLERANCE_M:
		return {"valid": false, "reason": "setback_station_exceeds_finite_inward_tangent_extension"}
	if boundary_station_m > float(context["path_total_length_m"]) + STATION_TOLERANCE_M:
		return {"valid": false, "reason": "setback_station_exceeds_virtual_approach_path"}
	var safe_station: float = boundary_station_m
	if absf(safe_station) <= STATION_TOLERANCE_M:
		safe_station = 0.0
	if absf(safe_station - float(context["path_total_length_m"])) <= STATION_TOLERANCE_M:
		safe_station = float(context["path_total_length_m"])

	var boundary_position: Vector3
	var path_tangent: Vector3
	var sample_source: String
	var sample_metadata: Dictionary = {}
	var boundary_segment: RoadSegment
	var virtual_path: VirtualRoadPath = context["path"]
	if safe_station < 0.0:
		boundary_position = Vector3(context["physical_port"]) \
			+ Vector3(context["outward_tangent"]) * safe_station
		path_tangent = Vector3(context["outward_tangent"]).normalized()
		if not _is_finite_vector3(boundary_position) or not _is_finite_vector3(path_tangent):
			return {"valid": false, "reason": "tangent_boundary_evaluation_is_not_finite"}
		boundary_segment = context["segment"]
		sample_source = "finite_inward_tangent_extension"
		sample_metadata = {
			"segment": boundary_segment,
			"segment_uid": boundary_segment.uid,
			"segment_from_is_start": bool(enumerated_approach.get("endpoint_is_start", false)),
			"span_index": 0 if bool(enumerated_approach.get("endpoint_is_start", false)) else boundary_segment.curve.point_count - 2,
			"t": 0.0 if bool(enumerated_approach.get("endpoint_is_start", false)) else 1.0,
			"chain_distance": safe_station,
		}
	else:
		var sampled: Dictionary = virtual_path.sample_at_distance(safe_station)
		if not bool(sampled.get("valid", false)):
			return {"valid": false, "reason": "virtual_path_sample_failed:%s" % str(sampled.get("reason", "unknown"))}
		boundary_position = Vector3(sampled.get("position", Vector3.ZERO))
		if not _is_finite_vector3(boundary_position):
			return {"valid": false, "reason": "sampled_boundary_position_is_not_finite"}
		path_tangent = Vector3(sampled.get("tangent", Vector3.ZERO)).normalized()
		var boundary_segment_value: Variant = sampled.get("segment")
		if not (boundary_segment_value is RoadSegment) or not is_instance_valid(boundary_segment_value):
			return {"valid": false, "reason": "sampled_boundary_segment_is_invalid"}
		boundary_segment = boundary_segment_value
		sample_source = "virtual_road_path"
		sample_metadata = sampled
		if not _is_finite_vector3(path_tangent) \
				or path_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
			return {"valid": false, "reason": "sampled_boundary_tangent_is_degenerate_or_not_finite"}
		if not is_instance_valid(boundary_segment) or boundary_segment.road_type == null:
			return {"valid": false, "reason": "sampled_boundary_segment_or_road_type_is_invalid"}

	var road_type: RoadType = boundary_segment.road_type
	var road_width_m: float = road_type.total_width()
	if not _is_finite_float(road_width_m) or road_width_m <= VECTOR_EPSILON:
		return {"valid": false, "reason": "boundary_road_width_is_invalid"}
	var horizontal_tangent := Vector3(path_tangent.x, 0.0, path_tangent.z)
	if horizontal_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
		return {"valid": false, "reason": "boundary_tangent_has_no_horizontal_component"}
	horizontal_tangent = horizontal_tangent.normalized()
	var remaining_path_length_m: float = maxf(
		0.0, float(context["path_total_length_m"]) - maxf(0.0, safe_station))
	var remaining_physical_segment_length_m: float = maxf(
		0.0, float(context["physical_segment_length_m"]) - maxf(0.0, safe_station))
	var path_entry_index: int = _find_path_entry_index(
		context["entries"], boundary_segment, safe_station)
	if safe_station >= 0.0 and path_entry_index < 0:
		return {"valid": false, "reason": "sampled_boundary_segment_is_not_in_virtual_path"}
	return {
		"valid": true,
		"approach_id": approach_id,
		"placement_status": "placed",
		"candidate_id": str(reference.get("candidate_id", "")),
		"pair_id": str(reference.get("pair_id", "")),
		"candidate_kind": str(reference.get("candidate_kind", "")),
		"selection_rule": str(selected_approach.get("selection_rule", "")),
		"reference_station_m": reference_station_m,
		"setback_distance_m": setback_distance_m,
		"boundary_station_m": safe_station,
		"boundary_position": boundary_position,
		"path_tangent": path_tangent,
		"horizontal_tangent": horizontal_tangent,
		"road_width_m": road_width_m,
		"lane_count": road_type.lane_count(),
		"road_type": road_type,
		"sample_source": sample_source,
		"boundary_segment": boundary_segment,
		"boundary_segment_uid": boundary_segment.uid,
		"boundary_path_entry_index": path_entry_index,
		"boundary_span_index": int(sample_metadata.get("span_index", -1)),
		"boundary_curve_t": float(sample_metadata.get("t", NAN)),
		"boundary_segment_station_m": float(sample_metadata.get("segment_distance", NAN)),
		"remaining_path_length_m": remaining_path_length_m,
		"remaining_physical_segment_length_m": remaining_physical_segment_length_m,
		"crossed_waypoint_count": maxi(0, path_entry_index),
		"path_stop_reason": str(enumerated_approach.get("path_stop_reason", "")),
		"path_stop_node": virtual_path.stop_node,
		"is_read_only": true,
	}


static func _find_path_entry_index(
		entries: Array[Dictionary], segment: RoadSegment, station_m: float) -> int:
	for index in range(entries.size()):
		var entry: Dictionary = entries[index]
		if entry.get("segment") == segment:
			var start_station: float = float(entry.get("start_distance", NAN))
			var end_station: float = float(entry.get("end_distance", NAN))
			if station_m >= start_station - STATION_TOLERANCE_M \
					and station_m <= end_station + STATION_TOLERANCE_M:
				return index
	return -1


static func _rejected_approach(
		approach_id: String, reason: String, extra: Dictionary = {}) -> Dictionary:
	var result: Dictionary = {
		"approach_id": approach_id,
		"placement_status": "rejected",
		"reason": reason,
		"is_read_only": true,
	}
	for key in extra:
		result[key] = extra[key]
	return result


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"approach_results": [],
		"approach_count": 0,
		"placed_approach_count": 0,
		"missing_reference_approach_count": 0,
		"rejected_approach_count": 0,
		"is_read_only": true,
	}


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)


static func _is_finite_vector3(value: Vector3) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y) \
		and _is_finite_float(value.z)
