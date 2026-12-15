class_name JunctionBoundaryCrossSectionBuilder
extends RefCounted

## Read-only Step 7C construction of road/lane cross-sections at accepted
## Step 7B boundary stations. This calculates coordinates and orientation only;
## it does not create meshes, modify roads, or materialize boundary stations.

const POSITION_TOLERANCE_M: float = 0.02
const STATION_TOLERANCE_M: float = 0.001
const OFFSET_TOLERANCE_M: float = 0.001
const TANGENT_DOT_MINIMUM: float = 0.999
const VECTOR_EPSILON: float = 0.000001


## Builds one cross-section for every placed approach that passed its Step 7B-B1
## local checks and every applicable Step 7B-B2 adjacent-chain check.
##
## `adjacent_clearance_results` must contain the B2 results for the complete
## adjacent-junction pair scan. When there are no adjacent junctions, pass an
## empty array and set options.adjacent_pair_scan_complete = true.
static func build(
		placement_result: Dictionary,
		enumeration_result: Dictionary,
		local_constraint_result: Dictionary,
		adjacent_clearance_results: Array,
		options: Dictionary = {}) -> Dictionary:
	var input_check: Dictionary = _validate_inputs(
		placement_result, enumeration_result, local_constraint_result,
		adjacent_clearance_results, options)
	if not bool(input_check.get("valid", false)):
		return _invalid_result(str(input_check.get("reason", "cross_section_inputs_are_invalid")))

	var node_id: int = int(input_check["node_id"])
	var enumerated_by_id: Dictionary = input_check["enumerated_by_id"]
	var local_by_id: Dictionary = input_check["local_by_id"]
	var adjacent_failures_by_id: Dictionary = input_check["adjacent_failures_by_id"]
	var adjacent_accepted_counts_by_id: Dictionary = input_check["adjacent_accepted_counts_by_id"]
	var tangent_extension_m: float = float(placement_result.get("tangent_extension_m", NAN))
	var placed_values: Array = placement_result["approach_results"]
	var approach_results: Array[Dictionary] = []
	var built_count: int = 0
	var rejected_count: int = 0
	var not_evaluated_count: int = 0

	for placement_value in placed_values:
		var placed_approach: Dictionary = placement_value
		var approach_id: String = str(placed_approach.get("approach_id", ""))
		var placement_status: String = str(placed_approach.get("placement_status", ""))
		if placement_status == "no_reference":
			approach_results.append(_not_evaluated_approach(
				approach_id, "boundary_was_not_placed", placement_status))
			not_evaluated_count += 1
			continue
		if placement_status == "rejected":
			approach_results.append(_rejected_approach(
				approach_id,
				str(placed_approach.get("reason", "step_7b_boundary_placement_was_rejected")),
				{"placement_status": placement_status}))
			rejected_count += 1
			continue

		var local_check: Dictionary = local_by_id[approach_id]
		if str(local_check.get("constraint_status", "")) != "accepted":
			approach_results.append(_rejected_approach(
				approach_id,
				"step_7b_b1_local_constraints_not_accepted",
				{"local_constraint_status": str(local_check.get("constraint_status", ""))}))
			rejected_count += 1
			continue

		var adjacent_failures: Array = adjacent_failures_by_id.get(approach_id, [])
		if not adjacent_failures.is_empty():
			approach_results.append(_rejected_approach(
				approach_id,
				"step_7b_b2_adjacent_clearance_not_accepted",
				{"adjacent_clearance_failures": adjacent_failures.duplicate()}))
			rejected_count += 1
			continue

		var enumerated_approach: Dictionary = enumerated_by_id[approach_id]
		var cross_section: Dictionary = _build_approach_cross_section(
			placed_approach, enumerated_approach, tangent_extension_m)
		if bool(cross_section.get("valid", false)):
			var accepted_adjacent_count: int = int(adjacent_accepted_counts_by_id.get(approach_id, 0))
			cross_section["adjacent_clearance_status"] = "accepted" if accepted_adjacent_count > 0 else "not_applicable"
			cross_section["adjacent_clearance_check_count"] = accepted_adjacent_count
		if not bool(cross_section.get("valid", false)):
			approach_results.append(_rejected_approach(
				approach_id,
				str(cross_section.get("reason", "cross_section_calculation_failed"))))
			rejected_count += 1
			continue
		approach_results.append(cross_section)
		built_count += 1

	var status: String = "no_cross_sections_built"
	if built_count > 0:
		status = "built" if rejected_count == 0 and not_evaluated_count == 0 else "partially_built"
	return {
		"valid": true,
		"status": status,
		"node_id": node_id,
		"approach_results": approach_results,
		"approach_count": approach_results.size(),
		"built_approach_count": built_count,
		"rejected_approach_count": rejected_count,
		"not_evaluated_approach_count": not_evaluated_count,
		"adjacent_pair_scan_complete": true,
		"cross_section_model": "horizontal_lateral_offsets_no_banking",
		"ready_for_patch": false,
		"is_read_only": true,
	}


static func _validate_inputs(
		placement_result: Dictionary,
		enumeration_result: Dictionary,
		local_constraint_result: Dictionary,
		adjacent_clearance_results: Array,
		options: Dictionary) -> Dictionary:
	if not bool(placement_result.get("valid", false)) \
			or not bool(placement_result.get("is_read_only", false)):
		return {"valid": false, "reason": "setback_placement_result_is_invalid_or_not_read_only"}
	if not bool(enumeration_result.get("valid", false)) \
			or not bool(enumeration_result.get("is_read_only", false)) \
			or not bool(enumeration_result.get("is_junction", false)):
		return {"valid": false, "reason": "lane_pair_enumeration_result_is_invalid_or_not_a_junction"}
	if not bool(local_constraint_result.get("valid", false)) \
			or not bool(local_constraint_result.get("is_read_only", false)):
		return {"valid": false, "reason": "step_7b_b1_constraint_result_is_invalid_or_not_read_only"}

	var node_id: int = int(placement_result.get("node_id", -1))
	if node_id < 0 or int(enumeration_result.get("node_id", -1)) != node_id \
			or int(local_constraint_result.get("node_id", -1)) != node_id:
		return {"valid": false, "reason": "placement_enumeration_and_local_constraint_node_ids_do_not_match"}
	if typeof(options.get("adjacent_pair_scan_complete", null)) != TYPE_BOOL \
			or not bool(options.get("adjacent_pair_scan_complete", false)):
		return {"valid": false, "reason": "complete_step_7b_b2_adjacent_pair_scan_is_required"}
	if not _is_finite_float(float(placement_result.get("tangent_extension_m", NAN))) \
			or float(placement_result.get("tangent_extension_m", 0.0)) <= VECTOR_EPSILON:
		return {"valid": false, "reason": "placement_result_has_no_valid_tangent_extension"}

	var enumerated_values: Variant = enumeration_result.get("approaches", null)
	var placement_values: Variant = placement_result.get("approach_results", null)
	var local_values: Variant = local_constraint_result.get("approach_results", null)
	if typeof(enumerated_values) != TYPE_ARRAY or typeof(placement_values) != TYPE_ARRAY \
			or typeof(local_values) != TYPE_ARRAY:
		return {"valid": false, "reason": "approach_result_arrays_are_missing_or_invalid"}

	var enumerated_by_id: Dictionary = {}
	for value in enumerated_values:
		if not (value is Dictionary):
			return {"valid": false, "reason": "enumeration_contains_a_non_dictionary_approach"}
		var approach: Dictionary = value
		var approach_id: String = str(approach.get("approach_id", ""))
		if approach_id.is_empty() or enumerated_by_id.has(approach_id):
			return {"valid": false, "reason": "enumeration_has_an_empty_or_duplicate_approach_id"}
		enumerated_by_id[approach_id] = approach

	if placement_values.size() != enumerated_by_id.size():
		return {"valid": false, "reason": "placement_and_enumeration_approach_counts_do_not_match"}
	var placement_ids: Dictionary = {}
	var placement_by_id: Dictionary = {}
	for value in placement_values:
		if not (value is Dictionary):
			return {"valid": false, "reason": "placement_contains_a_non_dictionary_approach"}
		var approach: Dictionary = value
		var approach_id: String = str(approach.get("approach_id", ""))
		var placement_status: String = str(approach.get("placement_status", ""))
		if approach_id.is_empty() or placement_ids.has(approach_id) \
				or not enumerated_by_id.has(approach_id):
			return {"valid": false, "reason": "placement_has_an_empty_duplicate_or_unknown_approach_id"}
		if not bool(approach.get("is_read_only", false)):
			return {"valid": false, "reason": "placement_approach_record_is_not_read_only"}
		if placement_status not in ["placed", "no_reference", "rejected"]:
			return {"valid": false, "reason": "placement_approach_has_an_unknown_status"}
		placement_ids[approach_id] = true
		placement_by_id[approach_id] = approach

	var local_by_id: Dictionary = {}
	for value in local_values:
		if not (value is Dictionary):
			return {"valid": false, "reason": "local_constraint_result_contains_a_non_dictionary_approach"}
		var approach: Dictionary = value
		var approach_id: String = str(approach.get("approach_id", ""))
		if approach_id.is_empty() or local_by_id.has(approach_id) or not placement_ids.has(approach_id):
			return {"valid": false, "reason": "local_constraint_result_has_an_empty_duplicate_or_unknown_approach_id"}
		local_by_id[approach_id] = approach
	if local_by_id.size() != placement_ids.size():
		return {"valid": false, "reason": "local_constraint_and_placement_approach_counts_do_not_match"}

	for placement_value in placement_values:
		var placed_approach: Dictionary = placement_value
		var approach_id: String = str(placed_approach["approach_id"])
		var local_check: Dictionary = local_by_id[approach_id]
		var placement_status: String = str(placed_approach.get("placement_status", ""))
		if not bool(local_check.get("is_read_only", false)):
			return {"valid": false, "reason": "step_7b_b1_approach_record_is_not_read_only"}
		if placement_status == "placed":
			if str(local_check.get("placement_status", "")) != "placed" \
					or str(local_check.get("constraint_status", "")) not in ["accepted", "rejected"] \
					or not _is_numeric_finite(local_check.get("boundary_station_m", null)) \
					or absf(float(local_check.get("boundary_station_m", NAN)) \
						- float(placed_approach.get("boundary_station_m", NAN))) > STATION_TOLERANCE_M:
				return {"valid": false, "reason": "step_7b_b1_constraint_snapshot_does_not_match_boundary_placement"}
		else:
			if str(local_check.get("placement_status", "")) != placement_status \
					or str(local_check.get("constraint_status", "")) != "not_evaluated":
				return {"valid": false, "reason": "unplaced_approach_has_an_inconsistent_step_7b_b1_status"}

	var adjacent_check: Dictionary = _collect_adjacent_clearance_failures(
		adjacent_clearance_results, node_id, placement_by_id)
	if not bool(adjacent_check.get("valid", false)):
		return adjacent_check
	return {
		"valid": true,
		"node_id": node_id,
		"enumerated_by_id": enumerated_by_id,
		"local_by_id": local_by_id,
		"adjacent_failures_by_id": adjacent_check["failures_by_id"],
		"adjacent_accepted_counts_by_id": adjacent_check["accepted_counts_by_id"],
	}


static func _collect_adjacent_clearance_failures(
		results: Array,
		node_id: int,
		placement_by_id: Dictionary) -> Dictionary:
	var failures_by_id: Dictionary = {}
	var accepted_counts_by_id: Dictionary = {}
	var seen_other_node_ids: Dictionary = {}
	for approach_id_value in placement_by_id.keys():
		failures_by_id[str(approach_id_value)] = []
		accepted_counts_by_id[str(approach_id_value)] = 0
	for result_value in results:
		if not (result_value is Dictionary):
			return {"valid": false, "reason": "adjacent_clearance_results_contains_a_non_dictionary"}
		var result: Dictionary = result_value
		if not bool(result.get("valid", false)) or not bool(result.get("is_read_only", false)):
			return {"valid": false, "reason": "adjacent_clearance_result_is_invalid_or_not_read_only"}
		var node_a: int = int(result.get("node_id_a", -1))
		var node_b: int = int(result.get("node_id_b", -1))
		if node_a < 0 or node_b < 0 or node_a == node_b \
				or (node_a != node_id and node_b != node_id):
			return {"valid": false, "reason": "adjacent_clearance_result_does_not_reference_this_junction_and_a_distinct_node"}
		var current_is_a: bool = node_a == node_id
		var other_node_id: int = node_b if current_is_a else node_a
		if seen_other_node_ids.has(other_node_id):
			return {"valid": false, "reason": "adjacent_clearance_results_contain_a_duplicate_neighbour_node"}
		seen_other_node_ids[other_node_id] = true
		var result_status: String = str(result.get("status", ""))
		if result_status not in ["no_shared_approach_chains", "pair_matching_failed", \
				"partially_evaluated", "insufficient_clearance_or_pair_validation_failed", "clearance_accepted"]:
			return {"valid": false, "reason": "adjacent_clearance_result_has_an_unknown_status"}
		var pair_values: Variant = result.get("pair_results", null)
		if typeof(pair_values) != TYPE_ARRAY:
			return {"valid": false, "reason": "adjacent_clearance_result_has_no_pair_results_array"}
		var pair_results: Array = pair_values
		if result_status == "no_shared_approach_chains" and not pair_results.is_empty():
			return {"valid": false, "reason": "no_shared_chain_result_contains_pair_diagnostics"}
		if result_status == "pair_matching_failed" and pair_results.is_empty():
			return {"valid": false, "reason": "adjacent_pair_matching_failed_without_attributable_pair_diagnostics"}
		for pair_value in pair_results:
			if not (pair_value is Dictionary):
				return {"valid": false, "reason": "adjacent_clearance_result_contains_a_non_dictionary_pair"}
			var pair: Dictionary = pair_value
			if not bool(pair.get("is_read_only", false)):
				return {"valid": false, "reason": "adjacent_clearance_pair_record_is_not_read_only"}
			var current_approach_id: String = str(pair.get(
				"approach_id_a" if current_is_a else "approach_id_b", ""))
			if (pair.has("node_id_a") and int(pair["node_id_a"]) != node_a) \
					or (pair.has("node_id_b") and int(pair["node_id_b"]) != node_b):
				return {"valid": false, "reason": "adjacent_clearance_pair_node_identity_is_stale"}
			var evaluation_status: String = str(pair.get("evaluation_status", ""))
			if evaluation_status not in ["accepted", "rejected", "not_evaluated"]:
				return {"valid": false, "reason": "adjacent_clearance_pair_has_an_unknown_evaluation_status"}
			if current_approach_id.is_empty():
				var other_approach_id: String = str(pair.get(
					"approach_id_b" if current_is_a else "approach_id_a", ""))
				if other_approach_id.is_empty():
					return {"valid": false, "reason": "adjacent_clearance_pair_has_no_approach_identity_on_either_side"}
				# A B2 pair-match rejection can describe an approach on the other
				# junction while carrying zero or more possible reverse approaches
				# for this junction. Empty candidates mean this side has no implicated
				# local approach; non-empty candidates must be attributed explicitly.
				if not pair.has("candidate_reverse_approach_ids"):
					return {"valid": false, "reason": "adjacent_clearance_pair_has_no_approach_identity_for_this_junction"}
				if evaluation_status != "rejected":
					return {"valid": false, "reason": "one_sided_adjacent_pair_identity_requires_a_rejected_match_record"}
				var candidate_reverse_value: Variant = pair.get("candidate_reverse_approach_ids", null)
				if typeof(candidate_reverse_value) != TYPE_ARRAY:
					return {"valid": false, "reason": "adjacent_clearance_reverse_candidate_ids_are_invalid"}
				var candidate_reverse_ids: Array = candidate_reverse_value
				var seen_candidate_ids: Dictionary = {}
				for candidate_id_value in candidate_reverse_ids:
					var candidate_id: String = str(candidate_id_value)
					if candidate_id.is_empty() or seen_candidate_ids.has(candidate_id):
						return {"valid": false, "reason": "adjacent_clearance_reverse_candidate_id_is_empty_or_duplicated"}
					if not placement_by_id.has(candidate_id):
						return {"valid": false, "reason": "adjacent_clearance_result_references_an_unknown_approach"}
					seen_candidate_ids[candidate_id] = true
					var candidate_failures: Array = failures_by_id[candidate_id]
					candidate_failures.append({
						"other_node_id": other_node_id,
						"evaluation_status": "rejected",
						"reason": str(pair.get("reason", "adjacent_clearance_reverse_path_match_rejected")),
						"attribution": "candidate_reverse_approach_ids",
					})
					failures_by_id[candidate_id] = candidate_failures
				continue
			if not placement_by_id.has(current_approach_id):
				return {"valid": false, "reason": "adjacent_clearance_result_references_an_unknown_approach"}
			if evaluation_status == "accepted":
				var placement: Dictionary = placement_by_id[current_approach_id]
				var current_station_key: String = "boundary_station_a_m" if current_is_a else "boundary_station_b_m"
				if str(placement.get("placement_status", "")) != "placed" \
						or not _is_numeric_finite(pair.get(current_station_key, null)) \
						or not _is_numeric_finite(placement.get("boundary_station_m", null)) \
						or absf(float(pair.get(current_station_key, NAN)) \
							- float(placement.get("boundary_station_m", NAN))) > STATION_TOLERANCE_M:
					return {"valid": false, "reason": "adjacent_clearance_station_snapshot_does_not_match_boundary_placement"}
				accepted_counts_by_id[current_approach_id] = int(accepted_counts_by_id[current_approach_id]) + 1
			else:
				var approach_failures: Array = failures_by_id[current_approach_id]
				approach_failures.append({
					"other_node_id": node_b if current_is_a else node_a,
					"evaluation_status": evaluation_status,
					"reason": str(pair.get("reason", "adjacent_clearance_not_accepted")),
				})
				failures_by_id[current_approach_id] = approach_failures
	return {
		"valid": true,
		"failures_by_id": failures_by_id,
		"accepted_counts_by_id": accepted_counts_by_id,
	}


static func _build_approach_cross_section(
		placement: Dictionary,
		enumerated_approach: Dictionary,
		tangent_extension_m: float) -> Dictionary:
	var approach_id: String = str(placement.get("approach_id", ""))
	var boundary_station_value: Variant = placement.get("boundary_station_m", null)
	if not _is_numeric_finite(boundary_station_value):
		return {"valid": false, "reason": "boundary_station_is_not_finite"}
	var boundary_station_m: float = float(boundary_station_value)
	if boundary_station_m < -tangent_extension_m - STATION_TOLERANCE_M:
		return {"valid": false, "reason": "boundary_station_exceeds_finite_inward_tangent_extension"}

	var path_value: Variant = enumerated_approach.get("path", null)
	if not (path_value is VirtualRoadPath) or not is_instance_valid(path_value):
		return {"valid": false, "reason": "enumerated_virtual_road_path_is_invalid"}
	var path: VirtualRoadPath = path_value
	if not path.is_valid:
		return {"valid": false, "reason": "enumerated_virtual_road_path_is_not_valid"}
	var entries: Array[Dictionary] = path.get_entries()
	if entries.is_empty():
		return {"valid": false, "reason": "enumerated_virtual_road_path_has_no_entries"}
	var path_snapshot_check: Dictionary = _validate_path_entry_snapshot(entries, path)
	if not bool(path_snapshot_check.get("valid", false)):
		return path_snapshot_check
	if not _is_finite_float(path.total_length) or path.total_length <= VECTOR_EPSILON:
		return {"valid": false, "reason": "enumerated_virtual_road_path_length_is_invalid"}
	var physical_segment_value: Variant = enumerated_approach.get("segment", null)
	if not (physical_segment_value is RoadSegment) or not is_instance_valid(physical_segment_value):
		return {"valid": false, "reason": "enumerated_physical_approach_segment_is_invalid"}
	var physical_segment: RoadSegment = physical_segment_value
	var endpoint_is_start: bool = bool(enumerated_approach.get("endpoint_is_start", false))
	if entries[0].get("segment") != physical_segment \
			or bool(entries[0].get("from_is_start", false)) != endpoint_is_start \
			or int(enumerated_approach.get("segment_uid", -1)) != physical_segment.uid:
		return {"valid": false, "reason": "virtual_path_origin_does_not_match_physical_approach_identity"}
	var physical_port_value: Variant = enumerated_approach.get("physical_port", null)
	var outward_value: Variant = enumerated_approach.get("outward_tangent", null)
	if typeof(physical_port_value) != TYPE_VECTOR3 or typeof(outward_value) != TYPE_VECTOR3 \
			or not _is_finite_vector3(Vector3(physical_port_value)) \
			or not _is_finite_vector3(Vector3(outward_value)) \
			or Vector3(outward_value).length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
		return {"valid": false, "reason": "enumerated_physical_port_or_outward_tangent_is_invalid"}
	var expected_physical_port: Vector3 = physical_segment.get_endpoint_position(endpoint_is_start)
	var expected_outward_tangent: Vector3 = physical_segment.get_endpoint_outward_tangent(endpoint_is_start)
	if not _is_finite_vector3(expected_physical_port) \
			or not _is_finite_vector3(expected_outward_tangent) \
			or expected_physical_port.distance_to(Vector3(physical_port_value)) > POSITION_TOLERANCE_M \
			or expected_outward_tangent.normalized().dot(Vector3(outward_value).normalized()) < TANGENT_DOT_MINIMUM:
		return {"valid": false, "reason": "enumerated_physical_port_snapshot_is_stale"}
	var port_sample: Dictionary = path.sample_at_distance(0.0)
	if not bool(port_sample.get("valid", false)):
		return {"valid": false, "reason": "virtual_path_origin_sample_is_invalid"}
	var port_sample_position: Vector3 = Vector3(port_sample.get("position", Vector3.ZERO))
	var port_sample_tangent: Vector3 = Vector3(port_sample.get("tangent", Vector3.ZERO))
	if not _is_finite_vector3(port_sample_position) or not _is_finite_vector3(port_sample_tangent) \
			or port_sample_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON \
			or port_sample_position.distance_to(Vector3(physical_port_value)) > POSITION_TOLERANCE_M \
			or port_sample_tangent.normalized().dot(Vector3(outward_value).normalized()) < TANGENT_DOT_MINIMUM:
		return {"valid": false, "reason": "virtual_path_origin_does_not_match_physical_port_or_outward_tangent"}
	var enumerated_path_length: Variant = enumerated_approach.get("path_total_length_m", null)
	if not _is_numeric_finite(enumerated_path_length) \
			or absf(float(enumerated_path_length) - path.total_length) > STATION_TOLERANCE_M:
		return {"valid": false, "reason": "enumerated_virtual_path_length_snapshot_is_stale"}
	if boundary_station_m > path.total_length + STATION_TOLERANCE_M:
		return {"valid": false, "reason": "boundary_station_exceeds_virtual_road_path"}

	var expected_position: Vector3
	var expected_tangent: Vector3
	var boundary_segment: RoadSegment
	var segment_from_is_start: bool
	var sample_source: String
	var span_index: int = -1
	var curve_t: float = NAN
	var segment_distance_m: float = NAN
	var path_entry_index: int = -1
	if boundary_station_m < -STATION_TOLERANCE_M:
		var first_entry: Dictionary = entries[0]
		var first_segment_value: Variant = first_entry.get("segment", null)
		if not (first_segment_value is RoadSegment) or not is_instance_valid(first_segment_value):
			return {"valid": false, "reason": "first_virtual_path_segment_is_invalid"}
		boundary_segment = first_segment_value
		segment_from_is_start = bool(enumerated_approach.get("endpoint_is_start", false))
		if bool(first_entry.get("from_is_start", false)) != segment_from_is_start:
			return {"valid": false, "reason": "negative_station_path_direction_does_not_match_physical_port"}
		var outward_tangent: Vector3 = Vector3(outward_value).normalized()
		if outward_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON \
				or not _is_finite_vector3(outward_tangent):
			return {"valid": false, "reason": "physical_port_outward_tangent_is_degenerate_or_not_finite"}
		if boundary_segment.curve == null or boundary_segment.curve.point_count < 2:
			return {"valid": false, "reason": "physical_port_segment_curve_is_invalid"}
		expected_position = Vector3(physical_port_value) + outward_tangent * boundary_station_m
		expected_tangent = outward_tangent
		sample_source = "finite_inward_tangent_extension"
		path_entry_index = -1
		span_index = 0 if segment_from_is_start else boundary_segment.curve.point_count - 2
		curve_t = 0.0 if segment_from_is_start else 1.0
		# This boundary is on a mathematical tangent extension, not on the source curve.
		segment_distance_m = NAN
	else:
		var safe_station: float = clampf(boundary_station_m, 0.0, path.total_length)
		var sample: Dictionary = path.sample_at_distance(safe_station)
		if not bool(sample.get("valid", false)):
			return {"valid": false, "reason": "virtual_path_sample_failed:%s" % str(sample.get("reason", "unknown"))}
		expected_position = Vector3(sample.get("position", Vector3.ZERO))
		expected_tangent = Vector3(sample.get("tangent", Vector3.ZERO))
		var segment_value: Variant = sample.get("segment", null)
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			return {"valid": false, "reason": "sampled_boundary_segment_is_invalid"}
		boundary_segment = segment_value
		segment_from_is_start = bool(sample.get("segment_from_is_start", false))
		sample_source = "virtual_road_path"
		span_index = int(sample.get("span_index", -1))
		curve_t = float(sample.get("t", NAN))
		segment_distance_m = float(sample.get("segment_distance", NAN))
		path_entry_index = _find_path_entry_index(entries, boundary_segment, safe_station)
		if path_entry_index < 0:
			return {"valid": false, "reason": "sampled_segment_is_not_in_virtual_path"}

	if not _is_finite_vector3(expected_position) or not _is_finite_vector3(expected_tangent):
		return {"valid": false, "reason": "source_boundary_position_or_tangent_is_not_finite"}
	var placement_position_value: Variant = placement.get("boundary_position", null)
	var placement_tangent_value: Variant = placement.get("path_tangent", null)
	if typeof(placement_position_value) != TYPE_VECTOR3 or typeof(placement_tangent_value) != TYPE_VECTOR3:
		return {"valid": false, "reason": "placement_boundary_position_or_tangent_is_missing"}
	var placement_position: Vector3 = Vector3(placement_position_value)
	var placement_tangent: Vector3 = Vector3(placement_tangent_value)
	if not _is_finite_vector3(placement_position) or not _is_finite_vector3(placement_tangent):
		return {"valid": false, "reason": "placement_boundary_position_or_tangent_is_not_finite"}
	if placement_position.distance_to(expected_position) > POSITION_TOLERANCE_M:
		return {"valid": false, "reason": "placement_boundary_position_does_not_match_source_path_sample"}
	if expected_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON \
			or placement_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
		return {"valid": false, "reason": "boundary_tangent_is_degenerate"}
	expected_tangent = expected_tangent.normalized()
	placement_tangent = placement_tangent.normalized()
	if expected_tangent.dot(placement_tangent) < TANGENT_DOT_MINIMUM:
		return {"valid": false, "reason": "placement_boundary_tangent_does_not_match_source_path"}
	if boundary_segment.curve == null or span_index < 0 \
			or span_index >= boundary_segment.curve.point_count - 1 \
			or not _is_finite_float(curve_t) or curve_t < -0.0001 or curve_t > 1.0001:
		return {"valid": false, "reason": "source_boundary_bezier_parameter_is_invalid"}
	if placement.get("boundary_segment") != boundary_segment \
			or int(placement.get("boundary_segment_uid", -1)) != boundary_segment.uid:
		return {"valid": false, "reason": "placement_boundary_segment_identity_is_stale"}
	if str(placement.get("sample_source", "")) != sample_source:
		return {"valid": false, "reason": "placement_boundary_sample_source_does_not_match_station"}
	if int(placement.get("boundary_path_entry_index", -999)) != path_entry_index \
			or int(placement.get("boundary_span_index", -999)) != span_index \
			or not _is_numeric_finite(placement.get("boundary_curve_t", null)) \
			or absf(float(placement.get("boundary_curve_t", NAN)) - curve_t) > 0.0001:
		return {"valid": false, "reason": "placement_boundary_curve_metadata_does_not_match_source_path"}
	var recorded_segment_station: Variant = placement.get("boundary_segment_station_m", null)
	if is_nan(segment_distance_m):
		if typeof(recorded_segment_station) != TYPE_FLOAT or not is_nan(float(recorded_segment_station)):
			return {"valid": false, "reason": "tangent_extension_must_not_claim_a_native_curve_station"}
	else:
		if not _is_numeric_finite(recorded_segment_station) \
				or absf(float(recorded_segment_station) - segment_distance_m) > STATION_TOLERANCE_M:
			return {"valid": false, "reason": "placement_boundary_segment_station_does_not_match_source_path"}
	if boundary_segment.curve == null or boundary_segment.road_type == null:
		return {"valid": false, "reason": "boundary_segment_has_no_curve_or_road_type"}

	var road_type: RoadType = boundary_segment.road_type
	var layout: LaneLayout = road_type.layout()
	var lane_count: int = road_type.lane_count()
	var lane_width_m: float = road_type.lane_width
	var road_width_m: float = road_type.total_width()
	if placement.get("road_type") != road_type \
			or not _is_numeric_finite(placement.get("road_width_m", null)) \
			or absf(float(placement.get("road_width_m", NAN)) - road_width_m) > OFFSET_TOLERANCE_M \
			or int(placement.get("lane_count", -1)) != lane_count:
		return {"valid": false, "reason": "placement_boundary_road_profile_snapshot_is_stale"}
	if lane_count <= 0 or layout.size() != lane_count \
			or not _is_finite_float(lane_width_m) or lane_width_m <= VECTOR_EPSILON \
			or not _is_finite_float(road_width_m) \
			or absf(road_width_m - lane_count * lane_width_m) > OFFSET_TOLERANCE_M:
		return {"valid": false, "reason": "boundary_road_type_lane_geometry_is_invalid"}

	var horizontal_tangent := Vector3(expected_tangent.x, 0.0, expected_tangent.z)
	if horizontal_tangent.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
		return {"valid": false, "reason": "boundary_tangent_has_no_horizontal_component"}
	horizontal_tangent = horizontal_tangent.normalized()
	var right_vector: Vector3 = horizontal_tangent.cross(Vector3.UP)
	if right_vector.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
		return {"valid": false, "reason": "boundary_right_vector_is_degenerate"}
	right_vector = right_vector.normalized()
	var up_vector: Vector3 = right_vector.cross(expected_tangent).normalized()
	if up_vector.length_squared() <= VECTOR_EPSILON * VECTOR_EPSILON:
		return {"valid": false, "reason": "boundary_cross_section_up_vector_is_degenerate"}
	var orientation_basis := Basis(right_vector, up_vector, -expected_tangent)
	if not _is_finite_float(orientation_basis.determinant()) \
			or absf(orientation_basis.determinant() - 1.0) > 0.001:
		return {"valid": false, "reason": "boundary_cross_section_orientation_basis_is_not_orthonormal"}

	var lanes_value: Variant = enumerated_approach.get("lanes", null)
	if typeof(lanes_value) != TYPE_ARRAY or lanes_value.size() != lane_count:
		return {"valid": false, "reason": "enumerated_approach_lane_count_does_not_match_boundary_road_profile"}
	var lane_records: Array[Dictionary] = []
	var seen_path_lane_indices: Dictionary = {}
	var seen_source_lane_indices: Dictionary = {}
	var seen_lane_ids: Dictionary = {}
	var half_lane_width_m: float = lane_width_m * 0.5
	for lane_value in lanes_value:
		if not (lane_value is Dictionary):
			return {"valid": false, "reason": "enumerated_approach_contains_a_non_dictionary_lane"}
		var lane: Dictionary = lane_value
		var lane_id: String = str(lane.get("lane_id", ""))
		var path_lane_index: int = int(lane.get("path_lane_index", -1))
		if lane_id.is_empty() or seen_lane_ids.has(lane_id) \
				or str(lane.get("approach_id", "")) != approach_id \
				or path_lane_index < 0 or path_lane_index >= lane_count \
				or seen_path_lane_indices.has(path_lane_index):
			return {"valid": false, "reason": "enumerated_lane_identity_or_path_index_is_invalid"}
		seen_path_lane_indices[path_lane_index] = true
		seen_lane_ids[lane_id] = true
		var boundary_lane_entry_index: int = 0 if path_entry_index < 0 else path_entry_index
		var lane_path_check: Dictionary = _validate_lane_path_segment_snapshots(
			lane, entries, path_lane_index, lane_count, boundary_lane_entry_index)
		if not bool(lane_path_check.get("valid", false)):
			return lane_path_check
		var matching_segment_record: Dictionary = lane_path_check["boundary_segment_record"]
		var source_lane_index: int = int(matching_segment_record["source_lane_index"])
		if source_lane_index < 0 or source_lane_index >= lane_count \
				or seen_source_lane_indices.has(source_lane_index):
			return {"valid": false, "reason": "source_lane_index_is_invalid_or_duplicated"}
		seen_source_lane_indices[source_lane_index] = true
		var source_lane_direction: String = str(matching_segment_record["source_lane_direction"])
		var path_lane_direction: String = str(matching_segment_record["path_lane_direction"])
		var native_offset_m: float = float(matching_segment_record["native_lateral_offset_m"])
		var path_offset_m: float = float(matching_segment_record["path_lateral_offset_m"])

		var left_offset_m: float = path_offset_m - half_lane_width_m
		var right_offset_m: float = path_offset_m + half_lane_width_m
		lane_records.append({
			"lane_id": lane_id,
			"approach_id": approach_id,
			"path_lane_index": path_lane_index,
			"source_lane_index": source_lane_index,
			"source_lane_direction": source_lane_direction,
			"path_lane_direction": path_lane_direction,
			"movement_role": str(lane.get("movement_role", "")),
			"native_lateral_offset_m": native_offset_m,
			"path_lateral_offset_m": path_offset_m,
			"left_edge_offset_m": left_offset_m,
			"right_edge_offset_m": right_offset_m,
			"center_position": expected_position + right_vector * path_offset_m,
			"left_edge_position": expected_position + right_vector * left_offset_m,
			"right_edge_position": expected_position + right_vector * right_offset_m,
		})

	if seen_path_lane_indices.size() != lane_count or seen_source_lane_indices.size() != lane_count:
		return {"valid": false, "reason": "lane_index_mapping_does_not_cover_the_boundary_road_profile"}
	var sorted_lanes: Array[Dictionary] = lane_records.duplicate()
	sorted_lanes.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		return float(a["left_edge_offset_m"]) < float(b["left_edge_offset_m"]))

	var half_road_width_m: float = road_width_m * 0.5
	var expected_next_edge_m: float = -half_road_width_m
	for lane_record in sorted_lanes:
		var left_edge_m: float = float(lane_record["left_edge_offset_m"])
		var right_edge_m: float = float(lane_record["right_edge_offset_m"])
		if left_edge_m < -half_road_width_m - OFFSET_TOLERANCE_M \
				or right_edge_m > half_road_width_m + OFFSET_TOLERANCE_M:
			return {"valid": false, "reason": "lane_edge_exceeds_road_cross_section_width"}
		if absf(left_edge_m - expected_next_edge_m) > OFFSET_TOLERANCE_M:
			return {"valid": false, "reason": "lane_edges_do_not_form_a_contiguous_ordered_cross_section"}
		expected_next_edge_m = right_edge_m
	if absf(expected_next_edge_m - half_road_width_m) > OFFSET_TOLERANCE_M:
		return {"valid": false, "reason": "outer_lane_edge_does_not_match_road_edge"}

	var edge_offsets: Array[float] = [-half_road_width_m, half_road_width_m]
	for lane_record in lane_records:
		edge_offsets.append(float(lane_record["left_edge_offset_m"]))
		edge_offsets.append(float(lane_record["right_edge_offset_m"]))
	edge_offsets.sort()
	var unique_edge_offsets: Array[float] = []
	for edge_offset in edge_offsets:
		if unique_edge_offsets.is_empty() \
				or absf(edge_offset - unique_edge_offsets[unique_edge_offsets.size() - 1]) > OFFSET_TOLERANCE_M:
			unique_edge_offsets.append(edge_offset)

	var cross_section_edges: Array[Dictionary] = []
	for edge_index in range(unique_edge_offsets.size()):
		var edge_offset_m: float = unique_edge_offsets[edge_index]
		var adjacent_lane_ids: Array[String] = []
		for lane_record in lane_records:
			if absf(float(lane_record["left_edge_offset_m"]) - edge_offset_m) <= OFFSET_TOLERANCE_M \
					or absf(float(lane_record["right_edge_offset_m"]) - edge_offset_m) <= OFFSET_TOLERANCE_M:
				adjacent_lane_ids.append(str(lane_record["lane_id"]))
		var is_outer_edge: bool = absf(absf(edge_offset_m) - half_road_width_m) <= OFFSET_TOLERANCE_M
		var position: Vector3 = expected_position + right_vector * edge_offset_m
		cross_section_edges.append({
			"edge_index": edge_index,
			"offset_m": edge_offset_m,
			"position": position,
			"edge_role": "road_outer_edge" if is_outer_edge else "lane_boundary",
			"adjacent_lane_ids": adjacent_lane_ids,
		})

	var horizontal_speed: float = Vector2(expected_tangent.x, expected_tangent.z).length()
	if horizontal_speed <= VECTOR_EPSILON:
		return {"valid": false, "reason": "boundary_grade_is_undefined"}
	var grade_rise_per_run: float = expected_tangent.y / horizontal_speed
	var grade_percent: float = grade_rise_per_run * 100.0
	var grade_angle_deg: float = rad_to_deg(atan(grade_rise_per_run))
	var road_left_edge_position: Vector3 = expected_position - right_vector * half_road_width_m
	var road_right_edge_position: Vector3 = expected_position + right_vector * half_road_width_m
	return {
		"valid": true,
		"approach_id": approach_id,
		"cross_section_status": "built",
		"boundary_station_m": boundary_station_m,
		"boundary_position": expected_position,
		"centerline_position": expected_position,
		"path_tangent": expected_tangent,
		"horizontal_tangent": horizontal_tangent,
		"right_vector": right_vector,
		"up_vector": up_vector,
		"orientation_basis": orientation_basis,
		"grade_rise_per_run": grade_rise_per_run,
		"grade_percent": grade_percent,
		"grade_angle_deg": grade_angle_deg,
		"road_type": road_type,
		"boundary_segment": boundary_segment,
		"boundary_segment_uid": boundary_segment.uid,
		"boundary_path_entry_index": path_entry_index,
		"boundary_span_index": span_index,
		"boundary_curve_t": curve_t,
		"boundary_segment_station_m": segment_distance_m,
		"segment_from_is_start": segment_from_is_start,
		"road_width_m": road_width_m,
		"lane_width_m": lane_width_m,
		"lane_count": lane_count,
		"road_left_edge_offset_m": -half_road_width_m,
		"road_right_edge_offset_m": half_road_width_m,
		"road_left_edge_position": road_left_edge_position,
		"road_right_edge_position": road_right_edge_position,
		"lane_records": lane_records,
		"lateral_edges": cross_section_edges,
		"edge_order_is_valid": true,
		"sample_source": sample_source,
		"local_constraint_status": "accepted",
		"adjacent_clearance_status": "not_applicable",
		"is_read_only": true,
	}


static func _validate_lane_path_segment_snapshots(
		lane: Dictionary,
		entries: Array[Dictionary],
		path_lane_index: int,
		lane_count: int,
		boundary_entry_index: int) -> Dictionary:
	var path_segments_value: Variant = lane.get("path_segments", null)
	if typeof(path_segments_value) != TYPE_ARRAY:
		return {"valid": false, "reason": "lane_path_segment_snapshots_are_missing"}
	var path_segments: Array = path_segments_value
	if path_segments.size() != entries.size() or boundary_entry_index < 0 \
			or boundary_entry_index >= entries.size():
		return {"valid": false, "reason": "lane_path_segment_snapshot_count_does_not_match_virtual_path"}
	var lane_path_direction: String = str(lane.get("path_lane_direction", ""))
	if lane_path_direction not in ["F", "B"]:
		return {"valid": false, "reason": "lane_descriptor_has_an_invalid_path_direction"}
	var expected_role: String = "outgoing" if lane_path_direction == "F" else "incoming"
	if str(lane.get("movement_role", "")) != expected_role:
		return {"valid": false, "reason": "lane_movement_role_does_not_match_path_direction"}
	var selected_record: Dictionary = {}
	for entry_index in range(entries.size()):
		var entry: Dictionary = entries[entry_index]
		var segment_record_value: Variant = path_segments[entry_index]
		if not (segment_record_value is Dictionary):
			return {"valid": false, "reason": "lane_path_contains_a_non_dictionary_segment_record"}
		var segment_record: Dictionary = segment_record_value
		var segment_value: Variant = entry.get("segment", null)
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			return {"valid": false, "reason": "lane_path_entry_has_an_invalid_source_segment"}
		var segment: RoadSegment = segment_value
		if segment.road_type == null or segment.curve == null \
				or segment_record.get("segment") != segment \
				or segment_record.get("curve") != segment.curve \
				or int(segment_record.get("segment_uid", -1)) != segment.uid \
				or bool(segment_record.get("segment_from_is_start", false)) != bool(entry.get("from_is_start", false)):
			return {"valid": false, "reason": "lane_path_segment_identity_or_direction_snapshot_is_stale"}
		var segment_layout: LaneLayout = segment.road_type.layout()
		if segment_layout.size() != lane_count:
			return {"valid": false, "reason": "lane_path_segment_profile_lane_count_changed"}
		var follows_native: bool = bool(entry.get("from_is_start", false))
		var expected_source_index: int = path_lane_index if follows_native \
			else lane_count - 1 - path_lane_index
		var source_lane_index: int = int(segment_record.get("source_lane_index", -1))
		if source_lane_index != expected_source_index:
			return {"valid": false, "reason": "lane_path_source_lane_index_mapping_is_stale"}
		var expected_source_direction: String = segment_layout.lanes[expected_source_index]
		var expected_path_direction: String = expected_source_direction if follows_native \
			else _flip_direction(expected_source_direction)
		if str(segment_record.get("source_lane_direction", "")) != expected_source_direction \
				or str(segment_record.get("path_lane_direction", "")) != expected_path_direction \
				or lane_path_direction != expected_path_direction:
			return {"valid": false, "reason": "lane_path_direction_snapshot_is_stale_or_inconsistent"}
		var expected_native_offset: float = segment.road_type.lane_right_offset(expected_source_index)
		var expected_sign: float = 1.0 if follows_native else -1.0
		var native_offset_value: Variant = segment_record.get("native_lateral_offset_m", null)
		var offset_sign_value: Variant = segment_record.get("native_lateral_offset_sign", null)
		var path_offset_value: Variant = segment_record.get("path_lateral_offset_m", null)
		if not _is_numeric_finite(native_offset_value) \
				or not _is_numeric_finite(offset_sign_value) \
				or not _is_numeric_finite(path_offset_value) \
				or absf(float(native_offset_value) - expected_native_offset) > OFFSET_TOLERANCE_M \
				or absf(float(offset_sign_value) - expected_sign) > OFFSET_TOLERANCE_M \
				or absf(float(path_offset_value) - expected_native_offset * expected_sign) > OFFSET_TOLERANCE_M:
			return {"valid": false, "reason": "lane_path_lateral_offset_snapshot_is_stale_or_inconsistent"}
		var recorded_start_value: Variant = segment_record.get("path_start_distance_m", null)
		var recorded_end_value: Variant = segment_record.get("path_end_distance_m", null)
		var recorded_length_value: Variant = segment_record.get("segment_length_m", null)
		if not _is_numeric_finite(recorded_start_value) \
				or not _is_numeric_finite(recorded_end_value) \
				or not _is_numeric_finite(recorded_length_value) \
				or absf(float(recorded_start_value) - float(entry.get("start_distance", NAN))) > STATION_TOLERANCE_M \
				or absf(float(recorded_end_value) - float(entry.get("end_distance", NAN))) > STATION_TOLERANCE_M \
				or absf(float(recorded_length_value) - float(entry.get("length", NAN))) > POSITION_TOLERANCE_M \
				or int(segment_record.get("span_count", -1)) != segment.curve.point_count - 1:
			return {"valid": false, "reason": "lane_path_station_or_span_snapshot_is_stale"}
		if entry_index == boundary_entry_index:
			selected_record = segment_record
	if selected_record.is_empty():
		return {"valid": false, "reason": "lane_path_has_no_record_for_boundary_source_segment"}
	return {"valid": true, "boundary_segment_record": selected_record}


static func _validate_path_entry_snapshot(
		entries: Array[Dictionary],
		path: VirtualRoadPath) -> Dictionary:
	var expected_start_m: float = 0.0
	var previous_far_node: RoadNode = null
	for entry_index in range(entries.size()):
		var entry: Dictionary = entries[entry_index]
		var segment_value: Variant = entry.get("segment", null)
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			return {"valid": false, "reason": "virtual_path_entry_has_an_invalid_segment"}
		var segment: RoadSegment = segment_value
		if segment.curve == null or segment.curve.point_count < 2 or segment.road_type == null:
			return {"valid": false, "reason": "virtual_path_entry_source_geometry_or_profile_is_invalid"}
		var follows_native: bool = bool(entry.get("from_is_start", false))
		var recorded_length_value: Variant = entry.get("length", null)
		var start_value: Variant = entry.get("start_distance", null)
		var end_value: Variant = entry.get("end_distance", null)
		if not _is_numeric_finite(recorded_length_value) \
				or not _is_numeric_finite(start_value) or not _is_numeric_finite(end_value):
			return {"valid": false, "reason": "virtual_path_entry_has_non_finite_station_data"}
		var recorded_length_m: float = float(recorded_length_value)
		var start_m: float = float(start_value)
		var end_m: float = float(end_value)
		var actual_length_m: float = CurveMath.get_arc_length(segment.curve)
		if not _is_finite_float(actual_length_m) or actual_length_m <= VECTOR_EPSILON \
				or absf(actual_length_m - recorded_length_m) > POSITION_TOLERANCE_M \
				or absf(start_m - expected_start_m) > STATION_TOLERANCE_M \
				or absf(end_m - (start_m + recorded_length_m)) > POSITION_TOLERANCE_M:
			return {"valid": false, "reason": "virtual_path_entry_geometry_or_cumulative_station_snapshot_is_stale"}
		var near_node: RoadNode = segment.start_node if follows_native else segment.end_node
		var far_node: RoadNode = segment.end_node if follows_native else segment.start_node
		if not is_instance_valid(near_node) or not is_instance_valid(far_node):
			return {"valid": false, "reason": "virtual_path_entry_has_a_missing_endpoint_node"}
		if entry_index > 0 and previous_far_node != near_node:
			return {"valid": false, "reason": "virtual_path_entry_chain_is_no_longer_contiguous"}
		previous_far_node = far_node
		expected_start_m = end_m
	if absf(expected_start_m - path.total_length) > POSITION_TOLERANCE_M:
		return {"valid": false, "reason": "virtual_path_total_length_does_not_match_entry_sum"}
	var first_segment_value: Variant = entries[0].get("segment", null)
	if not (first_segment_value is RoadSegment) or not is_instance_valid(first_segment_value):
		return {"valid": false, "reason": "virtual_path_snapshot_has_an_invalid_first_segment"}
	var first_segment: RoadSegment = first_segment_value
	var live_path: VirtualRoadPath = VirtualRoadPath.build(
		first_segment,
		bool(entries[0].get("from_is_start", false)),
		entries.size())
	if live_path == null or not live_path.is_valid:
		return {"valid": false, "reason": "virtual_path_live_chain_can_no_longer_be_rebuilt"}
	var live_entries: Array[Dictionary] = live_path.get_entries()
	if live_entries.size() != entries.size() or live_path.stop_node != path.stop_node \
			or live_path.stop_reason != path.stop_reason:
		return {"valid": false, "reason": "virtual_path_live_chain_does_not_match_snapshot"}
	for entry_index in range(entries.size()):
		var snapshot_entry: Dictionary = entries[entry_index]
		var live_entry: Dictionary = live_entries[entry_index]
		if snapshot_entry.get("segment") != live_entry.get("segment") \
				or bool(snapshot_entry.get("from_is_start", false)) != bool(live_entry.get("from_is_start", false)) \
				or absf(float(snapshot_entry.get("length", NAN)) - float(live_entry.get("length", NAN))) > POSITION_TOLERANCE_M \
				or absf(float(snapshot_entry.get("start_distance", NAN)) - float(live_entry.get("start_distance", NAN))) > STATION_TOLERANCE_M \
				or absf(float(snapshot_entry.get("end_distance", NAN)) - float(live_entry.get("end_distance", NAN))) > STATION_TOLERANCE_M:
			return {"valid": false, "reason": "virtual_path_live_chain_does_not_match_snapshot"}
	return {"valid": true}


static func _find_path_entry_index(
		entries: Array[Dictionary],
		segment: RoadSegment,
		station_m: float) -> int:
	for index in range(entries.size()):
		var entry: Dictionary = entries[index]
		if entry.get("segment") != segment:
			continue
		var start_m: float = float(entry.get("start_distance", NAN))
		var end_m: float = float(entry.get("end_distance", NAN))
		if station_m >= start_m - STATION_TOLERANCE_M \
				and station_m <= end_m + STATION_TOLERANCE_M:
			return index
	return -1


static func _flip_direction(direction: String) -> String:
	if direction == "F":
		return "B"
	if direction == "B":
		return "F"
	return ""


static func _not_evaluated_approach(
		approach_id: String,
		reason: String,
		placement_status: String) -> Dictionary:
	return {
		"approach_id": approach_id,
		"cross_section_status": "not_evaluated",
		"placement_status": placement_status,
		"reason": reason,
		"is_read_only": true,
	}


static func _rejected_approach(
		approach_id: String,
		reason: String,
		extra: Dictionary = {}) -> Dictionary:
	var result: Dictionary = {
		"approach_id": approach_id,
		"cross_section_status": "rejected",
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
		"built_approach_count": 0,
		"rejected_approach_count": 0,
		"not_evaluated_approach_count": 0,
		"ready_for_patch": false,
		"is_read_only": true,
	}


static func _is_numeric_finite(value: Variant) -> bool:
	if typeof(value) != TYPE_INT and typeof(value) != TYPE_FLOAT:
		return false
	return _is_finite_float(float(value))


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)


static func _is_finite_vector3(value: Vector3) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y) and _is_finite_float(value.z)
