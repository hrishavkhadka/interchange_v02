class_name JunctionAdjacentBoundaryClearanceValidator
extends RefCounted

## Read-only Step 7B-B2 comparison of setback boundaries at opposite ends of
## the same continuous VirtualRoadPath chain. Two independently built paths
## must contain the same RoadSegment objects in exact reverse traversal order.
## Only positive boundary stations consume physical road-chain length; a
## negative station lies on the inward tangent inside its junction.

const DISTANCE_TOLERANCE_M: float = 0.01
const STATION_TOLERANCE_M: float = 0.001
const VECTOR_EPSILON: float = 0.000001


## Validates every exact reverse-chain match between two junction snapshots.
## Required options:
## - minimum_adjacent_junction_clearance_m: finite, non-negative minimum
##   usable road length that must remain between the two proposed boundaries.
##
## Each placement result must be paired with the lane-pair enumeration result
## from the same junction. The enumerations provide live node, approach, path,
## and segment identities; placement results provide the two boundary stations.
static func validate_pair(
		placement_a: Dictionary,
		enumeration_a: Dictionary,
		placement_b: Dictionary,
		enumeration_b: Dictionary,
		options: Dictionary = {}) -> Dictionary:
	var snapshot_a: Dictionary = _prepare_snapshot(
		placement_a, enumeration_a, "a")
	if not bool(snapshot_a.get("valid", false)):
		return _invalid_result(str(snapshot_a.get("reason", "junction_a_snapshot_is_invalid")))
	var snapshot_b: Dictionary = _prepare_snapshot(
		placement_b, enumeration_b, "b")
	if not bool(snapshot_b.get("valid", false)):
		return _invalid_result(str(snapshot_b.get("reason", "junction_b_snapshot_is_invalid")))

	var node_a: RoadNode = snapshot_a["node"]
	var node_b: RoadNode = snapshot_b["node"]
	var node_id_a: int = int(snapshot_a["node_id"])
	var node_id_b: int = int(snapshot_b["node_id"])
	if node_a == node_b or node_id_a == node_id_b:
		return _invalid_result("junction_pair_must_contain_two_distinct_nodes")

	var minimum_value: Variant = options.get("minimum_adjacent_junction_clearance_m", null)
	if not _is_numeric_finite(minimum_value):
		return _invalid_result(
			"minimum_adjacent_junction_clearance_m_is_required_and_must_be_finite")
	var minimum_clearance_m: float = float(minimum_value)
	if minimum_clearance_m < 0.0:
		return _invalid_result("minimum_adjacent_junction_clearance_m_must_be_non_negative")

	var approaches_a: Dictionary = snapshot_a["approaches"]
	var approaches_b: Dictionary = snapshot_b["approaches"]
	var placements_a: Dictionary = snapshot_a["placements"]
	var placements_b: Dictionary = snapshot_b["placements"]
	var candidate_ids_a: Array[String] = _approach_ids_reaching_node(approaches_a, node_b)
	var candidate_ids_b: Array[String] = _approach_ids_reaching_node(approaches_b, node_a)
	var reverse_matches_by_a: Dictionary = {}
	var reverse_matches_by_b: Dictionary = {}
	for approach_id_a in candidate_ids_a:
		reverse_matches_by_a[approach_id_a] = []
	for approach_id_b in candidate_ids_b:
		reverse_matches_by_b[approach_id_b] = []
	for approach_id_a in candidate_ids_a:
		var path_a: VirtualRoadPath = approaches_a[approach_id_a]["path"]
		for approach_id_b in candidate_ids_b:
			var path_b: VirtualRoadPath = approaches_b[approach_id_b]["path"]
			var comparison: Dictionary = _compare_reverse_paths(path_a, path_b)
			if bool(comparison.get("valid", false)):
				var a_matches: Array = reverse_matches_by_a[approach_id_a]
				a_matches.append(approach_id_b)
				reverse_matches_by_a[approach_id_a] = a_matches
				var b_matches: Array = reverse_matches_by_b[approach_id_b]
				b_matches.append(approach_id_a)
				reverse_matches_by_b[approach_id_b] = b_matches

	var matched_b_ids: Dictionary = {}
	var pair_results: Array[Dictionary] = []
	var accepted_count: int = 0
	var rejected_count: int = 0
	var not_evaluated_count: int = 0
	var pair_match_rejection_count: int = 0

	for approach_id_a in candidate_ids_a:
		var reverse_ids: Array = reverse_matches_by_a[approach_id_a]
		if reverse_ids.size() != 1:
			var reason: String = "reverse_path_match_not_found"
			if reverse_ids.size() > 1:
				reason = "reverse_path_match_is_ambiguous"
			pair_results.append(_pair_match_rejected(
				approach_id_a, "", reason, _string_array(reverse_ids)))
			pair_match_rejection_count += 1
			rejected_count += 1
			continue

		var approach_id_b: String = str(reverse_ids[0])
		var reverse_a_ids: Array = reverse_matches_by_b[approach_id_b]
		if reverse_a_ids.size() != 1:
			pair_results.append(_pair_match_rejected(
				approach_id_a, approach_id_b,
				"reverse_path_match_is_not_one_to_one", _string_array(reverse_a_ids)))
			pair_match_rejection_count += 1
			rejected_count += 1
			continue
		if matched_b_ids.has(approach_id_b):
			pair_results.append(_pair_match_rejected(
				approach_id_a, approach_id_b,
				"one_opposite_approach_matches_multiple_reverse_paths"))
			pair_match_rejection_count += 1
			rejected_count += 1
			continue
		matched_b_ids[approach_id_b] = true

		var approach_a: Dictionary = approaches_a[approach_id_a]
		var approach_b: Dictionary = approaches_b[approach_id_b]
		var reverse_comparison: Dictionary = _compare_reverse_paths(
			approach_a["path"], approach_b["path"])
		var pair_result: Dictionary = _evaluate_matched_pair(
			approach_id_a,
			approach_id_b,
			placements_a.get(approach_id_a, {}),
			placements_b.get(approach_id_b, {}),
			float(reverse_comparison["chain_length_m"]),
			minimum_clearance_m,
			float(snapshot_a["tangent_extension_m"]),
			float(snapshot_b["tangent_extension_m"]),
			node_id_a,
			node_id_b,
			reverse_comparison["chain_segment_uids"])
		pair_results.append(pair_result)
		match str(pair_result.get("evaluation_status", "")):
			"accepted":
				accepted_count += 1
			"rejected":
				rejected_count += 1
			"not_evaluated":
				not_evaluated_count += 1

	for approach_id_b in candidate_ids_b:
		if matched_b_ids.has(approach_id_b):
			continue
		var reverse_a_ids: Array = reverse_matches_by_b[approach_id_b]
		if reverse_a_ids.size() > 1:
			continue
		var reason_b: String = "reverse_path_match_not_found_from_junction_a"
		if reverse_a_ids.size() == 1:
			reason_b = "reverse_path_match_was_not_accepted_as_one_to_one"
		pair_results.append(_pair_match_rejected(
			"", approach_id_b, reason_b, _string_array(reverse_a_ids)))
		pair_match_rejection_count += 1
		rejected_count += 1

	var evaluated_count: int = accepted_count + maxi(0, rejected_count - pair_match_rejection_count)
	var matched_count: int = evaluated_count + not_evaluated_count
	var status: String = "no_shared_approach_chains"
	if matched_count > 0:
		if not_evaluated_count > 0:
			status = "partially_evaluated"
		elif rejected_count > 0:
			status = "insufficient_clearance_or_pair_validation_failed"
		else:
			status = "clearance_accepted"
	elif pair_match_rejection_count > 0:
		status = "pair_matching_failed"

	var unmatched_a_ids: Array[String] = []
	var unmatched_b_ids: Array[String] = []
	for approach_id in approaches_a:
		if not candidate_ids_a.has(approach_id):
			unmatched_a_ids.append(approach_id)
	for approach_id in approaches_b:
		if not candidate_ids_b.has(approach_id):
			unmatched_b_ids.append(approach_id)

	var all_matched_clearances_accepted: bool = matched_count > 0 \
		and accepted_count == matched_count \
		and not_evaluated_count == 0 \
		and pair_match_rejection_count == 0
	return {
		"valid": true,
		"status": status,
		"node_id_a": node_id_a,
		"node_id_b": node_id_b,
		"minimum_adjacent_junction_clearance_m": minimum_clearance_m,
		"pair_results": pair_results,
		"matched_chain_count": matched_count,
		"evaluated_chain_count": evaluated_count,
		"accepted_chain_count": accepted_count,
		"rejected_chain_count": rejected_count,
		"not_evaluated_chain_count": not_evaluated_count,
		"pair_match_rejection_count": pair_match_rejection_count,
		"unmatched_approach_ids_a": unmatched_a_ids,
		"unmatched_approach_ids_b": unmatched_b_ids,
		"unmatched_approach_count": unmatched_a_ids.size() + unmatched_b_ids.size(),
		"adjacent_junction_separation_evaluated": evaluated_count > 0,
		"all_matched_chain_clearances_accepted": all_matched_clearances_accepted,
		# The B2 spacing check alone does not authorize cross-section construction.
		"ready_for_cross_section": false,
		"is_read_only": true,
	}


static func _prepare_snapshot(
		placement_result: Dictionary,
		enumeration_result: Dictionary,
		label: String) -> Dictionary:
	if not bool(placement_result.get("valid", false)):
		return {"valid": false, "reason": "junction_%s_placement_result_is_invalid" % label}
	if not bool(enumeration_result.get("valid", false)) \
			or not bool(enumeration_result.get("is_read_only", false)) \
			or not bool(enumeration_result.get("is_junction", false)):
		return {"valid": false, "reason": "junction_%s_enumeration_result_is_invalid_or_not_a_read_only_junction" % label}
	if not bool(placement_result.get("is_read_only", false)):
		return {"valid": false, "reason": "junction_%s_placement_result_is_not_read_only" % label}

	var node_id: int = int(enumeration_result.get("node_id", -1))
	if node_id < 0 or int(placement_result.get("node_id", -1)) != node_id:
		return {"valid": false, "reason": "junction_%s_placement_and_enumeration_node_ids_do_not_match" % label}
	var node_value: Variant = enumeration_result.get("node")
	if not (node_value is RoadNode) or not is_instance_valid(node_value):
		return {"valid": false, "reason": "junction_%s_enumeration_node_is_invalid" % label}
	var node: RoadNode = node_value
	if node.id != node_id:
		return {"valid": false, "reason": "junction_%s_enumeration_node_identity_is_stale" % label}

	var enumerated_values: Variant = enumeration_result.get("approaches")
	var placement_values: Variant = placement_result.get("approach_results")
	if typeof(enumerated_values) != TYPE_ARRAY or typeof(placement_values) != TYPE_ARRAY:
		return {"valid": false, "reason": "junction_%s_approach_arrays_are_missing_or_invalid" % label}
	var approaches: Dictionary = {}
	for approach_value in enumerated_values:
		if not (approach_value is Dictionary):
			return {"valid": false, "reason": "junction_%s_enumeration_contains_a_non_dictionary_approach" % label}
		var approach: Dictionary = approach_value
		var approach_id: String = str(approach.get("approach_id", ""))
		if approach_id.is_empty() or approaches.has(approach_id):
			return {"valid": false, "reason": "junction_%s_approach_ids_are_empty_or_duplicated" % label}
		var context: Dictionary = _validate_approach_path(approach, node)
		if not bool(context.get("valid", false)):
			return {"valid": false, "reason": "junction_%s_approach_%s:%s" % [label, approach_id, str(context.get("reason", "invalid_path"))]}
		approaches[approach_id] = context

	if placement_values.size() != approaches.size():
		return {"valid": false, "reason": "junction_%s_placement_and_enumeration_approach_counts_do_not_match" % label}
	var placements: Dictionary = {}
	for placement_value in placement_values:
		if not (placement_value is Dictionary):
			return {"valid": false, "reason": "junction_%s_placement_contains_a_non_dictionary_approach" % label}
		var approach_result: Dictionary = placement_value
		var approach_id: String = str(approach_result.get("approach_id", ""))
		if approach_id.is_empty() or placements.has(approach_id) or not approaches.has(approach_id):
			return {"valid": false, "reason": "junction_%s_placement_approach_identity_is_empty_duplicated_or_unknown" % label}
		placements[approach_id] = approach_result
	var tangent_extension_value: Variant = placement_result.get("tangent_extension_m", null)
	if not _is_numeric_finite(tangent_extension_value) or float(tangent_extension_value) <= VECTOR_EPSILON:
		return {"valid": false, "reason": "junction_%s_tangent_extension_snapshot_is_invalid" % label}
	return {
		"valid": true,
		"node": node,
		"node_id": node_id,
		"tangent_extension_m": float(tangent_extension_value),
		"approaches": approaches,
		"placements": placements,
	}


static func _validate_approach_path(approach: Dictionary, owning_node: RoadNode) -> Dictionary:
	var segment_value: Variant = approach.get("segment")
	if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
		return {"valid": false, "reason": "physical_segment_is_invalid"}
	var segment: RoadSegment = segment_value
	if segment.curve == null or segment.road_type == null:
		return {"valid": false, "reason": "physical_segment_geometry_or_profile_is_invalid"}
	if typeof(approach.get("endpoint_is_start")) != TYPE_BOOL:
		return {"valid": false, "reason": "physical_endpoint_flag_is_not_boolean"}
	var endpoint_is_start: bool = bool(approach["endpoint_is_start"])
	var physical_node: RoadNode = segment.start_node if endpoint_is_start else segment.end_node
	if physical_node != owning_node:
		return {"valid": false, "reason": "physical_approach_does_not_start_at_owning_junction"}
	if int(approach.get("segment_uid", -1)) != segment.uid:
		return {"valid": false, "reason": "physical_segment_uid_is_stale"}
	var path_value: Variant = approach.get("path")
	if not (path_value is VirtualRoadPath) or not is_instance_valid(path_value):
		return {"valid": false, "reason": "virtual_road_path_is_invalid"}
	var path: VirtualRoadPath = path_value
	if not path.is_valid:
		return {"valid": false, "reason": "virtual_road_path_is_not_valid"}
	var entries: Array[Dictionary] = path.get_entries()
	if entries.is_empty():
		return {"valid": false, "reason": "virtual_road_path_has_no_entries"}
	if entries[0].get("segment") != segment \
			or bool(entries[0].get("from_is_start", false)) != endpoint_is_start:
		return {"valid": false, "reason": "virtual_road_path_origin_does_not_match_physical_approach"}

	var expected_start_distance: float = 0.0
	var previous_far_node: RoadNode = owning_node
	for index in range(entries.size()):
		var entry: Dictionary = entries[index]
		var entry_segment_value: Variant = entry.get("segment")
		if not (entry_segment_value is RoadSegment) or not is_instance_valid(entry_segment_value):
			return {"valid": false, "reason": "virtual_road_path_contains_an_invalid_segment"}
		var entry_segment: RoadSegment = entry_segment_value
		var from_is_start: bool = bool(entry.get("from_is_start", false))
		var near_node: RoadNode = entry_segment.start_node if from_is_start else entry_segment.end_node
		var far_node: RoadNode = entry_segment.end_node if from_is_start else entry_segment.start_node
		var length_m: float = float(entry.get("length", NAN))
		var start_m: float = float(entry.get("start_distance", NAN))
		var end_m: float = float(entry.get("end_distance", NAN))
		if near_node != previous_far_node:
			return {"valid": false, "reason": "virtual_road_path_segment_chain_is_disconnected"}
		if not _is_finite_float(length_m) or length_m <= VECTOR_EPSILON \
				or not _is_finite_float(start_m) or not _is_finite_float(end_m) \
				or absf(start_m - expected_start_distance) > DISTANCE_TOLERANCE_M \
				or absf((end_m - start_m) - length_m) > DISTANCE_TOLERANCE_M:
			return {"valid": false, "reason": "virtual_road_path_entry_stations_are_invalid"}
		expected_start_distance = end_m
		previous_far_node = far_node

	var path_length_m: float = path.total_length
	var recorded_path_length_m: float = float(approach.get("path_total_length_m", NAN))
	if not _is_finite_float(path_length_m) or path_length_m <= VECTOR_EPSILON \
			or absf(expected_start_distance - path_length_m) > DISTANCE_TOLERANCE_M \
			or not _is_finite_float(recorded_path_length_m) \
			or absf(recorded_path_length_m - path_length_m) > DISTANCE_TOLERANCE_M:
		return {"valid": false, "reason": "virtual_road_path_total_length_is_invalid_or_stale"}
	if path.stop_node != previous_far_node:
		return {"valid": false, "reason": "virtual_road_path_stop_node_does_not_match_last_segment"}
	return {
		"valid": true,
		"segment": segment,
		"path": path,
		"entries": entries,
		"path_length_m": path_length_m,
	}


static func _approach_ids_reaching_node(approaches: Dictionary, target_node: RoadNode) -> Array[String]:
	var result: Array[String] = []
	for approach_id_value in approaches.keys():
		var approach_id: String = str(approach_id_value)
		var approach: Dictionary = approaches[approach_id]
		var path: VirtualRoadPath = approach["path"]
		if path.stop_node == target_node:
			result.append(approach_id)
	result.sort()
	return result


static func _compare_reverse_paths(path_a: VirtualRoadPath, path_b: VirtualRoadPath) -> Dictionary:
	if not is_instance_valid(path_a) or not is_instance_valid(path_b) \
			or not path_a.is_valid or not path_b.is_valid:
		return {"valid": false, "reason": "one_virtual_path_is_invalid"}
	var entries_a: Array[Dictionary] = path_a.get_entries()
	var entries_b: Array[Dictionary] = path_b.get_entries()
	if entries_a.size() != entries_b.size():
		return {"valid": false, "reason": "reverse_path_entry_counts_do_not_match"}
	var length_a: float = path_a.total_length
	var length_b: float = path_b.total_length
	if not _is_finite_float(length_a) or not _is_finite_float(length_b) \
			or absf(length_a - length_b) > DISTANCE_TOLERANCE_M:
		return {"valid": false, "reason": "reverse_path_total_lengths_do_not_match"}

	var segment_uids: Array[int] = []
	for index in range(entries_a.size()):
		var entry_a: Dictionary = entries_a[index]
		var entry_b: Dictionary = entries_b[entries_b.size() - 1 - index]
		var segment_a: Variant = entry_a.get("segment")
		var segment_b: Variant = entry_b.get("segment")
		if not (segment_a is RoadSegment) or segment_a != segment_b:
			return {"valid": false, "reason": "reverse_path_source_segments_do_not_match"}
		var from_a: bool = bool(entry_a.get("from_is_start", false))
		var from_b: bool = bool(entry_b.get("from_is_start", false))
		if from_a == from_b:
			return {"valid": false, "reason": "reverse_path_source_directions_are_not_opposite"}
		var length_entry_a: float = float(entry_a.get("length", NAN))
		var length_entry_b: float = float(entry_b.get("length", NAN))
		if not _is_finite_float(length_entry_a) or not _is_finite_float(length_entry_b) \
				or absf(length_entry_a - length_entry_b) > DISTANCE_TOLERANCE_M:
			return {"valid": false, "reason": "reverse_path_segment_lengths_do_not_match"}
		var start_a: float = float(entry_a.get("start_distance", NAN))
		var end_a: float = float(entry_a.get("end_distance", NAN))
		var start_b: float = float(entry_b.get("start_distance", NAN))
		var end_b: float = float(entry_b.get("end_distance", NAN))
		if not _is_finite_float(start_a) or not _is_finite_float(end_a) \
				or not _is_finite_float(start_b) or not _is_finite_float(end_b) \
				or absf(start_a - (length_a - end_b)) > DISTANCE_TOLERANCE_M \
				or absf(end_a - (length_a - start_b)) > DISTANCE_TOLERANCE_M:
			return {"valid": false, "reason": "reverse_path_cumulative_stations_do_not_mirror"}
		segment_uids.append(int(segment_a.uid))

	return {
		"valid": true,
		"chain_length_m": (length_a + length_b) * 0.5,
		"chain_segment_uids": segment_uids,
	}


static func _evaluate_matched_pair(
		approach_id_a: String,
		approach_id_b: String,
		placement_a: Dictionary,
		placement_b: Dictionary,
		chain_length_m: float,
		minimum_clearance_m: float,
		tangent_extension_a_m: float,
		tangent_extension_b_m: float,
		node_id_a: int,
		node_id_b: int,
		chain_segment_uids: Array[int]) -> Dictionary:
	var base: Dictionary = {
		"approach_id_a": approach_id_a,
		"approach_id_b": approach_id_b,
		"node_id_a": node_id_a,
		"node_id_b": node_id_b,
		"chain_segment_uids": chain_segment_uids,
		"chain_segment_count": chain_segment_uids.size(),
		"chain_length_m": chain_length_m,
		"minimum_adjacent_junction_clearance_m": minimum_clearance_m,
		"is_read_only": true,
	}
	if str(placement_a.get("placement_status", "")) != "placed" \
			or str(placement_b.get("placement_status", "")) != "placed":
		base["evaluation_status"] = "not_evaluated"
		base["reason"] = "one_or_both_boundary_placements_are_not_available"
		base["placement_status_a"] = str(placement_a.get("placement_status", "missing"))
		base["placement_status_b"] = str(placement_b.get("placement_status", "missing"))
		return base

	var boundary_a: Dictionary = _validate_placed_boundary(
		placement_a, chain_length_m, tangent_extension_a_m, "a")
	if not bool(boundary_a.get("valid", false)):
		base["evaluation_status"] = "rejected"
		base["reason"] = str(boundary_a.get("reason", "junction_a_boundary_is_invalid"))
		return base
	var boundary_b: Dictionary = _validate_placed_boundary(
		placement_b, chain_length_m, tangent_extension_b_m, "b")
	if not bool(boundary_b.get("valid", false)):
		base["evaluation_status"] = "rejected"
		base["reason"] = str(boundary_b.get("reason", "junction_b_boundary_is_invalid"))
		return base

	var station_a_m: float = float(boundary_a["boundary_station_m"])
	var station_b_m: float = float(boundary_b["boundary_station_m"])
	var consumed_a_m: float = clampf(station_a_m, 0.0, chain_length_m)
	var consumed_b_m: float = clampf(station_b_m, 0.0, chain_length_m)
	var raw_usable_m: float = chain_length_m - consumed_a_m - consumed_b_m
	var usable_m: float = maxf(0.0, raw_usable_m)
	var overlap_m: float = maxf(0.0, -raw_usable_m)
	# The 1 cm tolerance applies to the requested minimum, but it must never
	# turn a negative physical gap into an accepted (overlapping) boundary pair.
	var has_no_overlap: bool = raw_usable_m >= 0.0
	var meets_minimum: bool = raw_usable_m >= minimum_clearance_m - DISTANCE_TOLERANCE_M
	var accepted: bool = has_no_overlap and meets_minimum
	base.merge({
		"evaluation_status": "accepted" if accepted else "rejected",
		"reason": "minimum_adjacent_clearance_satisfied" if accepted else "minimum_adjacent_clearance_not_satisfied",
		"boundary_station_a_m": station_a_m,
		"boundary_station_b_m": station_b_m,
		"road_length_consumed_from_a_m": consumed_a_m,
		"road_length_consumed_from_b_m": consumed_b_m,
		"raw_usable_road_length_m": raw_usable_m,
		"usable_road_length_m": usable_m,
		"boundary_overlap_m": overlap_m,
		"remaining_clearance_m": raw_usable_m - minimum_clearance_m,
		"sample_source_a": str(placement_a.get("sample_source", "")),
		"sample_source_b": str(placement_b.get("sample_source", "")),
	}, false)
	return base


static func _validate_placed_boundary(
		placement: Dictionary,
		chain_length_m: float,
		tangent_extension_m: float,
		label: String) -> Dictionary:
	var station_value: Variant = placement.get("boundary_station_m", null)
	var remaining_value: Variant = placement.get("remaining_path_length_m", null)
	if not _is_numeric_finite(station_value) or not _is_numeric_finite(remaining_value):
		return {"valid": false, "reason": "junction_%s_boundary_station_or_remaining_length_is_not_finite" % label}
	var station_m: float = float(station_value)
	var remaining_m: float = float(remaining_value)
	if station_m < -tangent_extension_m - STATION_TOLERANCE_M:
		return {"valid": false, "reason": "junction_%s_boundary_station_exceeds_finite_tangent_extension" % label}
	if station_m > chain_length_m + DISTANCE_TOLERANCE_M:
		return {"valid": false, "reason": "junction_%s_boundary_station_exceeds_shared_chain_length" % label}
	if remaining_m < -DISTANCE_TOLERANCE_M:
		return {"valid": false, "reason": "junction_%s_remaining_path_length_is_negative" % label}
	var expected_remaining_m: float = maxf(0.0, chain_length_m - maxf(0.0, station_m))
	if absf(remaining_m - expected_remaining_m) > DISTANCE_TOLERANCE_M:
		return {"valid": false, "reason": "junction_%s_remaining_path_length_does_not_match_shared_chain" % label}
	if typeof(placement.get("boundary_position")) != TYPE_VECTOR3 \
			or not _is_finite_vector3(Vector3(placement["boundary_position"])):
		return {"valid": false, "reason": "junction_%s_boundary_position_is_invalid" % label}
	return {"valid": true, "boundary_station_m": station_m}


static func _string_array(values: Array) -> Array[String]:
	var result: Array[String] = []
	for value in values:
		result.append(str(value))
	return result


static func _pair_match_rejected(
		approach_id_a: String,
		approach_id_b: String,
		reason: String,
		candidate_reverse_ids: Array[String] = []) -> Dictionary:
	return {
		"approach_id_a": approach_id_a,
		"approach_id_b": approach_id_b,
		"candidate_reverse_approach_ids": candidate_reverse_ids,
		"evaluation_status": "rejected",
		"reason": reason,
		"is_read_only": true,
	}


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"pair_results": [],
		"matched_chain_count": 0,
		"evaluated_chain_count": 0,
		"accepted_chain_count": 0,
		"rejected_chain_count": 0,
		"not_evaluated_chain_count": 0,
		"adjacent_junction_separation_evaluated": false,
		"all_matched_chain_clearances_accepted": false,
		"ready_for_cross_section": false,
		"is_read_only": true,
	}


static func _is_numeric_finite(value: Variant) -> bool:
	if typeof(value) != TYPE_FLOAT and typeof(value) != TYPE_INT:
		return false
	var numeric_value: float = float(value)
	return not is_nan(numeric_value) and not is_inf(numeric_value)


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)


static func _is_finite_vector3(value: Vector3) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y) \
		and _is_finite_float(value.z)
