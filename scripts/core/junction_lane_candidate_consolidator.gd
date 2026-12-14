class_name JunctionLaneCandidateConsolidator
extends RefCounted

## Validates and organizes Step 6B lane-pair geometry candidates without
## selecting a boundary or collapsing distinct lane movements into one point.
## Candidate records remain lane-pair-specific; the only cross-pair grouping
## performed here is by ordered incoming/outgoing physical approach identity.

const DEFAULT_VERTICAL_TOLERANCE_M: float = 5.0
const DEFAULT_METRIC_TOLERANCE_M: float = 0.005
const DEFAULT_SEARCH_BOUND_TOLERANCE_M: float = 0.001
const EPSILON: float = 0.000001
const VALID_CANDIDATE_KINDS = [
	"intersection", "coincident_interval", "closest_approach"]
const VALID_GEOMETRY_PAIR_TYPES = [
	"offset_curve_curve", "offset_curve_tangent", "tangent_tangent"]


## Validates every flattened candidate from Step 6B-B and groups accepted
## records by ordered approach pair. It deliberately does not spatially dedupe
## candidates from different lane pairs: distinct lane movements and repeated
## visits to the same XZ point must remain independently addressable.
## If a non-default vertical_tolerance_m was used by Step 6B-B, pass the same
## value here so the elevation audit uses the same classification threshold.
static func consolidate(
		evaluation_result: Dictionary,
		options: Dictionary = {}) -> Dictionary:
	if not bool(evaluation_result.get("valid", false)):
		return _invalid_result("lane_pair_geometry_evaluation_result_is_invalid")
	if not bool(evaluation_result.get("is_read_only", false)):
		return _invalid_result("lane_pair_geometry_evaluation_result_is_not_read_only")
	if str(evaluation_result.get("status", "")) == "not_a_junction":
		return {
			"valid": true,
			"status": "not_a_junction",
			"node_id": int(evaluation_result.get("node_id", -1)),
			"candidates": [],
			"elevation_compatible_candidates": [],
			"grade_separated_candidates": [],
			"rejected_candidates": [],
			"approach_pair_groups": [],
			"candidate_count": 0,
			"rejected_candidate_count": 0,
			"is_read_only": true,
		}

	var search_center_value: Variant = evaluation_result.get("search_center")
	if typeof(search_center_value) != TYPE_VECTOR3 \
			or not _is_finite_vector3(search_center_value):
		return _invalid_result("evaluation_result_has_no_finite_search_center")
	var search_center: Vector3 = search_center_value
	var max_search_radius_m: float = float(evaluation_result.get("max_search_radius_m", NAN))
	if not _is_finite_float(max_search_radius_m) or max_search_radius_m <= EPSILON:
		return _invalid_result("evaluation_result_has_no_positive_search_radius")
	var tangent_extension_m: float = float(evaluation_result.get("tangent_extension_m", NAN))
	if not _is_finite_float(tangent_extension_m) or tangent_extension_m <= EPSILON:
		return _invalid_result("evaluation_result_has_no_positive_tangent_extension")
	var candidates_value: Variant = evaluation_result.get("candidates")
	if typeof(candidates_value) != TYPE_ARRAY:
		return _invalid_result("evaluation_result_has_no_candidates_array")
	var pair_results_value: Variant = evaluation_result.get("pair_results")
	if typeof(pair_results_value) != TYPE_ARRAY:
		return _invalid_result("evaluation_result_has_no_pair_results_array")
	var pair_metadata_by_id: Dictionary = {}
	for pair_result_value in pair_results_value:
		if not (pair_result_value is Dictionary):
			return _invalid_result("evaluation_result_contains_an_invalid_pair_result")
		var pair_result: Dictionary = pair_result_value
		var pair_result_id: String = str(pair_result.get("pair_id", ""))
		if not bool(pair_result.get("valid", false)):
			return _invalid_result("evaluation_result_contains_an_invalid_lane_pair_result")
		if pair_result_id.is_empty() or pair_metadata_by_id.has(pair_result_id):
			return _invalid_result("evaluation_result_has_a_missing_or_duplicate_pair_id")
		pair_metadata_by_id[pair_result_id] = pair_result

	var vertical_tolerance_m: float = float(options.get(
		"vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M))
	var metric_tolerance_m: float = float(options.get(
		"metric_tolerance_m", DEFAULT_METRIC_TOLERANCE_M))
	var search_bound_tolerance_m: float = float(options.get(
		"search_bound_tolerance_m", DEFAULT_SEARCH_BOUND_TOLERANCE_M))
	if not _is_finite_float(vertical_tolerance_m) or vertical_tolerance_m < 0.0:
		return _invalid_result("vertical_tolerance_m_must_be_non_negative_and_finite")
	if not _is_finite_float(metric_tolerance_m) or metric_tolerance_m < 0.0 \
			or not _is_finite_float(search_bound_tolerance_m) or search_bound_tolerance_m < 0.0:
		return _invalid_result("candidate_validation_tolerances_must_be_non_negative_and_finite")
	metric_tolerance_m = maxf(metric_tolerance_m, EPSILON)
	search_bound_tolerance_m = maxf(search_bound_tolerance_m, EPSILON)

	var source_candidates: Array = candidates_value
	var accepted_candidates: Array[Dictionary] = []
	var elevation_compatible_candidates: Array[Dictionary] = []
	var grade_separated_candidates: Array[Dictionary] = []
	var rejected_candidates: Array[Dictionary] = []
	var seen_candidate_ids: Dictionary = {}
	var groups_by_id: Dictionary = {}

	for candidate_index in range(source_candidates.size()):
		var candidate_value: Variant = source_candidates[candidate_index]
		if not (candidate_value is Dictionary):
			rejected_candidates.append({
				"candidate_index": candidate_index,
				"candidate_id": "",
				"reasons": ["candidate_record_is_not_a_dictionary"],
			})
			continue
		var candidate: Dictionary = candidate_value
		var candidate_id: String = str(candidate.get("candidate_id", ""))
		var reasons: Array[String] = _validate_candidate(
			candidate, pair_metadata_by_id, search_center, max_search_radius_m,
			tangent_extension_m, vertical_tolerance_m, metric_tolerance_m, search_bound_tolerance_m)
		if candidate_id.is_empty():
			reasons.append("candidate_id_is_missing")
		elif seen_candidate_ids.has(candidate_id):
			reasons.append("candidate_id_is_duplicated_in_evaluation_result")
		else:
			seen_candidate_ids[candidate_id] = true

		if not reasons.is_empty():
			rejected_candidates.append({
				"candidate_index": candidate_index,
				"candidate_id": candidate_id,
				"pair_id": str(candidate.get("pair_id", "")),
				"reasons": reasons,
				"candidate": candidate,
			})
			continue

		var normalized_candidate: Dictionary = candidate.duplicate(true)
		var incoming_approach_id: String = str(candidate["incoming_approach_id"])
		var outgoing_approach_id: String = str(candidate["outgoing_approach_id"])
		var approach_pair_id: String = "%s=>%s" % [incoming_approach_id, outgoing_approach_id]
		var position_incoming: Vector3 = candidate["position_incoming"]
		var position_outgoing: Vector3 = candidate["position_outgoing"]
		var midpoint: Vector3 = (position_incoming + position_outgoing) * 0.5
		var horizontal_separation: float = Vector2(
			position_incoming.x - position_outgoing.x,
			position_incoming.z - position_outgoing.z).length()
		var vertical_separation: float = absf(position_incoming.y - position_outgoing.y)
		var elevation_compatible: bool = vertical_separation < vertical_tolerance_m

		normalized_candidate["approach_pair_id"] = approach_pair_id
		normalized_candidate["measured_horizontal_separation_m"] = horizontal_separation
		normalized_candidate["measured_vertical_separation_m"] = vertical_separation
		normalized_candidate["elevation_classification"] = \
			"compatible" if elevation_compatible else "grade_separated"
		normalized_candidate["is_elevation_compatible"] = elevation_compatible
		normalized_candidate["is_grade_separated"] = not elevation_compatible
		normalized_candidate["distance_from_search_center_m"] = Vector2(
			midpoint.x - search_center.x, midpoint.z - search_center.z).length()
		normalized_candidate["validation_status"] = "valid"
		accepted_candidates.append(normalized_candidate)
		if elevation_compatible:
			elevation_compatible_candidates.append(normalized_candidate)
		else:
			grade_separated_candidates.append(normalized_candidate)

		var group: Dictionary = groups_by_id.get(approach_pair_id, {})
		if group.is_empty():
			group = {
				"approach_pair_id": approach_pair_id,
				"incoming_approach_id": incoming_approach_id,
				"outgoing_approach_id": outgoing_approach_id,
				"pair_ids": [],
				"candidate_ids": [],
				"candidates": [],
				"intersection_candidate_count": 0,
				"coincident_interval_candidate_count": 0,
				"closest_approach_candidate_count": 0,
				"elevation_compatible_candidate_count": 0,
				"grade_separated_candidate_count": 0,
			}
		var pair_ids: Array = group["pair_ids"]
		var pair_id: String = str(candidate.get("pair_id", ""))
		if not pair_ids.has(pair_id):
			pair_ids.append(pair_id)
		var candidate_ids: Array = group["candidate_ids"]
		candidate_ids.append(candidate_id)
		var group_candidates: Array = group["candidates"]
		group_candidates.append(normalized_candidate)
		var kind_count_key: String = _count_key_for_kind(str(candidate.get("candidate_kind", "")))
		group[kind_count_key] = int(group.get(kind_count_key, 0)) + 1
		if elevation_compatible:
			group["elevation_compatible_candidate_count"] = \
				int(group.get("elevation_compatible_candidate_count", 0)) + 1
		else:
			group["grade_separated_candidate_count"] = \
				int(group.get("grade_separated_candidate_count", 0)) + 1
		group["pair_ids"] = pair_ids
		group["candidate_ids"] = candidate_ids
		group["candidates"] = group_candidates
		groups_by_id[approach_pair_id] = group

	accepted_candidates.sort_custom(_candidate_sort)
	elevation_compatible_candidates.sort_custom(_candidate_sort)
	grade_separated_candidates.sort_custom(_candidate_sort)
	var approach_pair_groups: Array[Dictionary] = []
	var group_ids: Array = groups_by_id.keys()
	group_ids.sort()
	for group_id_value in group_ids:
		var group: Dictionary = groups_by_id[str(group_id_value)]
		var pair_ids: Array = group["pair_ids"]
		pair_ids.sort()
		var group_candidate_ids: Array = group["candidate_ids"]
		group_candidate_ids.sort()
		var group_candidates: Array = group["candidates"]
		group_candidates.sort_custom(_candidate_sort)
		group["pair_ids"] = pair_ids
		group["candidate_ids"] = group_candidate_ids
		group["candidates"] = group_candidates
		group["candidate_count"] = group_candidates.size()
		approach_pair_groups.append(group)

	var intersection_count: int = _count_candidates_of_kind(accepted_candidates, "intersection")
	var coincident_count: int = _count_candidates_of_kind(accepted_candidates, "coincident_interval")
	var closest_count: int = _count_candidates_of_kind(accepted_candidates, "closest_approach")
	var elevation_compatible_count: int = _count_elevation_class(accepted_candidates, "compatible")
	var grade_separated_count: int = _count_elevation_class(accepted_candidates, "grade_separated")
	var status: String = "consolidated"
	if accepted_candidates.is_empty() and rejected_candidates.is_empty():
		status = "no_candidates"
	elif not rejected_candidates.is_empty():
		status = "completed_with_rejections"

	return {
		"valid": true,
		"status": status,
		"node_id": int(evaluation_result.get("node_id", -1)),
		"search_center": search_center,
		"max_search_radius_m": max_search_radius_m,
		"tangent_extension_m": tangent_extension_m,
		"source_candidate_count": source_candidates.size(),
		"source_pair_result_count": pair_metadata_by_id.size(),
		"candidate_count": accepted_candidates.size(),
		"rejected_candidate_count": rejected_candidates.size(),
		"candidates": accepted_candidates,
		"elevation_compatible_candidates": elevation_compatible_candidates,
		"grade_separated_candidates": grade_separated_candidates,
		"rejected_candidates": rejected_candidates,
		"approach_pair_groups": approach_pair_groups,
		"approach_pair_group_count": approach_pair_groups.size(),
		"lane_pair_count": _count_unique_pair_ids(accepted_candidates),
		"intersection_candidate_count": intersection_count,
		"coincident_interval_candidate_count": coincident_count,
		"closest_approach_candidate_count": closest_count,
		"elevation_compatible_candidate_count": elevation_compatible_count,
		"grade_separated_candidate_count": grade_separated_count,
		"vertical_tolerance_m": vertical_tolerance_m,
		"is_read_only": true,
	}


static func _validate_candidate(
		candidate: Dictionary,
		pair_metadata_by_id: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		tangent_extension_m: float,
		vertical_tolerance_m: float,
		metric_tolerance_m: float,
		search_bound_tolerance_m: float) -> Array[String]:
	var reasons: Array[String] = []
	var candidate_kind: String = str(candidate.get("candidate_kind", ""))
	if not VALID_CANDIDATE_KINDS.has(candidate_kind):
		reasons.append("candidate_kind_is_unknown")
	var geometry_pair_type: String = str(candidate.get("geometry_pair_type", ""))
	if not VALID_GEOMETRY_PAIR_TYPES.has(geometry_pair_type):
		reasons.append("geometry_pair_type_is_unknown")
	var candidate_pair_id: String = str(candidate.get("pair_id", ""))
	if candidate_pair_id.is_empty():
		reasons.append("pair_id_is_missing")
	elif not pair_metadata_by_id.has(candidate_pair_id):
		reasons.append("candidate_pair_id_is_not_present_in_pair_results")
	else:
		var pair_metadata: Dictionary = pair_metadata_by_id[candidate_pair_id]
		for identity_key in ["incoming_lane_id", "outgoing_lane_id", "incoming_approach_id", "outgoing_approach_id"]:
			if str(candidate.get(identity_key, "")) != str(pair_metadata.get(identity_key, "")):
				reasons.append("candidate_%s_does_not_match_pair_result" % identity_key)
	if str(candidate.get("incoming_lane_id", "")).is_empty() \
			or str(candidate.get("outgoing_lane_id", "")).is_empty():
		reasons.append("lane_identity_is_missing")
	var incoming_approach_id: String = str(candidate.get("incoming_approach_id", ""))
	var outgoing_approach_id: String = str(candidate.get("outgoing_approach_id", ""))
	if incoming_approach_id.is_empty() or outgoing_approach_id.is_empty():
		reasons.append("approach_identity_is_missing")
	elif incoming_approach_id == outgoing_approach_id:
		reasons.append("candidate_uses_the_same_approach_on_both_sides")

	var source_incoming_value: Variant = candidate.get("source_incoming")
	var source_outgoing_value: Variant = candidate.get("source_outgoing")
	if not (source_incoming_value is Dictionary) or not (source_outgoing_value is Dictionary):
		reasons.append("source_provenance_is_missing_or_invalid")
	else:
		var source_incoming: Dictionary = source_incoming_value
		var source_outgoing: Dictionary = source_outgoing_value
		if str(source_incoming.get("lane_id", "")) != str(candidate.get("incoming_lane_id", "")):
			reasons.append("incoming_source_lane_identity_mismatch")
		if str(source_outgoing.get("lane_id", "")) != str(candidate.get("outgoing_lane_id", "")):
			reasons.append("outgoing_source_lane_identity_mismatch")
		if str(source_incoming.get("approach_id", "")) != incoming_approach_id:
			reasons.append("incoming_source_approach_identity_mismatch")
		if str(source_outgoing.get("approach_id", "")) != outgoing_approach_id:
			reasons.append("outgoing_source_approach_identity_mismatch")
		if str(source_incoming.get("movement_role", "")) != "incoming":
			reasons.append("incoming_source_movement_role_is_invalid")
		if str(source_outgoing.get("movement_role", "")) != "outgoing":
			reasons.append("outgoing_source_movement_role_is_invalid")
		if not _valid_source_reference(source_incoming, tangent_extension_m):
			reasons.append("incoming_source_reference_is_invalid")
		if not _valid_source_reference(source_outgoing, tangent_extension_m):
			reasons.append("outgoing_source_reference_is_invalid")
		if not _geometry_sources_match_pair_type(
			geometry_pair_type, source_incoming, source_outgoing):
			reasons.append("source_geometry_types_do_not_match_geometry_pair_type")

	var position_incoming_value: Variant = candidate.get("position_incoming")
	var position_outgoing_value: Variant = candidate.get("position_outgoing")
	if typeof(position_incoming_value) != TYPE_VECTOR3 \
			or typeof(position_outgoing_value) != TYPE_VECTOR3:
		reasons.append("candidate_positions_are_missing_or_invalid")
		return reasons
	var position_incoming: Vector3 = position_incoming_value
	var position_outgoing: Vector3 = position_outgoing_value
	if not _is_finite_vector3(position_incoming) or not _is_finite_vector3(position_outgoing):
		reasons.append("candidate_positions_are_not_finite")
		return reasons

	var incoming_center_distance: float = Vector2(
		position_incoming.x - search_center.x,
		position_incoming.z - search_center.z).length()
	var outgoing_center_distance: float = Vector2(
		position_outgoing.x - search_center.x,
		position_outgoing.z - search_center.z).length()
	if incoming_center_distance > max_search_radius_m + search_bound_tolerance_m \
			or outgoing_center_distance > max_search_radius_m + search_bound_tolerance_m:
		reasons.append("candidate_position_is_outside_search_radius")

	var measured_horizontal_separation: float = Vector2(
		position_incoming.x - position_outgoing.x,
		position_incoming.z - position_outgoing.z).length()
	var measured_vertical_separation: float = absf(position_incoming.y - position_outgoing.y)
	var horizontal_value: Variant = candidate.get("horizontal_separation_m")
	var vertical_value: Variant = candidate.get("vertical_separation_m")
	if not _is_finite_variant_number(horizontal_value) or float(horizontal_value) < 0.0 \
			or absf(float(horizontal_value) - measured_horizontal_separation) > metric_tolerance_m:
		reasons.append("horizontal_separation_metric_is_inconsistent")
	if not _is_finite_variant_number(vertical_value) or float(vertical_value) < 0.0 \
			or absf(float(vertical_value) - measured_vertical_separation) > metric_tolerance_m:
		reasons.append("vertical_separation_metric_is_inconsistent")

	var midpoint: Vector3 = (position_incoming + position_outgoing) * 0.5
	var midpoint_value: Variant = candidate.get("midpoint_3d")
	if typeof(midpoint_value) != TYPE_VECTOR3:
		reasons.append("candidate_midpoint_is_missing_or_invalid")
	else:
		var reported_midpoint: Vector3 = midpoint_value
		if not _is_finite_vector3(reported_midpoint) \
				or reported_midpoint.distance_to(midpoint) > metric_tolerance_m:
			reasons.append("candidate_midpoint_is_inconsistent")
	var point_xz_value: Variant = candidate.get("point_xz")
	if typeof(point_xz_value) != TYPE_VECTOR2:
		reasons.append("candidate_xz_point_is_missing_or_invalid")
	else:
		var reported_point_xz: Vector2 = point_xz_value
		if not _is_finite_vector2(reported_point_xz) \
				or reported_point_xz.distance_to(Vector2(midpoint.x, midpoint.z)) > metric_tolerance_m:
			reasons.append("candidate_xz_point_is_inconsistent")

	var elevation_compatible: bool = bool(candidate.get("elevation_compatible", false))
	var grade_separated: bool = bool(candidate.get("is_grade_separated", false))
	if elevation_compatible == grade_separated:
		reasons.append("elevation_classification_flags_are_inconsistent")
	elif elevation_compatible != (measured_vertical_separation < vertical_tolerance_m):
		reasons.append("elevation_classification_does_not_match_vertical_tolerance")

	var actual_intersection: bool = bool(candidate.get("is_actual_intersection", false))
	var coincident_interval: bool = bool(candidate.get("is_coincident_interval", false))
	if candidate_kind == "intersection" and (not actual_intersection or coincident_interval):
		reasons.append("intersection_candidate_kind_conflicts_with_solver_flags")
	elif candidate_kind == "coincident_interval" and (actual_intersection or not coincident_interval):
		reasons.append("coincident_interval_kind_conflicts_with_solver_flags")
	elif candidate_kind == "closest_approach" and (actual_intersection or coincident_interval):
		reasons.append("closest_approach_kind_conflicts_with_solver_flags")

	var geometry_pair_ids_value: Variant = candidate.get("geometry_pair_ids")
	if typeof(geometry_pair_ids_value) != TYPE_ARRAY or geometry_pair_ids_value.is_empty():
		reasons.append("geometry_pair_provenance_is_missing")
	else:
		var geometry_ids_seen: Dictionary = {}
		for geometry_id_value in geometry_pair_ids_value:
			var geometry_id: String = str(geometry_id_value)
			if geometry_id.is_empty() or geometry_ids_seen.has(geometry_id):
				reasons.append("geometry_pair_provenance_contains_invalid_or_duplicate_ids")
				break
			geometry_ids_seen[geometry_id] = true
	return reasons


static func _valid_source_reference(source: Dictionary, tangent_extension_m: float) -> bool:
	var geometry_type: String = str(source.get("geometry_type", ""))
	if geometry_type == "offset_curve_span":
		var curve_t_value: Variant = source.get("curve_t")
		var station_value: Variant = source.get("path_station_m")
		var span_index: int = int(source.get("source_span_index", -1))
		return span_index >= 0 \
				and _is_finite_variant_number(curve_t_value) \
				and float(curve_t_value) >= -EPSILON \
				and float(curve_t_value) <= 1.0 + EPSILON \
				and _is_finite_variant_number(station_value) \
				and float(station_value) >= -0.01
	if geometry_type == "junction_port_tangent":
		var tangent_station_value: Variant = source.get("tangent_station_m")
		var path_station_value: Variant = source.get("path_station_m")
		return _is_finite_variant_number(tangent_station_value) \
				and float(tangent_station_value) >= -EPSILON \
				and float(tangent_station_value) <= tangent_extension_m + 0.01 \
				and _is_finite_variant_number(path_station_value) \
				and float(path_station_value) <= 0.01 \
				and absf(float(path_station_value) + float(tangent_station_value)) <= 0.01
	return false


static func _geometry_sources_match_pair_type(
		geometry_pair_type: String,
		source_incoming: Dictionary,
		source_outgoing: Dictionary) -> bool:
	var incoming_is_curve: bool = str(source_incoming.get("geometry_type", "")) == "offset_curve_span"
	var outgoing_is_curve: bool = str(source_outgoing.get("geometry_type", "")) == "offset_curve_span"
	match geometry_pair_type:
		"offset_curve_curve":
			return incoming_is_curve and outgoing_is_curve
		"offset_curve_tangent":
			return incoming_is_curve != outgoing_is_curve
		"tangent_tangent":
			return not incoming_is_curve and not outgoing_is_curve
	return false


static func _count_key_for_kind(kind: String) -> String:
	match kind:
		"intersection":
			return "intersection_candidate_count"
		"coincident_interval":
			return "coincident_interval_candidate_count"
		_:
			return "closest_approach_candidate_count"


static func _count_candidates_of_kind(candidates: Array, kind: String) -> int:
	var count: int = 0
	for candidate_value in candidates:
		if candidate_value is Dictionary \
				and str(candidate_value.get("candidate_kind", "")) == kind:
			count += 1
	return count


static func _count_elevation_class(candidates: Array, classification: String) -> int:
	var count: int = 0
	for candidate_value in candidates:
		if candidate_value is Dictionary \
				and str(candidate_value.get("elevation_classification", "")) == classification:
			count += 1
	return count


static func _count_unique_pair_ids(candidates: Array) -> int:
	var pair_ids: Dictionary = {}
	for candidate_value in candidates:
		if candidate_value is Dictionary:
			pair_ids[str(candidate_value.get("pair_id", ""))] = true
	return pair_ids.size()


static func _candidate_sort(a: Dictionary, b: Dictionary) -> bool:
	var kind_order: Dictionary = {"intersection": 0, "coincident_interval": 1, "closest_approach": 2}
	var rank_a: int = int(kind_order.get(str(a.get("candidate_kind", "")), 99))
	var rank_b: int = int(kind_order.get(str(b.get("candidate_kind", "")), 99))
	if rank_a != rank_b:
		return rank_a < rank_b
	var approach_pair_a: String = str(a.get("approach_pair_id", ""))
	var approach_pair_b: String = str(b.get("approach_pair_id", ""))
	if approach_pair_a != approach_pair_b:
		return approach_pair_a < approach_pair_b
	var distance_a: float = float(a.get("distance_from_search_center_m", INF))
	var distance_b: float = float(b.get("distance_from_search_center_m", INF))
	if absf(distance_a - distance_b) > EPSILON:
		return distance_a < distance_b
	return str(a.get("candidate_id", "")) < str(b.get("candidate_id", ""))


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"candidates": [],
		"elevation_compatible_candidates": [],
		"grade_separated_candidates": [],
		"rejected_candidates": [],
		"approach_pair_groups": [],
		"is_read_only": true,
	}


static func _is_finite_variant_number(value: Variant) -> bool:
	if typeof(value) != TYPE_FLOAT and typeof(value) != TYPE_INT:
		return false
	return _is_finite_float(float(value))


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)


static func _is_finite_vector2(value: Vector2) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y)


static func _is_finite_vector3(value: Vector3) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y) and _is_finite_float(value.z)
