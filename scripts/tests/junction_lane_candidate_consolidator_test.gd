extends SceneTree

const Consolidator = preload("res://scripts/core/junction_lane_candidate_consolidator.gd")
const Evaluator = preload("res://scripts/core/junction_lane_pair_geometry_evaluator.gd")
const CurveMathScript = preload("res://scripts/core/curve_math.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _segments: Array[RoadSegment] = []
var _curves: Array[Curve3D] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_candidates_are_grouped_by_ordered_approach_pair()
	_test_grade_separated_candidates_are_retained_and_classified()
	_test_distinct_lane_pairs_are_not_spatially_collapsed()
	_test_invalid_source_provenance_is_rejected()
	_test_candidate_identity_must_match_its_lane_pair_result()
	_test_candidates_outside_search_bounds_are_rejected()
	_test_tangent_source_respects_finite_extension()
	_test_inconsistent_separation_metrics_are_rejected()
	_test_duplicate_candidate_ids_are_rejected()
	_test_inconsistent_elevation_flags_are_rejected()
	_test_non_junction_returns_a_valid_empty_result()
	_test_invalid_evaluation_result_is_rejected()
	_test_real_step6b_evaluator_output_is_accepted()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_lane_candidate_consolidator] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_lane_candidate_consolidator] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_candidates_are_grouped_by_ordered_approach_pair() -> void:
	var candidate_a: Dictionary = _make_candidate(
		"candidate_a", "pair_a", "incoming_lane_a", "outgoing_lane_a",
		"approach_in", "approach_out", Vector3(1.0, 0.0, 0.0), Vector3(1.0, 0.0, 0.0))
	var candidate_b: Dictionary = _make_candidate(
		"candidate_b", "pair_b", "incoming_lane_b", "outgoing_lane_b",
		"approach_in", "approach_out", Vector3(2.0, 0.0, 0.0), Vector3(2.0, 0.0, 0.0),
		"closest_approach")
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate_a, candidate_b]))
	_expect(bool(result.get("valid", false)), "valid evaluator result is accepted")
	_expect(str(result.get("status", "")) == "consolidated", "valid candidates are consolidated")
	_expect(int(result.get("candidate_count", 0)) == 2, "both lane-pair candidates are retained")
	_expect(int(result.get("approach_pair_group_count", 0)) == 1,
		"candidates sharing an ordered approach pair are grouped together")
	var groups: Array = result.get("approach_pair_groups", [])
	if groups.size() == 1:
		var group: Dictionary = groups[0]
		_expect(str(group.get("approach_pair_id", "")) == "approach_in=>approach_out",
			"approach-pair group identity preserves incoming-to-outgoing order")
		_expect(group.get("pair_ids", []).size() == 2,
			"group retains both distinct lane-pair identities")
		_expect(int(group.get("candidate_count", 0)) == 2,
			"group candidate count matches its retained candidates")
	_expect(int(result.get("lane_pair_count", 0)) == 2,
		"top-level result reports the distinct lane-pair count")
	_expect(int(result.get("rejected_candidate_count", 0)) == 0,
		"valid provenance produces no rejected candidates")


func _test_grade_separated_candidates_are_retained_and_classified() -> void:
	var candidate: Dictionary = _make_candidate(
		"grade_candidate", "pair_grade", "incoming_grade", "outgoing_grade",
		"approach_in", "approach_out", Vector3(0.0, 0.0, 0.0), Vector3(0.0, 6.0, 0.0),
		"coincident_interval")
	candidate["vertical_separation_m"] = 6.0
	candidate["elevation_compatible"] = false
	candidate["is_grade_separated"] = true
	candidate["solver_candidate"] = {"vertical_separation_m": 6.0, "is_grade_separated": true}
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate]))
	_expect(bool(result.get("valid", false)), "grade-separated candidate set remains valid")
	_expect(int(result.get("candidate_count", 0)) == 1,
		"grade-separated candidate is retained for diagnostics")
	_expect(int(result.get("grade_separated_candidate_count", 0)) == 1,
		"grade-separated candidate is counted separately")
	_expect(int(result.get("coincident_interval_candidate_count", 0)) == 1,
		"projected coincident interval remains semantically distinct from an intersection")
	_expect(int(result.get("elevation_compatible_candidate_count", 0)) == 0,
		"grade-separated candidate is not classified as elevation compatible")
	_expect(result.get("grade_separated_candidates", []).size() == 1,
		"grade-separated candidate is exposed in its separate diagnostic collection")
	_expect(result.get("elevation_compatible_candidates", []).is_empty(),
		"grade-separated candidate is excluded from the elevation-compatible collection")
	var accepted: Array = result.get("candidates", [])
	if accepted.size() == 1:
		_expect(str(accepted[0].get("elevation_classification", "")) == "grade_separated",
			"candidate exposes an explicit grade-separated classification")
		_expect(not bool(accepted[0].get("is_elevation_compatible", true)),
			"grade-separated candidate is not marked elevation-compatible")


func _test_distinct_lane_pairs_are_not_spatially_collapsed() -> void:
	var candidate_a: Dictionary = _make_candidate(
		"same_place_pair_a", "pair_a", "incoming_lane_a", "outgoing_lane_a",
		"approach_in", "approach_out", Vector3(1.0, 0.0, 1.0), Vector3(1.0, 0.0, 1.0))
	var candidate_b: Dictionary = _make_candidate(
		"same_place_pair_b", "pair_b", "incoming_lane_b", "outgoing_lane_b",
		"approach_in", "approach_out", Vector3(1.0, 0.0, 1.0), Vector3(1.0, 0.0, 1.0))
	# These are interior virtual-road span references, not junction-port
	# tangents. Positive path stations are valid for offset-curve spans.
	_set_curve_source_station(candidate_a["source_incoming"], 2.0, 0.25)
	_set_curve_source_station(candidate_a["source_outgoing"], 3.0, 0.35)
	_set_curve_source_station(candidate_b["source_incoming"], 8.0, 0.65)
	_set_curve_source_station(candidate_b["source_outgoing"], 9.0, 0.75)
	candidate_a["geometry_pair_type"] = "offset_curve_curve"
	candidate_b["geometry_pair_type"] = "offset_curve_curve"
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate_a, candidate_b]))
	_expect(int(result.get("candidate_count", 0)) == 2,
		"same-position candidates from distinct lane pairs remain separate")
	var groups: Array = result.get("approach_pair_groups", [])
	if groups.size() == 1:
		_expect(int(groups[0].get("candidate_count", 0)) == 2,
			"approach grouping does not destructively merge lane-pair records")


func _test_invalid_source_provenance_is_rejected() -> void:
	var candidate: Dictionary = _make_candidate(
		"wrong_source", "pair_bad", "incoming_lane", "outgoing_lane",
		"approach_in", "approach_out", Vector3.ZERO, Vector3.ZERO)
	candidate["source_incoming"]["lane_id"] = "some_other_lane"
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate]))
	_expect(int(result.get("candidate_count", 0)) == 0,
		"candidate with mismatched incoming source lane is not accepted")
	_expect(int(result.get("rejected_candidate_count", 0)) == 1,
		"invalid provenance is reported as a rejected candidate")
	var rejected: Array = result.get("rejected_candidates", [])
	if rejected.size() == 1:
		_expect(rejected[0].get("reasons", []).has("incoming_source_lane_identity_mismatch"),
			"rejection diagnostics identify the incoming source mismatch")


func _test_candidate_identity_must_match_its_lane_pair_result() -> void:
	var candidate: Dictionary = _make_candidate(
		"pair_mismatch", "pair_identity", "incoming_original", "outgoing_original",
		"approach_in", "approach_out", Vector3.ZERO, Vector3.ZERO)
	candidate["incoming_lane_id"] = "incoming_forged"
	var evaluation: Dictionary = _make_evaluation([candidate])
	evaluation["pair_results"][0]["incoming_lane_id"] = "incoming_original"
	var result: Dictionary = Consolidator.consolidate(evaluation)
	_expect(int(result.get("candidate_count", 0)) == 0,
		"candidate lane metadata cannot diverge from its evaluated lane-pair record")
	var rejected: Array = result.get("rejected_candidates", [])
	if rejected.size() == 1:
		_expect(rejected[0].get("reasons", []).has(
			"candidate_incoming_lane_id_does_not_match_pair_result"),
			"pair-result rejection identifies the mismatched incoming lane ID")


func _test_candidates_outside_search_bounds_are_rejected() -> void:
	var candidate: Dictionary = _make_candidate(
		"outside_radius", "pair_far", "incoming_far", "outgoing_far",
		"approach_in", "approach_out", Vector3(11.0, 0.0, 0.0), Vector3(11.0, 0.0, 0.0))
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate]))
	_expect(int(result.get("candidate_count", 0)) == 0,
		"candidate with a position outside the search radius is rejected")
	var rejected: Array = result.get("rejected_candidates", [])
	if rejected.size() == 1:
		_expect(rejected[0].get("reasons", []).has("candidate_position_is_outside_search_radius"),
			"out-of-bounds rejection reports its exact reason")


func _test_tangent_source_respects_finite_extension() -> void:
	var candidate: Dictionary = _make_candidate(
		"past_tangent_end", "pair_tangent_bound", "incoming_tangent", "outgoing_tangent",
		"approach_in", "approach_out", Vector3.ZERO, Vector3.ZERO)
	candidate["source_incoming"]["tangent_station_m"] = 11.0
	candidate["source_incoming"]["path_station_m"] = -11.0
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate]))
	_expect(int(result.get("candidate_count", 0)) == 0,
		"tangent source beyond the finite Step 6B extension is rejected")
	var rejected: Array = result.get("rejected_candidates", [])
	if rejected.size() == 1:
		_expect(rejected[0].get("reasons", []).has("incoming_source_reference_is_invalid"),
			"finite tangent rejection identifies the incoming source reference")


func _test_inconsistent_separation_metrics_are_rejected() -> void:
	var candidate: Dictionary = _make_candidate(
		"bad_metric", "pair_metric", "incoming_metric", "outgoing_metric",
		"approach_in", "approach_out", Vector3(1.0, 0.0, 0.0), Vector3(1.1, 0.0, 0.0))
	candidate["horizontal_separation_m"] = 1.0
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate]))
	_expect(int(result.get("candidate_count", 0)) == 0,
		"candidate with an inconsistent horizontal separation is rejected")
	var rejected: Array = result.get("rejected_candidates", [])
	if rejected.size() == 1:
		_expect(rejected[0].get("reasons", []).has("horizontal_separation_metric_is_inconsistent"),
			"metric rejection identifies horizontal separation inconsistency")


func _test_duplicate_candidate_ids_are_rejected() -> void:
	var candidate_a: Dictionary = _make_candidate(
		"duplicate_id", "pair_a", "incoming_a", "outgoing_a",
		"approach_in", "approach_out", Vector3.ZERO, Vector3.ZERO)
	var candidate_b: Dictionary = _make_candidate(
		"duplicate_id", "pair_b", "incoming_b", "outgoing_b",
		"approach_in", "approach_out", Vector3(1.0, 0.0, 0.0), Vector3(1.0, 0.0, 0.0))
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate_a, candidate_b]))
	_expect(int(result.get("candidate_count", 0)) == 1,
		"only the first occurrence of a duplicated candidate identity is accepted")
	_expect(int(result.get("rejected_candidate_count", 0)) == 1,
		"later duplicate identity is retained in rejection diagnostics")


func _test_inconsistent_elevation_flags_are_rejected() -> void:
	var candidate: Dictionary = _make_candidate(
		"bad_elevation", "pair_elevation", "incoming_elevation", "outgoing_elevation",
		"approach_in", "approach_out", Vector3.ZERO, Vector3(0.0, 6.0, 0.0))
	candidate["vertical_separation_m"] = 6.0
	candidate["elevation_compatible"] = true
	candidate["is_grade_separated"] = false
	var result: Dictionary = Consolidator.consolidate(_make_evaluation([candidate]))
	_expect(int(result.get("candidate_count", 0)) == 0,
		"candidate whose elevation flags conflict with the 5 m threshold is rejected")


func _test_non_junction_returns_a_valid_empty_result() -> void:
	var result: Dictionary = Consolidator.consolidate({
		"valid": true,
		"is_read_only": true,
		"status": "not_a_junction",
		"node_id": 99,
	})
	_expect(bool(result.get("valid", false)), "non-junction input returns a valid result")
	_expect(str(result.get("status", "")) == "not_a_junction",
		"non-junction status is preserved")
	_expect(int(result.get("candidate_count", -1)) == 0,
		"non-junction produces no candidates")


func _test_invalid_evaluation_result_is_rejected() -> void:
	var result: Dictionary = Consolidator.consolidate({"valid": false, "is_read_only": true})
	_expect(not bool(result.get("valid", true)), "invalid Step 6B result is rejected")
	_expect(str(result.get("status", "")) == "invalid_input",
		"invalid Step 6B result has an explicit invalid-input status")


func _test_real_step6b_evaluator_output_is_accepted() -> void:
	var incoming: RoadSegment = _make_segment(
		901, Vector3(-4.0, 0.0, 0.0), Vector3(-20.0, 0.0, 0.0), "B")
	var outgoing: RoadSegment = _make_segment(
		902, Vector3(0.0, 0.0, 4.0), Vector3(0.0, 0.0, 20.0), "F")
	var lane_pair: Dictionary = _make_lane_pair(incoming, outgoing)
	var evaluation: Dictionary = Evaluator.evaluate({
		"valid": true,
		"is_junction": true,
		"is_read_only": true,
		"node_id": 901,
		"lane_pairs": [lane_pair],
	}, Vector3.ZERO, 12.0, 12.0, {"vertical_tolerance_m": 5.0})
	_expect(bool(evaluation.get("valid", false)),
		"Step 6B evaluator fixture produces a valid result")
	var result: Dictionary = Consolidator.consolidate(
		evaluation, {"vertical_tolerance_m": 5.0})
	_expect(bool(result.get("valid", false)),
		"consolidator accepts the actual Step 6B evaluator result structure")
	_expect(int(result.get("candidate_count", 0)) == int(evaluation.get("candidate_count", 0)),
		"actual Step 6B candidates retain their complete count through consolidation")
	_expect(int(result.get("rejected_candidate_count", 0)) == 0,
		"actual Step 6B candidates pass provenance and metric validation")
	_expect(int(result.get("approach_pair_group_count", 0)) == 1,
		"actual Step 6B candidates are grouped under their physical approach pair")


func _make_lane_pair(incoming_segment: RoadSegment, outgoing_segment: RoadSegment) -> Dictionary:
	var incoming_lane: Dictionary = _make_lane_descriptor(
		"incoming_lane", "approach_in", "incoming", incoming_segment)
	var outgoing_lane: Dictionary = _make_lane_descriptor(
		"outgoing_lane", "approach_out", "outgoing", outgoing_segment)
	return {
		"pair_id": "pair_in_to_out",
		"pair_index": 0,
		"incoming_lane": incoming_lane,
		"outgoing_lane": outgoing_lane,
		"incoming_approach_id": "approach_in",
		"outgoing_approach_id": "approach_out",
		"incoming_lane_id": "incoming_lane",
		"outgoing_lane_id": "outgoing_lane",
	}


func _make_lane_descriptor(
		lane_id: String,
		approach_id: String,
		movement_role: String,
		segment: RoadSegment) -> Dictionary:
	var lane_index: int = 0
	var lane_offset: float = segment.road_type.lane_right_offset(lane_index)
	var length: float = CurveMathScript.get_arc_length(segment.curve)
	return {
		"lane_id": lane_id,
		"approach_id": approach_id,
		"movement_role": movement_role,
		"path_total_length_m": length,
		"path_segments": [{
			"segment": segment,
			"segment_uid": segment.uid,
			"curve": segment.curve,
			"segment_from_is_start": true,
			"source_lane_index": lane_index,
			"source_lane_direction": "B" if movement_role == "incoming" else "F",
			"path_lane_direction": "B" if movement_role == "incoming" else "F",
			"native_lateral_offset_m": lane_offset,
			"path_lateral_offset_m": lane_offset,
			"path_start_distance_m": 0.0,
			"path_end_distance_m": length,
			"segment_length_m": length,
			"span_count": segment.curve.point_count - 1,
		}],
	}


func _make_segment(uid: int, start: Vector3, finish: Vector3, direction_code: String) -> RoadSegment:
	var direction: Vector3 = (finish - start).normalized()
	var curve := Curve3D.new()
	curve.add_point(start, Vector3.ZERO, direction * 5.0)
	curve.add_point(finish, -direction * 5.0, Vector3.ZERO)
	_curves.append(curve)
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = "candidate_test_profile_%d" % uid
	road_type.display_name = road_type.id
	road_type.lane_layout_string = direction_code
	road_type.lane_width = 3.2
	_road_types.append(road_type)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.uid = uid
	segment.curve = curve
	segment.road_type = road_type
	_segments.append(segment)
	return segment


func _cleanup_test_objects() -> void:
	for segment in _segments:
		if not is_instance_valid(segment):
			continue
		segment.start_node = null
		segment.end_node = null
		segment.curve = null
		segment.road_type = null
		segment.free()
	_segments.clear()
	_curves.clear()
	_road_types.clear()


func _make_evaluation(candidates: Array) -> Dictionary:
	return {
		"valid": true,
		"status": "evaluated" if not candidates.is_empty() else "no_candidates_within_bounds",
		"is_read_only": true,
		"node_id": 700,
		"search_center": Vector3.ZERO,
		"max_search_radius_m": 10.0,
		"tangent_extension_m": 10.0,
		"candidates": candidates,
		"pair_results": _make_pair_results(candidates),
	}


func _make_pair_results(candidates: Array) -> Array[Dictionary]:
	var pair_results: Array[Dictionary] = []
	var seen_pair_ids: Dictionary = {}
	for candidate_value in candidates:
		if not (candidate_value is Dictionary):
			continue
		var candidate: Dictionary = candidate_value
		var pair_id: String = str(candidate.get("pair_id", ""))
		if pair_id.is_empty() or seen_pair_ids.has(pair_id):
			continue
		seen_pair_ids[pair_id] = true
		pair_results.append({
			"valid": true,
			"pair_id": pair_id,
			"incoming_lane_id": str(candidate.get("incoming_lane_id", "")),
			"outgoing_lane_id": str(candidate.get("outgoing_lane_id", "")),
			"incoming_approach_id": str(candidate.get("incoming_approach_id", "")),
			"outgoing_approach_id": str(candidate.get("outgoing_approach_id", "")),
		})
	return pair_results


func _make_candidate(
		candidate_id: String,
		pair_id: String,
		incoming_lane_id: String,
		outgoing_lane_id: String,
		incoming_approach_id: String,
		outgoing_approach_id: String,
		position_incoming: Vector3,
		position_outgoing: Vector3,
		candidate_kind: String = "intersection") -> Dictionary:
	var midpoint: Vector3 = (position_incoming + position_outgoing) * 0.5
	var horizontal_separation: float = Vector2(
		position_incoming.x - position_outgoing.x,
		position_incoming.z - position_outgoing.z).length()
	var vertical_separation: float = absf(position_incoming.y - position_outgoing.y)
	var elevation_compatible: bool = vertical_separation < 5.0
	var grade_separated: bool = not elevation_compatible
	return {
		"candidate_id": candidate_id,
		"candidate_kind": candidate_kind,
		"geometry_pair_type": "tangent_tangent",
		"geometry_pair_ids": ["geometry_%s" % candidate_id],
		"pair_id": pair_id,
		"incoming_lane_id": incoming_lane_id,
		"outgoing_lane_id": outgoing_lane_id,
		"incoming_approach_id": incoming_approach_id,
		"outgoing_approach_id": outgoing_approach_id,
		"source_incoming": _make_source(incoming_lane_id, incoming_approach_id, "incoming"),
		"source_outgoing": _make_source(outgoing_lane_id, outgoing_approach_id, "outgoing"),
		"position_incoming": position_incoming,
		"position_outgoing": position_outgoing,
		"point_xz": Vector2(midpoint.x, midpoint.z),
		"midpoint_3d": midpoint,
		"horizontal_separation_m": horizontal_separation,
		"vertical_separation_m": vertical_separation,
		"distance_from_search_center_m": Vector2(midpoint.x, midpoint.z).length(),
		"elevation_compatible": elevation_compatible,
		"is_grade_separated": grade_separated,
		"is_actual_intersection": candidate_kind == "intersection",
		"is_coincident_interval": candidate_kind == "coincident_interval",
		"solver_status": "test_fixture",
		"solver_candidate": {},
	}


func _set_curve_source_station(source: Dictionary, path_station_m: float, curve_t: float) -> void:
	source["geometry_type"] = "offset_curve_span"
	source["source_span_index"] = 0
	source["curve_t"] = curve_t
	source["path_station_m"] = path_station_m


func _make_source(lane_id: String, approach_id: String, movement_role: String) -> Dictionary:
	return {
		"geometry_type": "junction_port_tangent",
		"lane_id": lane_id,
		"approach_id": approach_id,
		"movement_role": movement_role,
		"tangent_id": "tangent_%s" % lane_id,
		"tangent_station_m": 1.0,
		"path_station_m": -1.0,
	}


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
