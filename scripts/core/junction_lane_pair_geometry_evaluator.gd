class_name JunctionLanePairGeometryEvaluator
extends RefCounted

## Read-only orchestration of the Step 5 bounded geometry solvers for every
## incoming/outgoing lane pair emitted by JunctionLanePairEnumerator.
## Each source Curve3D span is evaluated independently; the results retain the
## physical lane/approach/segment/span identity and virtual-path station.
## This class does not select boundary candidates, construct connectors, or
## mutate roads, nodes, curves, or junctions.

const LanePathGeometry = preload("res://scripts/core/junction_lane_path_geometry.gd")
const Solver = preload("res://scripts/core/bounded_geometry_intersections.gd")
const DEFAULT_DEDUPLICATION_POSITION_TOLERANCE_M: float = 0.001
const DEFAULT_DEDUPLICATION_STATION_TOLERANCE_M: float = 0.001
const EPSILON: float = 0.000001


## Evaluates all curve/curve, curve/tangent (both orientations), and
## tangent/tangent combinations for each enumerated incoming/outgoing pair.
## `search_center`, `max_search_radius_m`, and `tangent_extension_m` are
## explicit inputs so callers cannot accidentally use an unbounded/default area.
static func evaluate(
		enumeration_result: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		tangent_extension_m: float,
		options: Dictionary = {}) -> Dictionary:
	if not bool(enumeration_result.get("valid", false)):
		return _invalid_result("lane_pair_enumeration_result_is_invalid")
	if not _is_finite_vector3(search_center):
		return _invalid_result("search_center_must_be_finite")
	if not _is_finite_float(max_search_radius_m) or max_search_radius_m <= EPSILON:
		return _invalid_result("max_search_radius_must_be_positive_and_finite")
	if not _is_finite_float(tangent_extension_m) or tangent_extension_m <= EPSILON:
		return _invalid_result("tangent_extension_must_be_positive_and_finite")
	if not bool(enumeration_result.get("is_junction", false)):
		return {
			"valid": true,
			"status": "not_a_junction",
			"node_id": int(enumeration_result.get("node_id", -1)),
			"pair_results": [],
			"candidates": [],
			"pair_count": 0,
			"candidate_count": 0,
			"is_read_only": true,
		}

	var lane_pairs_value: Variant = enumeration_result.get("lane_pairs")
	if typeof(lane_pairs_value) != TYPE_ARRAY:
		return _invalid_result("enumeration_result_has_no_lane_pairs_array")
	var lane_pairs: Array = lane_pairs_value
	var solver_options: Dictionary = options.duplicate()
	var position_tolerance: float = maxf(
		float(options.get("deduplication_position_tolerance_m", DEFAULT_DEDUPLICATION_POSITION_TOLERANCE_M)),
		EPSILON)
	var station_tolerance: float = maxf(
		float(options.get("deduplication_station_tolerance_m", DEFAULT_DEDUPLICATION_STATION_TOLERANCE_M)),
		EPSILON)

	var pair_results: Array[Dictionary] = []
	var all_candidates: Array[Dictionary] = []
	var rejected_pairs: Array[Dictionary] = []
	var geometry_pair_count: int = 0
	var intersection_query_count: int = 0
	var closest_pair_query_count: int = 0
	var invalid_query_count: int = 0

	for pair_index in range(lane_pairs.size()):
		var pair_value: Variant = lane_pairs[pair_index]
		if not (pair_value is Dictionary):
			rejected_pairs.append({
				"pair_index": pair_index,
				"reason": "lane_pair_record_is_not_a_dictionary",
			})
			continue
		var lane_pair: Dictionary = pair_value
		var pair_geometry: Dictionary = LanePathGeometry.build_lane_pair_geometry(
			lane_pair, tangent_extension_m)
		if not bool(pair_geometry.get("valid", false)):
			rejected_pairs.append({
				"pair_index": pair_index,
				"pair_id": str(lane_pair.get("pair_id", "")),
				"reason": str(pair_geometry.get("reason", "lane_pair_geometry_invalid")),
			})
			continue

		var pair_candidates: Array[Dictionary] = []
		var pair_geometry_results: Array[Dictionary] = []
		var incoming_geometry: Dictionary = pair_geometry["incoming_geometry"]
		var outgoing_geometry: Dictionary = pair_geometry["outgoing_geometry"]
		var incoming_spans: Array = incoming_geometry["spans"]
		var outgoing_spans: Array = outgoing_geometry["spans"]
		var incoming_tangent: Dictionary = incoming_geometry["junction_port_tangent"]
		var outgoing_tangent: Dictionary = outgoing_geometry["junction_port_tangent"]

		# 1. Every source offset-span pair.
		for incoming_span_value in incoming_spans:
			var incoming_span: Dictionary = incoming_span_value
			for outgoing_span_value in outgoing_spans:
				var outgoing_span: Dictionary = outgoing_span_value
				var combo_id: String = "curve_curve:%s:%s" % [
					str(incoming_span["span_id"]), str(outgoing_span["span_id"])]
				var combo_result: Dictionary = _evaluate_curve_curve_pair(
					lane_pair, incoming_span, outgoing_span, search_center,
					max_search_radius_m, solver_options, combo_id,
					pair_candidates, position_tolerance, station_tolerance)
				pair_geometry_results.append(combo_result)
				geometry_pair_count += 1
				intersection_query_count += 1
				closest_pair_query_count += 1
				if not bool(combo_result.get("valid", false)):
					invalid_query_count += 1

		# 2. Incoming road spans against the outgoing lane's inward port tangent.
		for incoming_span_value in incoming_spans:
			var incoming_span: Dictionary = incoming_span_value
			var combo_id: String = "incoming_curve_outgoing_tangent:%s" % str(incoming_span["span_id"])
			var combo_result: Dictionary = _evaluate_curve_tangent_pair(
				lane_pair, incoming_span, outgoing_geometry, true, search_center,
				max_search_radius_m, solver_options, combo_id,
				pair_candidates, position_tolerance, station_tolerance)
			pair_geometry_results.append(combo_result)
			geometry_pair_count += 1
			intersection_query_count += 1
			closest_pair_query_count += 1
			if not bool(combo_result.get("valid", false)):
				invalid_query_count += 1

		# 3. Incoming port tangent against every outgoing source span.
		for outgoing_span_value in outgoing_spans:
			var outgoing_span: Dictionary = outgoing_span_value
			var combo_id: String = "incoming_tangent_outgoing_curve:%s" % str(outgoing_span["span_id"])
			var combo_result: Dictionary = _evaluate_curve_tangent_pair(
				lane_pair, outgoing_span, incoming_geometry, false, search_center,
				max_search_radius_m, solver_options, combo_id,
				pair_candidates, position_tolerance, station_tolerance)
			pair_geometry_results.append(combo_result)
			geometry_pair_count += 1
			intersection_query_count += 1
			closest_pair_query_count += 1
			if not bool(combo_result.get("valid", false)):
				invalid_query_count += 1

		# 4. The two finite inward tangent continuations.
		var tangent_combo_id: String = "tangent_tangent:%s:%s" % [
			str(incoming_tangent.get("id", "incoming_tangent")),
			str(outgoing_tangent.get("id", "outgoing_tangent"))]
		var tangent_result: Dictionary = _evaluate_tangent_pair(
			lane_pair, incoming_geometry, outgoing_geometry, search_center,
			max_search_radius_m, solver_options, tangent_combo_id,
			pair_candidates, position_tolerance, station_tolerance)
		pair_geometry_results.append(tangent_result)
		geometry_pair_count += 1
		intersection_query_count += 1
		closest_pair_query_count += 1
		if not bool(tangent_result.get("valid", false)):
			invalid_query_count += 1

		pair_candidates.sort_custom(_candidate_sort)
		var pair_result: Dictionary = {
			"valid": true,
			"status": "evaluated" if not pair_candidates.is_empty() else "no_candidates_within_bounds",
			"pair_id": str(pair_geometry.get("pair_id", lane_pair.get("pair_id", ""))),
			"pair_index": int(lane_pair.get("pair_index", pair_index)),
			"incoming_lane_id": str(pair_geometry["incoming_lane_id"]),
			"outgoing_lane_id": str(pair_geometry["outgoing_lane_id"]),
			"incoming_approach_id": str(pair_geometry["incoming_approach_id"]),
			"outgoing_approach_id": str(pair_geometry["outgoing_approach_id"]),
			"geometry_pair_count": pair_geometry_results.size(),
			"candidate_count": pair_candidates.size(),
			"intersection_candidate_count": _count_candidates_of_kind(pair_candidates, "intersection"),
			"closest_approach_candidate_count": _count_candidates_of_kind(pair_candidates, "closest_approach"),
			"coincident_interval_candidate_count": _count_candidates_of_kind(pair_candidates, "coincident_interval"),
			"candidates": pair_candidates,
			"geometry_pair_results": pair_geometry_results,
			"is_read_only": true,
		}
		pair_results.append(pair_result)
		for candidate in pair_candidates:
			all_candidates.append(candidate)

	var candidate_intersections: int = _count_candidates_of_kind(all_candidates, "intersection")
	var candidate_closest: int = _count_candidates_of_kind(all_candidates, "closest_approach")
	var candidate_coincident: int = _count_candidates_of_kind(all_candidates, "coincident_interval")
	var status: String = "evaluated"
	if pair_results.is_empty() and rejected_pairs.is_empty():
		status = "no_lane_pairs"
	elif not rejected_pairs.is_empty() or invalid_query_count > 0:
		status = "completed_with_rejections"
	elif all_candidates.is_empty():
		status = "no_candidates_within_bounds"

	return {
		"valid": true,
		"status": status,
		"node_id": int(enumeration_result.get("node_id", -1)),
		"search_center": search_center,
		"max_search_radius_m": max_search_radius_m,
		"tangent_extension_m": tangent_extension_m,
		"pair_results": pair_results,
		"rejected_pairs": rejected_pairs,
		"candidates": all_candidates,
		"pair_count": pair_results.size(),
		"rejected_pair_count": rejected_pairs.size(),
		"geometry_pair_count": geometry_pair_count,
		"intersection_query_count": intersection_query_count,
		"closest_pair_query_count": closest_pair_query_count,
		"invalid_query_count": invalid_query_count,
		"candidate_count": all_candidates.size(),
		"intersection_candidate_count": candidate_intersections,
		"closest_approach_candidate_count": candidate_closest,
		"coincident_interval_candidate_count": candidate_coincident,
		"is_read_only": true,
	}


static func _evaluate_curve_curve_pair(
		lane_pair: Dictionary,
		incoming_span: Dictionary,
		outgoing_span: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		options: Dictionary,
		combo_id: String,
		candidates: Array[Dictionary],
		position_tolerance: float,
		station_tolerance: float) -> Dictionary:
	var solver_options: Dictionary = options.duplicate()
	solver_options["curve_a_id"] = str(incoming_span["span_id"])
	solver_options["curve_b_id"] = str(outgoing_span["span_id"])
	var intersection_result: Dictionary = Solver.intersect_bounded_offset_curves(
		incoming_span["curve"], int(incoming_span["span_index"]),
		float(incoming_span["native_lateral_offset_m"]),
		outgoing_span["curve"], int(outgoing_span["span_index"]),
		float(outgoing_span["native_lateral_offset_m"]),
		search_center, max_search_radius_m,
		float(incoming_span.get("curve_t_min", 0.0)),
		float(incoming_span.get("curve_t_max", 1.0)),
		float(outgoing_span.get("curve_t_min", 0.0)),
		float(outgoing_span.get("curve_t_max", 1.0)), solver_options)
	var intersection_count: int = 0
	if bool(intersection_result.get("valid", false)):
		for intersection_value in intersection_result.get("intersections", []):
			var intersection: Dictionary = intersection_value
			var candidate: Dictionary = _make_candidate(
				lane_pair, "intersection", "offset_curve_curve", combo_id,
				_source_ref_for_span(incoming_span, float(intersection.get("t_a", 0.0))),
				_source_ref_for_span(outgoing_span, float(intersection.get("t_b", 0.0))),
				intersection["curve_position_a"], intersection["curve_position_b"],
				intersection, intersection_result.get("status", "intersections_found"))
			_append_unique_candidate(candidates, candidate, position_tolerance, station_tolerance)
			intersection_count += 1

	var closest_result: Dictionary = Solver.closest_bounded_offset_curve_pair(
		incoming_span["curve"], int(incoming_span["span_index"]),
		float(incoming_span["native_lateral_offset_m"]),
		outgoing_span["curve"], int(outgoing_span["span_index"]),
		float(outgoing_span["native_lateral_offset_m"]),
		search_center, max_search_radius_m,
		float(incoming_span.get("curve_t_min", 0.0)),
		float(incoming_span.get("curve_t_max", 1.0)),
		float(outgoing_span.get("curve_t_min", 0.0)),
		float(outgoing_span.get("curve_t_max", 1.0)), solver_options)
	var closest_count: int = 0
	if bool(closest_result.get("valid", false)) and bool(closest_result.get("has_pair", false)) \
			and not bool(closest_result.get("is_actual_intersection", false)):
		var minima: Array = closest_result.get("local_minima", [])
		if minima.is_empty():
			minima = [closest_result]
		for minimum_value in minima:
			var minimum: Dictionary = minimum_value
			var coincident: bool = bool(closest_result.get("is_coincident_interval", false))
			var kind: String = "coincident_interval" if coincident else "closest_approach"
			var candidate: Dictionary = _make_candidate(
				lane_pair, kind, "offset_curve_curve", combo_id,
				_source_ref_for_span(incoming_span, float(minimum.get("t_a", closest_result.get("t_a", 0.0)))),
				_source_ref_for_span(outgoing_span, float(minimum.get("t_b", closest_result.get("t_b", 0.0)))),
				minimum.get("position_a", closest_result.get("position_a", Vector3.ZERO)),
				minimum.get("position_b", closest_result.get("position_b", Vector3.ZERO)),
				minimum, closest_result.get("status", "closest_pair"))
			_append_unique_candidate(candidates, candidate, position_tolerance, station_tolerance)
			closest_count += 1

	return _geometry_query_summary(
		combo_id, "offset_curve_curve", intersection_result, closest_result,
		intersection_count, closest_count)


## `curve_is_incoming` controls canonical side order in the aggregated result.
## Solver APIs always return the offset curve first and tangent second.
static func _evaluate_curve_tangent_pair(
		lane_pair: Dictionary,
		curve_span: Dictionary,
		tangent_geometry: Dictionary,
		curve_is_incoming: bool,
		search_center: Vector3,
		max_search_radius_m: float,
		options: Dictionary,
		combo_id: String,
		candidates: Array[Dictionary],
		position_tolerance: float,
		station_tolerance: float) -> Dictionary:
	var tangent_path: Dictionary = tangent_geometry["junction_port_tangent"]
	var solver_options: Dictionary = options.duplicate()
	solver_options["curve_id"] = str(curve_span["span_id"])
	solver_options["tangent_id"] = str(tangent_path.get("id", "junction_tangent"))
	var intersection_result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve_span["curve"], int(curve_span["span_index"]),
		float(curve_span["native_lateral_offset_m"]), tangent_path,
		search_center, max_search_radius_m,
		float(curve_span.get("curve_t_min", 0.0)),
		float(curve_span.get("curve_t_max", 1.0)), solver_options)
	var intersection_count: int = 0
	if bool(intersection_result.get("valid", false)):
		for intersection_value in intersection_result.get("intersections", []):
			var intersection: Dictionary = intersection_value
			var curve_position: Vector3 = intersection["curve_position"]
			var tangent_position: Vector3 = intersection["tangent_position"]
			var curve_source: Dictionary = _source_ref_for_span(
				curve_span, float(intersection.get("t", 0.0)))
			var tangent_source: Dictionary = _source_ref_for_tangent(
				tangent_geometry, float(intersection.get("tangent_station_m", 0.0)),
				"outgoing" if curve_is_incoming else "incoming")
			var source_a: Dictionary = curve_source if curve_is_incoming else tangent_source
			var source_b: Dictionary = tangent_source if curve_is_incoming else curve_source
			var position_a: Vector3 = curve_position if curve_is_incoming else tangent_position
			var position_b: Vector3 = tangent_position if curve_is_incoming else curve_position
			var candidate: Dictionary = _make_candidate(
				lane_pair, "intersection", "offset_curve_tangent", combo_id,
				source_a, source_b, position_a, position_b,
				intersection, intersection_result.get("status", "intersections_found"))
			_append_unique_candidate(candidates, candidate, position_tolerance, station_tolerance)
			intersection_count += 1

	var closest_result: Dictionary = Solver.closest_bounded_offset_curve_line_pair(
		curve_span["curve"], int(curve_span["span_index"]),
		float(curve_span["native_lateral_offset_m"]), tangent_path,
		search_center, max_search_radius_m,
		float(curve_span.get("curve_t_min", 0.0)),
		float(curve_span.get("curve_t_max", 1.0)), solver_options)
	var closest_count: int = 0
	if bool(closest_result.get("valid", false)) and bool(closest_result.get("has_pair", false)) \
			and not bool(closest_result.get("is_actual_intersection", false)):
		var minima: Array = closest_result.get("local_minima", [])
		if minima.is_empty():
			minima = [closest_result]
		for minimum_value in minima:
			var minimum: Dictionary = minimum_value
			var curve_position: Vector3 = minimum.get(
				"curve_position", closest_result.get("curve_position", Vector3.ZERO))
			var tangent_position: Vector3 = minimum.get(
				"tangent_position", closest_result.get("tangent_position", Vector3.ZERO))
			var curve_source: Dictionary = _source_ref_for_span(
				curve_span, float(minimum.get("t", closest_result.get("t", 0.0))))
			var tangent_source: Dictionary = _source_ref_for_tangent(
				tangent_geometry, float(minimum.get("tangent_station_m", closest_result.get("tangent_station_m", 0.0))),
				"outgoing" if curve_is_incoming else "incoming")
			var source_a: Dictionary = curve_source if curve_is_incoming else tangent_source
			var source_b: Dictionary = tangent_source if curve_is_incoming else curve_source
			var position_a: Vector3 = curve_position if curve_is_incoming else tangent_position
			var position_b: Vector3 = tangent_position if curve_is_incoming else curve_position
			var coincident: bool = bool(closest_result.get("is_coincident_interval", false))
			var kind: String = "coincident_interval" if coincident else "closest_approach"
			var candidate: Dictionary = _make_candidate(
				lane_pair, kind, "offset_curve_tangent", combo_id,
				source_a, source_b, position_a, position_b,
				minimum, closest_result.get("status", "closest_pair"))
			_append_unique_candidate(candidates, candidate, position_tolerance, station_tolerance)
			closest_count += 1

	return _geometry_query_summary(
		combo_id, "offset_curve_tangent", intersection_result, closest_result,
		intersection_count, closest_count)


static func _evaluate_tangent_pair(
		lane_pair: Dictionary,
		incoming_geometry: Dictionary,
		outgoing_geometry: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		options: Dictionary,
		combo_id: String,
		candidates: Array[Dictionary],
		position_tolerance: float,
		station_tolerance: float) -> Dictionary:
	var line_a: Dictionary = incoming_geometry["junction_port_tangent"]
	var line_b: Dictionary = outgoing_geometry["junction_port_tangent"]
	var intersection_result: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, search_center, max_search_radius_m, options)
	var intersection_count: int = 0
	if bool(intersection_result.get("valid", false)) and bool(intersection_result.get("has_intersection", false)):
		var station_a: float = float(intersection_result.get("station_a_m", 0.0))
		var station_b: float = float(intersection_result.get("station_b_m", 0.0))
		var source_a: Dictionary = _source_ref_for_tangent(incoming_geometry, station_a, "incoming")
		var source_b: Dictionary = _source_ref_for_tangent(outgoing_geometry, station_b, "outgoing")
		var candidate: Dictionary = _make_candidate(
			lane_pair, "intersection", "tangent_tangent", combo_id,
			source_a, source_b,
			intersection_result["position_a"], intersection_result["position_b"],
			intersection_result, intersection_result.get("status", "intersection"))
		_append_unique_candidate(candidates, candidate, position_tolerance, station_tolerance)
		intersection_count += 1

	var closest_result: Dictionary = Solver.closest_bounded_line_pair(
		line_a, line_b, search_center, max_search_radius_m, options)
	var closest_count: int = 0
	if bool(closest_result.get("valid", false)) and bool(closest_result.get("has_pair", false)) \
			and not bool(closest_result.get("is_actual_intersection", false)):
		var station_a: float = float(closest_result.get("station_a_m", 0.0))
		var station_b: float = float(closest_result.get("station_b_m", 0.0))
		var candidate: Dictionary = _make_candidate(
			lane_pair, "closest_approach", "tangent_tangent", combo_id,
			_source_ref_for_tangent(incoming_geometry, station_a, "incoming"),
			_source_ref_for_tangent(outgoing_geometry, station_b, "outgoing"),
			closest_result["position_a"], closest_result["position_b"],
			closest_result, closest_result.get("status", "closest_pair"))
		_append_unique_candidate(candidates, candidate, position_tolerance, station_tolerance)
		closest_count += 1

	return _geometry_query_summary(
		combo_id, "tangent_tangent", intersection_result, closest_result,
		intersection_count, closest_count)


static func _make_candidate(
		lane_pair: Dictionary,
		candidate_kind: String,
		geometry_pair_type: String,
		geometry_pair_id: String,
		source_a: Dictionary,
		source_b: Dictionary,
		position_a: Vector3,
		position_b: Vector3,
		solver_candidate: Dictionary,
		solver_status: String) -> Dictionary:
	var horizontal_separation: float = Vector2(
		position_a.x - position_b.x, position_a.z - position_b.z).length()
	var vertical_separation: float = absf(position_a.y - position_b.y)
	var midpoint: Vector3 = (position_a + position_b) * 0.5
	var horizontal_value: Variant = solver_candidate.get("horizontal_residual_m",
		solver_candidate.get("horizontal_separation_m", horizontal_separation))
	var vertical_value: Variant = solver_candidate.get("vertical_separation_m", vertical_separation)
	var station_a_mm: int = roundi(float(source_a.get("path_station_m", 0.0)) * 1000.0)
	var station_b_mm: int = roundi(float(source_b.get("path_station_m", 0.0)) * 1000.0)
	return {
		"candidate_id": "%s:%s:%s:%d:%d" % [
			str(lane_pair.get("pair_id", "pair")), geometry_pair_id, candidate_kind,
			station_a_mm, station_b_mm],
		"candidate_kind": candidate_kind,
		"geometry_pair_type": geometry_pair_type,
		"geometry_pair_ids": [geometry_pair_id],
		"pair_id": str(lane_pair.get("pair_id", "")),
		"incoming_lane_id": str(lane_pair.get("incoming_lane_id", "")),
		"outgoing_lane_id": str(lane_pair.get("outgoing_lane_id", "")),
		"incoming_approach_id": str(lane_pair.get("incoming_approach_id", "")),
		"outgoing_approach_id": str(lane_pair.get("outgoing_approach_id", "")),
		"source_incoming": source_a,
		"source_outgoing": source_b,
		"position_incoming": position_a,
		"position_outgoing": position_b,
		"point_xz": Vector2(midpoint.x, midpoint.z),
		"midpoint_3d": midpoint,
		"horizontal_separation_m": float(horizontal_value),
		"vertical_separation_m": float(vertical_value),
		"distance_from_search_center_m": float(solver_candidate.get("distance_from_search_center_m", INF)),
		"elevation_compatible": bool(solver_candidate.get("elevation_compatible", false)),
		"is_grade_separated": bool(solver_candidate.get("is_grade_separated", false)),
		"is_actual_intersection": bool(solver_candidate.get("is_actual_intersection", candidate_kind == "intersection")),
		"is_coincident_interval": bool(solver_candidate.get("is_coincident_interval", candidate_kind == "coincident_interval")),
		"solver_status": str(solver_status),
		"solver_candidate": solver_candidate,
	}


static func _source_ref_for_span(span: Dictionary, curve_t: float) -> Dictionary:
	var curve: Curve3D = span["curve"]
	var span_index: int = int(span["span_index"])
	var native_distance: float = CurveMath.parameter_to_distance(curve, span_index, curve_t)
	var native_start: float = CurveMath.parameter_to_distance(curve, span_index, 0.0)
	var native_end: float = CurveMath.parameter_to_distance(curve, span_index, 1.0)
	var path_station: float
	if bool(span.get("segment_from_is_start", true)):
		path_station = float(span["path_start_distance_m"]) + native_distance - native_start
	else:
		path_station = float(span["path_start_distance_m"]) + native_end - native_distance
	return {
		"geometry_type": "offset_curve_span",
		"lane_id": str(span.get("lane_id", "")),
		"approach_id": str(span.get("approach_id", "")),
		"movement_role": str(span.get("movement_role", "")),
		"span_id": str(span.get("span_id", "")),
		"segment": span.get("segment"),
		"segment_uid": int(span.get("segment_uid", 0)),
		"segment_instance_id": int(span.get("segment_instance_id", 0)),
		"segment_path_index": int(span.get("segment_path_index", -1)),
		"path_span_index": int(span.get("path_span_index", -1)),
		"source_span_index": span_index,
		"source_lane_index": int(span.get("source_lane_index", -1)),
		"source_lane_direction": str(span.get("source_lane_direction", "")),
		"path_lane_direction": str(span.get("path_lane_direction", "")),
		"segment_from_is_start": bool(span.get("segment_from_is_start", true)),
		"curve_t": curve_t,
		"native_lateral_offset_m": float(span.get("native_lateral_offset_m", 0.0)),
		"path_station_m": path_station,
	}


static func _source_ref_for_tangent(
		lane_geometry: Dictionary,
		tangent_station_m: float,
		movement_role: String) -> Dictionary:
	var tangent_path: Dictionary = lane_geometry["junction_port_tangent"]
	var port: Dictionary = lane_geometry.get("junction_port", {})
	var segment: Variant = port.get("segment")
	var path_station: float = -tangent_station_m
	return {
		"geometry_type": "junction_port_tangent",
		"lane_id": str(lane_geometry.get("lane_id", "")),
		"approach_id": str(lane_geometry.get("approach_id", "")),
		"movement_role": movement_role,
		"tangent_id": str(tangent_path.get("id", "")),
		"segment": segment,
		"segment_uid": int(port.get("segment_uid", 0)),
		"segment_instance_id": int(port.get("segment_instance_id", 0)),
		"source_lane_index": int(port.get("source_lane_index", lane_geometry.get("source_lane_index", -1))),
		"native_lateral_offset_m": float(port.get("native_lateral_offset_m", lane_geometry.get("native_lateral_offset_m", 0.0))),
		"path_lateral_offset_m": float(port.get("path_lateral_offset_m", lane_geometry.get("path_lateral_offset_m", 0.0))),
		"source_span_index": int(port.get("span_index", -1)),
		"curve_t": float(port.get("t", 0.0)),
		"tangent_station_m": tangent_station_m,
		"path_station_m": path_station,
	}


static func _geometry_query_summary(
		combo_id: String,
		geometry_pair_type: String,
		intersection_result: Dictionary,
		closest_result: Dictionary,
		intersection_count: int,
		closest_count: int) -> Dictionary:
	return {
		"valid": bool(intersection_result.get("valid", false)) \
				and bool(closest_result.get("valid", false)),
		"geometry_pair_id": combo_id,
		"geometry_pair_type": geometry_pair_type,
		"intersection_status": str(intersection_result.get("status", "missing")),
		"closest_pair_status": str(closest_result.get("status", "missing")),
		"intersection_count": intersection_count,
		"closest_candidate_count": closest_count,
		"intersection_result": intersection_result,
		"closest_pair_result": closest_result,
	}


static func _append_unique_candidate(
		candidates: Array[Dictionary],
		candidate: Dictionary,
		position_tolerance: float,
		station_tolerance: float) -> void:
	for existing_index in range(candidates.size()):
		var existing: Dictionary = candidates[existing_index]
		if str(existing.get("candidate_kind", "")) != str(candidate.get("candidate_kind", "")):
			continue
		var existing_a: Vector3 = existing["position_incoming"]
		var existing_b: Vector3 = existing["position_outgoing"]
		var candidate_a: Vector3 = candidate["position_incoming"]
		var candidate_b: Vector3 = candidate["position_outgoing"]
		if Vector2(existing_a.x, existing_a.z).distance_to(Vector2(candidate_a.x, candidate_a.z)) > position_tolerance:
			continue
		if Vector2(existing_b.x, existing_b.z).distance_to(Vector2(candidate_b.x, candidate_b.z)) > position_tolerance:
			continue
		var existing_source_a: Dictionary = existing["source_incoming"]
		var existing_source_b: Dictionary = existing["source_outgoing"]
		var candidate_source_a: Dictionary = candidate["source_incoming"]
		var candidate_source_b: Dictionary = candidate["source_outgoing"]
		if absf(float(existing_source_a.get("path_station_m", INF)) - float(candidate_source_a.get("path_station_m", -INF))) > station_tolerance:
			continue
		if absf(float(existing_source_b.get("path_station_m", INF)) - float(candidate_source_b.get("path_station_m", -INF))) > station_tolerance:
			continue
		var geometry_ids: Array = existing.get("geometry_pair_ids", [])
		var new_id: String = str(candidate.get("geometry_pair_ids", [""])[0])
		if not geometry_ids.has(new_id):
			geometry_ids.append(new_id)
		existing["geometry_pair_ids"] = geometry_ids
		existing["duplicate_geometry_pair_count"] = int(existing.get("duplicate_geometry_pair_count", 0)) + 1
		candidates[existing_index] = existing
		return
	candidate["duplicate_geometry_pair_count"] = 0
	candidates.append(candidate)


static func _candidate_sort(a: Dictionary, b: Dictionary) -> bool:
	var kind_order: Dictionary = {"intersection": 0, "coincident_interval": 1, "closest_approach": 2}
	var order_a: int = int(kind_order.get(str(a.get("candidate_kind", "")), 99))
	var order_b: int = int(kind_order.get(str(b.get("candidate_kind", "")), 99))
	if order_a != order_b:
		return order_a < order_b
	var distance_a: float = float(a.get("distance_from_search_center_m", INF))
	var distance_b: float = float(b.get("distance_from_search_center_m", INF))
	if absf(distance_a - distance_b) > 0.000001:
		return distance_a < distance_b
	return str(a.get("candidate_id", "")) < str(b.get("candidate_id", ""))


static func _count_candidates_of_kind(candidates: Array, kind: String) -> int:
	var count: int = 0
	for candidate_value in candidates:
		if candidate_value is Dictionary and str(candidate_value.get("candidate_kind", "")) == kind:
			count += 1
	return count


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"pair_results": [],
		"candidates": [],
		"is_read_only": true,
	}


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)


static func _is_finite_vector3(value: Vector3) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y) and _is_finite_float(value.z)
