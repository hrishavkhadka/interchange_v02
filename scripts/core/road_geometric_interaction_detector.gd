class_name RoadGeometricInteractionDetector
extends RefCounted

## Read-only geometric candidate detection for a proposed road centreline.
## Step 4B1 only: detects projected Curve3D centreline intersections and checks
## vertical separation at the refined intersection. Physical road-footprint
## overlaps and existing-junction footprint entry are implemented separately.

const DEFAULT_SAMPLE_STEP_M: float = 0.75
const MIN_SAMPLE_STEP_M: float = 0.1
const MAX_SAMPLES_PER_CURVE: int = 8192
const BROAD_PHASE_PADDING_M: float = 0.05
const PARALLEL_EPSILON: float = 0.0000001
const INTERSECTION_RESIDUAL_TOLERANCE_M: float = 0.05
const DEDUPLICATION_TOLERANCE_M: float = 0.15
const DEFAULT_GRADE_SEPARATION_CLEARANCE_M: float = 5.0
const NEWTON_MAX_ITERATIONS: int = 16
const NEWTON_MAX_DISTANCE_STEP_M: float = 2.0


## Returns all projected centreline crossings between `candidate_curve` and the
## supplied existing RoadSegments. The graph and source curves are not changed.
##
## Options:
## - sample_step_m: coarse chord spacing used only to locate candidate intervals.
## - grade_separation_clearance_m: vertical clearance at/above which a crossing
##   is treated as grade-separated (default: the project's existing 5.0 m rule).
##
## Every returned candidate retains both curve positions and arc-length stations.
## A grade-separated crossing is reported for diagnostics but is not a junction
## candidate. Mere proximity / near misses are not returned in this substep.
static func detect_centerline_interactions(
		candidate_curve: Curve3D,
		existing_segments: Array,
		options: Dictionary = {}) -> Dictionary:
	if candidate_curve == null or candidate_curve.point_count < 2:
		return _invalid_result("candidate_curve_is_invalid")

	var sample_step: float = maxf(
		MIN_SAMPLE_STEP_M,
		float(options.get("sample_step_m", DEFAULT_SAMPLE_STEP_M)))
	var grade_clearance: float = maxf(
		0.0,
		float(options.get(
			"grade_separation_clearance_m", DEFAULT_GRADE_SEPARATION_CLEARANCE_M)))
	var candidate_length: float = CurveMath.get_arc_length(candidate_curve)
	if candidate_length <= 0.0001:
		return _invalid_result("candidate_curve_has_no_length")

	var candidate_bounds: Rect2 = _curve_control_bounds_xz(candidate_curve).grow(
		BROAD_PHASE_PADDING_M)
	var candidate_samples: Array[Dictionary] = _sample_curve(candidate_curve, candidate_length, sample_step)
	if candidate_samples.size() < 2:
		return _invalid_result("candidate_curve_could_not_be_sampled")

	var candidates: Array[Dictionary] = []
	var segments_checked: int = 0
	var broad_phase_rejected: int = 0
	var invalid_segments: int = 0
	var duplicate_segments: Dictionary = {}

	for segment_value in existing_segments:
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			invalid_segments += 1
			continue
		var existing_segment: RoadSegment = segment_value
		var instance_id: int = existing_segment.get_instance_id()
		if duplicate_segments.has(instance_id):
			continue
		duplicate_segments[instance_id] = true
		if existing_segment.curve == null or existing_segment.curve.point_count < 2:
			invalid_segments += 1
			continue

		var existing_curve: Curve3D = existing_segment.curve
		var existing_bounds: Rect2 = _curve_control_bounds_xz(existing_curve).grow(
			BROAD_PHASE_PADDING_M)
		if not candidate_bounds.intersects(existing_bounds, true):
			broad_phase_rejected += 1
			continue

		var existing_length: float = CurveMath.get_arc_length(existing_curve)
		if existing_length <= 0.0001:
			invalid_segments += 1
			continue
		var existing_samples: Array[Dictionary] = _sample_curve(
			existing_curve, existing_length, sample_step)
		if existing_samples.size() < 2:
			invalid_segments += 1
			continue

		segments_checked += 1
		var segment_candidates: Array[Dictionary] = _find_curve_polyline_crossings(
			candidate_curve,
			existing_curve,
			candidate_length,
			existing_length,
			candidate_samples,
			existing_samples,
			grade_clearance,
			existing_segment)
		for candidate in segment_candidates:
			if not _contains_duplicate_candidate(candidates, candidate):
				candidates.append(candidate)

	candidates.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		return float(a["candidate_distance_m"]) < float(b["candidate_distance_m"])
	)
	return {
		"valid": true,
		"candidates": candidates,
		"candidate_count": candidates.size(),
		"segments_checked": segments_checked,
		"broad_phase_rejected": broad_phase_rejected,
		"invalid_segments": invalid_segments,
		"sample_step_m": sample_step,
		"grade_separation_clearance_m": grade_clearance,
		"read_only": true,
	}


static func _find_curve_polyline_crossings(
		candidate_curve: Curve3D,
		existing_curve: Curve3D,
		candidate_length: float,
		existing_length: float,
		candidate_samples: Array[Dictionary],
		existing_samples: Array[Dictionary],
		grade_clearance: float,
		existing_segment: RoadSegment) -> Array[Dictionary]:
	var result: Array[Dictionary] = []
	for candidate_index in range(candidate_samples.size() - 1):
		var candidate_start: Dictionary = candidate_samples[candidate_index]
		var candidate_end: Dictionary = candidate_samples[candidate_index + 1]
		var a0: Vector2 = _to_xz(candidate_start["position"])
		var a1: Vector2 = _to_xz(candidate_end["position"])
		var a_bounds: Rect2 = _segment_bounds(a0, a1).grow(BROAD_PHASE_PADDING_M)

		for existing_index in range(existing_samples.size() - 1):
			var existing_start: Dictionary = existing_samples[existing_index]
			var existing_end: Dictionary = existing_samples[existing_index + 1]
			var b0: Vector2 = _to_xz(existing_start["position"])
			var b1: Vector2 = _to_xz(existing_end["position"])
			if not a_bounds.intersects(
					_segment_bounds(b0, b1).grow(BROAD_PHASE_PADDING_M), true):
				continue

			var parameters: Dictionary = _line_intersection_parameters(a0, a1, b0, b1)
			if parameters.is_empty():
				continue

			var candidate_distance: float = lerpf(
				float(candidate_start["distance"]),
				float(candidate_end["distance"]),
				float(parameters["t_a"]))
			var existing_distance: float = lerpf(
				float(existing_start["distance"]),
				float(existing_end["distance"]),
				float(parameters["t_b"]))
			var refined: Dictionary = _refine_intersection(
				candidate_curve,
				existing_curve,
				candidate_length,
				existing_length,
				candidate_distance,
				existing_distance)
			if not bool(refined.get("valid", false)):
				continue

			var candidate_point: Vector3 = refined["point_a"]
			var existing_point: Vector3 = refined["point_b"]
			var vertical_separation: float = absf(candidate_point.y - existing_point.y)
			var is_grade_separated: bool = vertical_separation >= grade_clearance
			var candidate_mapping: Dictionary = CurveMath.distance_to_parameter(
				candidate_curve, float(refined["distance_a_m"]))
			var existing_mapping: Dictionary = CurveMath.distance_to_parameter(
				existing_curve, float(refined["distance_b_m"]))
			var classification: String = "grade_separated_crossing" if is_grade_separated \
				else "same_level_crossing"
			var reason: String = "vertical_clearance_meets_grade_separation" if is_grade_separated \
				else "same_level_centerline_intersection"
			var representative_point := Vector3(
				(candidate_point.x + existing_point.x) * 0.5,
				(candidate_point.y + existing_point.y) * 0.5,
				(candidate_point.z + existing_point.z) * 0.5)

			result.append({
				"kind": "centerline_intersection",
				"classification": classification,
				"reason": reason,
				"is_junction_candidate": not is_grade_separated,
				"is_grade_separated": is_grade_separated,
				"point": representative_point,
				"candidate_point": candidate_point,
				"existing_point": existing_point,
				"candidate_distance_m": float(refined["distance_a_m"]),
				"existing_distance_m": float(refined["distance_b_m"]),
				"candidate_span_index": int(candidate_mapping.get("segment_index", -1)),
				"candidate_t": float(candidate_mapping.get("t", 0.0)),
				"existing_span_index": int(existing_mapping.get("segment_index", -1)),
				"existing_t": float(existing_mapping.get("t", 0.0)),
				"horizontal_residual_m": float(refined["horizontal_residual_m"]),
				"vertical_separation_m": vertical_separation,
				"existing_segment_uid": existing_segment.uid,
				"existing_segment": existing_segment,
			})
	return result


static func _refine_intersection(
		curve_a: Curve3D,
		curve_b: Curve3D,
		length_a: float,
		length_b: float,
		initial_distance_a: float,
		initial_distance_b: float) -> Dictionary:
	var distance_a: float = clampf(initial_distance_a, 0.0, length_a)
	var distance_b: float = clampf(initial_distance_b, 0.0, length_b)
	for _iteration in range(NEWTON_MAX_ITERATIONS):
		var sample_a: Dictionary = CurveMath.sample_at_distance(curve_a, distance_a)
		var sample_b: Dictionary = CurveMath.sample_at_distance(curve_b, distance_b)
		if not bool(sample_a.get("valid", false)) or not bool(sample_b.get("valid", false)):
			return {"valid": false, "reason": "curve_sample_failed"}
		var point_a: Vector3 = sample_a["position"]
		var point_b: Vector3 = sample_b["position"]
		var difference: Vector2 = _to_xz(point_a) - _to_xz(point_b)
		if difference.length() <= 0.0005:
			break

		var tangent_a_value: Vector3 = sample_a["tangent"]
		var tangent_b_value: Vector3 = sample_b["tangent"]
		var tangent_a := Vector2(tangent_a_value.x, tangent_a_value.z)
		var tangent_b := Vector2(tangent_b_value.x, tangent_b_value.z)
		if tangent_a.length_squared() <= 0.00000001 or tangent_b.length_squared() <= 0.00000001:
			break
		var determinant: float = _cross2(tangent_a, tangent_b)
		if absf(determinant) <= PARALLEL_EPSILON:
			break

		var delta_a: float = -_cross2(difference, tangent_b) / determinant
		var delta_b: float = -_cross2(difference, tangent_a) / determinant
		delta_a = clampf(delta_a, -NEWTON_MAX_DISTANCE_STEP_M, NEWTON_MAX_DISTANCE_STEP_M)
		delta_b = clampf(delta_b, -NEWTON_MAX_DISTANCE_STEP_M, NEWTON_MAX_DISTANCE_STEP_M)
		var next_a: float = clampf(distance_a + delta_a, 0.0, length_a)
		var next_b: float = clampf(distance_b + delta_b, 0.0, length_b)
		if absf(next_a - distance_a) + absf(next_b - distance_b) <= 0.000001:
			break
		distance_a = next_a
		distance_b = next_b

	var final_a: Dictionary = CurveMath.sample_at_distance(curve_a, distance_a)
	var final_b: Dictionary = CurveMath.sample_at_distance(curve_b, distance_b)
	if not bool(final_a.get("valid", false)) or not bool(final_b.get("valid", false)):
		return {"valid": false, "reason": "final_curve_sample_failed"}
	var final_point_a: Vector3 = final_a["position"]
	var final_point_b: Vector3 = final_b["position"]
	var residual: float = Vector2(
		final_point_a.x - final_point_b.x,
		final_point_a.z - final_point_b.z).length()
	if residual > INTERSECTION_RESIDUAL_TOLERANCE_M:
		return {"valid": false, "reason": "intersection_refinement_residual_too_large"}
	return {
		"valid": true,
		"point_a": final_point_a,
		"point_b": final_point_b,
		"distance_a_m": distance_a,
		"distance_b_m": distance_b,
		"horizontal_residual_m": residual,
	}


static func _sample_curve(curve: Curve3D, curve_length: float, sample_step: float) -> Array[Dictionary]:
	var samples: Array[Dictionary] = []
	# Baked points are used only to locate candidate chord pairs. Every accepted
	# crossing is refined afterwards against CurveMath's original cubic geometry.
	# Using Curve3D's baked arc map here avoids repeatedly inverting the exact
	# arc-length integral for thousands of coarse search samples.
	var baked_length: float = curve.get_baked_length()
	if baked_length <= 0.0001:
		return samples
	var requested_steps: int = maxi(1, int(ceil(curve_length / sample_step)))
	var steps: int = mini(requested_steps, MAX_SAMPLES_PER_CURVE)
	for sample_index in range(steps + 1):
		var ratio: float = float(sample_index) / float(steps)
		var baked_distance: float = baked_length * ratio
		var approximate_exact_distance: float = curve_length * ratio
		var position: Vector3 = curve.sample_baked(baked_distance)
		samples.append({
			"distance": approximate_exact_distance,
			"position": position,
		})
	return samples


static func _curve_control_bounds_xz(curve: Curve3D) -> Rect2:
	if curve == null or curve.point_count < 2:
		return Rect2()
	var first_point: Vector3 = curve.get_point_position(0)
	var min_x: float = first_point.x
	var max_x: float = first_point.x
	var min_z: float = first_point.z
	var max_z: float = first_point.z
	for span_index in range(curve.point_count - 1):
		var p0: Vector3 = curve.get_point_position(span_index)
		var p1: Vector3 = p0 + curve.get_point_out(span_index)
		var p3: Vector3 = curve.get_point_position(span_index + 1)
		var p2: Vector3 = p3 + curve.get_point_in(span_index + 1)
		var control_points: Array[Vector3] = [p0, p1, p2, p3]
		for control_point: Vector3 in control_points:
			min_x = minf(min_x, control_point.x)
			max_x = maxf(max_x, control_point.x)
			min_z = minf(min_z, control_point.z)
			max_z = maxf(max_z, control_point.z)
	return Rect2(Vector2(min_x, min_z), Vector2(max_x - min_x, max_z - min_z))


static func _line_intersection_parameters(
		a0: Vector2, a1: Vector2, b0: Vector2, b1: Vector2) -> Dictionary:
	var direction_a: Vector2 = a1 - a0
	var direction_b: Vector2 = b1 - b0
	var determinant: float = _cross2(direction_a, direction_b)
	if absf(determinant) <= PARALLEL_EPSILON:
		return {}
	var offset: Vector2 = b0 - a0
	var parameter_a: float = _cross2(offset, direction_b) / determinant
	var parameter_b: float = _cross2(offset, direction_a) / determinant
	if parameter_a < -0.000001 or parameter_a > 1.000001 \
			or parameter_b < -0.000001 or parameter_b > 1.000001:
		return {}
	return {
		"t_a": clampf(parameter_a, 0.0, 1.0),
		"t_b": clampf(parameter_b, 0.0, 1.0),
	}


static func _segment_bounds(start: Vector2, finish: Vector2) -> Rect2:
	var minimum := Vector2(minf(start.x, finish.x), minf(start.y, finish.y))
	var maximum := Vector2(maxf(start.x, finish.x), maxf(start.y, finish.y))
	return Rect2(minimum, maximum - minimum)


static func _contains_duplicate_candidate(
		existing_candidates: Array[Dictionary], candidate: Dictionary) -> bool:
	for existing in existing_candidates:
		var existing_segment_value: Variant = existing.get("existing_segment")
		var candidate_segment_value: Variant = candidate.get("existing_segment")
		if existing_segment_value != candidate_segment_value:
			continue
		if float(existing["candidate_distance_m"]) > float(candidate["candidate_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		if float(candidate["candidate_distance_m"]) > float(existing["candidate_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		if float(existing["existing_distance_m"]) > float(candidate["existing_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		if float(candidate["existing_distance_m"]) > float(existing["existing_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		return true
	return false


static func _to_xz(point: Vector3) -> Vector2:
	return Vector2(point.x, point.z)


static func _cross2(a: Vector2, b: Vector2) -> float:
	return a.x * b.y - a.y * b.x


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"reason": reason,
		"candidates": [],
		"candidate_count": 0,
		"read_only": true,
	}
