class_name BoundedGeometryIntersections
extends RefCounted

## Bounded XZ intersection operations for finite tangent paths and mathematical offsets.
## Stations are signed horizontal metres measured from each line's origin along its
## normalized XZ direction. The Y component of `direction` supplies the grade.
## This class is calculation-only and does not create or modify road geometry.

const DEFAULT_PARALLEL_EPSILON: float = 0.000001
const DEFAULT_PARAMETER_EPSILON_M: float = 0.00001
const DEFAULT_RESIDUAL_TOLERANCE_M: float = 0.001
const DEFAULT_VERTICAL_TOLERANCE_M: float = 5.0
const DEFAULT_TIE_TOLERANCE_M: float = 0.000001
const SEARCH_DISK_SQUARED_EPSILON: float = 0.00000001
const INPUT_EPSILON: float = 0.000000001
const DEFAULT_OFFSET_CURVE_SAMPLE_COUNT: int = 96
const MIN_OFFSET_CURVE_SAMPLE_COUNT: int = 8
const MAX_OFFSET_CURVE_SAMPLE_COUNT: int = 1024
const DEFAULT_OFFSET_ROOT_VALUE_TOLERANCE_M: float = 0.000000001
const DEFAULT_OFFSET_SAMPLE_ROOT_TOLERANCE_M: float = 0.000000001
# Vector3/Curve3D coordinates use single-precision storage in standard Godot builds.
# A nominal double root can therefore appear as two extremely close sign-changing
# roots. Coalesce only stationary contacts within this much smaller tolerance;
# this remains far below the 0.5 mm near-miss regression.
const DEFAULT_OFFSET_TANGENT_CONTACT_TOLERANCE_M: float = 0.0000001
const DEFAULT_OFFSET_PARAMETER_TOLERANCE: float = 0.00000001
const DEFAULT_OFFSET_DUPLICATE_PARAMETER_TOLERANCE: float = 0.00001
const DEFAULT_OFFSET_STATIONARY_DERIVATIVE_TOLERANCE: float = 0.0000001
const DEFAULT_OFFSET_COINCIDENT_TOLERANCE_M: float = 0.00001
const DEFAULT_OFFSET_COINCIDENT_DERIVATIVE_TOLERANCE: float = 0.00001

const OffsetGeometry = preload("res://scripts/core/offset_curve_geometry.gd")


## Line dictionary contract:
## {
##   "origin": Vector3,
##   "direction": Vector3, # any non-zero 3D direction with non-zero XZ projection
##   "min_station_m": float,
##   "max_station_m": float,
##   "id": optional diagnostic identity
## }
## Stations are signed horizontal distances along the normalized XZ projection.
## `max_search_radius_m` clips both finite paths to a horizontal circle around
## `search_center` before an accepted intersection can be returned.
static func intersect_bounded_lines(
		line_a: Dictionary,
		line_b: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		options: Dictionary = {}) -> Dictionary:
	var prepared_a: Dictionary = _prepare_line(line_a, "line_a")
	if not bool(prepared_a.get("valid", false)):
		return prepared_a
	var prepared_b: Dictionary = _prepare_line(line_b, "line_b")
	if not bool(prepared_b.get("valid", false)):
		return prepared_b
	var bounds: Dictionary = _prepare_search_bounds(search_center, max_search_radius_m)
	if not bool(bounds.get("valid", false)):
		return bounds

	var parallel_epsilon: float = maxf(
		float(options.get("parallel_epsilon", DEFAULT_PARALLEL_EPSILON)), INPUT_EPSILON)
	var parameter_epsilon: float = maxf(
		float(options.get("parameter_tolerance_m", DEFAULT_PARAMETER_EPSILON_M)), INPUT_EPSILON)
	var residual_tolerance: float = maxf(
		float(options.get("residual_tolerance_m", DEFAULT_RESIDUAL_TOLERANCE_M)), INPUT_EPSILON)
	var vertical_tolerance: float = maxf(
		float(options.get("vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M)), 0.0)

	var direction_a: Vector2 = prepared_a["direction_xz"]
	var direction_b: Vector2 = prepared_b["direction_xz"]
	var origin_a_xz: Vector2 = _to_xz(prepared_a["origin"])
	var origin_b_xz: Vector2 = _to_xz(prepared_b["origin"])
	var delta: Vector2 = origin_b_xz - origin_a_xz
	var determinant: float = direction_a.cross(direction_b)

	if absf(determinant) <= parallel_epsilon:
		var lateral_separation: float = absf(delta.cross(direction_a))
		var is_collinear: bool = lateral_separation <= residual_tolerance
		return {
			"valid": true,
			"has_intersection": false,
			"status": "collinear" if is_collinear else "parallel",
			"relationship": "collinear" if is_collinear else "parallel",
			"lateral_separation_m": lateral_separation,
			"reason": "no_unique_finite_intersection",
			"line_a_id": prepared_a["id"],
			"line_b_id": prepared_b["id"],
		}

	var station_a: float = delta.cross(direction_b) / determinant
	var station_b: float = delta.cross(direction_a) / determinant
	if not _station_in_range(station_a, prepared_a, parameter_epsilon) \
			or not _station_in_range(station_b, prepared_b, parameter_epsilon):
		return {
			"valid": true,
			"has_intersection": false,
			"status": "outside_parameter_bounds",
			"station_a_m": station_a,
			"station_b_m": station_b,
			"line_a_id": prepared_a["id"],
			"line_b_id": prepared_b["id"],
		}

	var position_a: Vector3 = _position_at_station(prepared_a, station_a)
	var position_b: Vector3 = _position_at_station(prepared_b, station_b)
	var horizontal_residual: float = _to_xz(position_a).distance_to(_to_xz(position_b))
	if horizontal_residual > residual_tolerance:
		return {
			"valid": true,
			"has_intersection": false,
			"status": "refinement_residual_exceeded",
			"horizontal_residual_m": horizontal_residual,
			"station_a_m": station_a,
			"station_b_m": station_b,
			"line_a_id": prepared_a["id"],
			"line_b_id": prepared_b["id"],
		}

	var intersection_xz: Vector2 = (_to_xz(position_a) + _to_xz(position_b)) * 0.5
	var radius_distance: float = intersection_xz.distance_to(_to_xz(search_center))
	if radius_distance > max_search_radius_m + parameter_epsilon:
		return {
			"valid": true,
			"has_intersection": false,
			"status": "outside_search_radius",
			"station_a_m": station_a,
			"station_b_m": station_b,
			"distance_from_search_center_m": radius_distance,
			"line_a_id": prepared_a["id"],
			"line_b_id": prepared_b["id"],
		}

	var vertical_separation: float = absf(position_a.y - position_b.y)
	return {
		"valid": true,
		"has_intersection": true,
		"status": "intersection",
		"candidate_type": "tangent_tangent_intersection",
		"is_actual_intersection": true,
		"station_a_m": station_a,
		"station_b_m": station_b,
		"position_a": position_a,
		"position_b": position_b,
		"point_xz": intersection_xz,
		"midpoint_3d": (position_a + position_b) * 0.5,
		"horizontal_residual_m": horizontal_residual,
		"distance_from_search_center_m": radius_distance,
		"vertical_separation_m": vertical_separation,
		"elevation_compatible": vertical_separation < vertical_tolerance,
		"is_grade_separated": vertical_separation >= vertical_tolerance,
		"line_a_id": prepared_a["id"],
		"line_b_id": prepared_b["id"],
	}


## Returns a bounded closest pair for two finite line/tangent paths.
## Unlike an intersection, this result retains two distinct positions. Parallel
## paths with a shared longitudinal span have infinitely many equal minima; in
## that case the pair closest to `search_center` is chosen deterministically.
static func closest_bounded_line_pair(
		line_a: Dictionary,
		line_b: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		options: Dictionary = {}) -> Dictionary:
	var prepared_a: Dictionary = _prepare_line(line_a, "line_a")
	if not bool(prepared_a.get("valid", false)):
		return prepared_a
	var prepared_b: Dictionary = _prepare_line(line_b, "line_b")
	if not bool(prepared_b.get("valid", false)):
		return prepared_b
	var bounds: Dictionary = _prepare_search_bounds(search_center, max_search_radius_m)
	if not bool(bounds.get("valid", false)):
		return bounds

	var vertical_tolerance: float = maxf(
		float(options.get("vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M)), 0.0)
	var clipped_a: Dictionary = _clip_line_to_search_disk(prepared_a, search_center, max_search_radius_m)
	if not bool(clipped_a.get("valid", false)):
		return _no_pair_result("line_a_does_not_enter_search_radius", prepared_a, prepared_b)
	var clipped_b: Dictionary = _clip_line_to_search_disk(prepared_b, search_center, max_search_radius_m)
	if not bool(clipped_b.get("valid", false)):
		return _no_pair_result("line_b_does_not_enter_search_radius", prepared_a, prepared_b)

	# An actual bounded crossing is the unique zero-distance closest pair.
	var intersection: Dictionary = intersect_bounded_lines(
		line_a, line_b, search_center, max_search_radius_m, options)
	if bool(intersection.get("has_intersection", false)):
		return {
			"valid": true,
			"has_pair": true,
			"status": "closest_pair_at_intersection",
			"relationship": "intersecting",
			"candidate_type": "bounded_closest_pair",
			"is_actual_intersection": true,
			"station_a_m": intersection["station_a_m"],
			"station_b_m": intersection["station_b_m"],
			"position_a": intersection["position_a"],
			"position_b": intersection["position_b"],
			"midpoint_3d": intersection["midpoint_3d"],
			"horizontal_separation_m": 0.0,
			"vertical_separation_m": intersection["vertical_separation_m"],
			"elevation_compatible": intersection["elevation_compatible"],
			"is_grade_separated": intersection["is_grade_separated"],
			"line_a_id": prepared_a["id"],
			"line_b_id": prepared_b["id"],
		}

	var candidates: Array[Dictionary] = []
	var direction_a: Vector2 = prepared_a["direction_xz"]
	var direction_b: Vector2 = prepared_b["direction_xz"]
	var origin_a_xz: Vector2 = _to_xz(prepared_a["origin"])
	var origin_b_xz: Vector2 = _to_xz(prepared_b["origin"])
	var minimum_a: float = float(clipped_a["min_station_m"])
	var maximum_a: float = float(clipped_a["max_station_m"])
	var minimum_b: float = float(clipped_b["min_station_m"])
	var maximum_b: float = float(clipped_b["max_station_m"])

	# Project both finite A endpoints onto B.
	for station_a in [minimum_a, maximum_a]:
		var point_a_xz: Vector2 = origin_a_xz + direction_a * float(station_a)
		var station_b: float = clampf(
			(point_a_xz - origin_b_xz).dot(direction_b), minimum_b, maximum_b)
		_add_pair_candidate(candidates, prepared_a, prepared_b, float(station_a), station_b)

	# Project both finite B endpoints onto A.
	for station_b in [minimum_b, maximum_b]:
		var point_b_xz: Vector2 = origin_b_xz + direction_b * float(station_b)
		var station_a: float = clampf(
			(point_b_xz - origin_a_xz).dot(direction_a), minimum_a, maximum_a)
		_add_pair_candidate(candidates, prepared_a, prepared_b, station_a, float(station_b))

	# Add a centre-referenced candidate. This resolves the continuum of equally
	# close pairs for exactly parallel paths in favour of the local junction area.
	var center_xz: Vector2 = _to_xz(search_center)
	var center_station_a: float = clampf(
		(center_xz - origin_a_xz).dot(direction_a), minimum_a, maximum_a)
	var center_projection_xz: Vector2 = origin_a_xz + direction_a * center_station_a
	var center_station_b: float = clampf(
		(center_projection_xz - origin_b_xz).dot(direction_b), minimum_b, maximum_b)
	_add_pair_candidate(candidates, prepared_a, prepared_b, center_station_a, center_station_b)

	if candidates.is_empty():
		return _no_pair_result("no_candidate_pair_in_search_radius", prepared_a, prepared_b)

	var best: Dictionary = {}
	var best_separation: float = INF
	var best_center_distance: float = INF
	for candidate in candidates:
		var separation: float = float(candidate["horizontal_separation_m"])
		var midpoint: Vector3 = candidate["midpoint_3d"]
		var center_distance: float = _to_xz(midpoint).distance_to(center_xz)
		if separation < best_separation - DEFAULT_TIE_TOLERANCE_M \
				or (absf(separation - best_separation) <= DEFAULT_TIE_TOLERANCE_M \
				and center_distance < best_center_distance):
			best = candidate
			best_separation = separation
			best_center_distance = center_distance

	var position_a: Vector3 = best["position_a"]
	var position_b: Vector3 = best["position_b"]
	var vertical_separation: float = absf(position_a.y - position_b.y)
	var relationship: String = "parallel_or_near_parallel"
	var line_intersection_status: String = str(intersection.get("status", "no_intersection"))
	if line_intersection_status == "collinear":
		relationship = "collinear_overlap" if best_separation <= DEFAULT_RESIDUAL_TOLERANCE_M else "collinear_disjoint"
	elif line_intersection_status == "outside_parameter_bounds":
		relationship = "intersection_outside_finite_paths"
	elif line_intersection_status == "outside_search_radius":
		relationship = "intersection_outside_search_radius"

	return {
		"valid": true,
		"has_pair": true,
		"status": "closest_pair",
		"relationship": relationship,
		"candidate_type": "bounded_closest_pair",
		"is_actual_intersection": false,
		"station_a_m": best["station_a_m"],
		"station_b_m": best["station_b_m"],
		"position_a": position_a,
		"position_b": position_b,
		"midpoint_3d": best["midpoint_3d"],
		"horizontal_separation_m": best_separation,
		"vertical_separation_m": vertical_separation,
		"elevation_compatible": vertical_separation < vertical_tolerance,
		"is_grade_separated": vertical_separation >= vertical_tolerance,
		"distance_from_search_center_m": best_center_distance,
		"line_a_id": prepared_a["id"],
		"line_b_id": prepared_b["id"],
		"intersection_status": line_intersection_status,
	}


## Finds every distinct intersection between one mathematical offset Bezier span
## and a finite tangent path. Curve parameter bounds and tangent station bounds are
## both enforced; accepted candidates are additionally clipped to the search disk.
## The offset is evaluated directly by OffsetCurveGeometry at every sample/refinement
## step. No sampled render polyline is used as authoritative geometry.
##
## Tangent path uses the same dictionary contract as intersect_bounded_lines():
## origin, direction, min_station_m, max_station_m, and optional id.
static func intersect_bounded_offset_curve_with_line(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		tangent_path: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		curve_t_min: float = 0.0,
		curve_t_max: float = 1.0,
		options: Dictionary = {}) -> Dictionary:
	if curve == null:
		return _invalid_result("curve_is_null")
	if curve.point_count < 2:
		return _invalid_result("curve_has_fewer_than_two_points")
	if span_index < 0 or span_index >= curve.point_count - 1:
		return _invalid_result("curve_span_index_out_of_range")
	if not _is_finite_float(lateral_offset_m):
		return _invalid_result("lateral_offset_must_be_finite")
	if not _is_finite_float(curve_t_min) or not _is_finite_float(curve_t_max):
		return _invalid_result("curve_parameter_bounds_must_be_finite")
	if curve_t_min < 0.0 or curve_t_max > 1.0 or curve_t_max <= curve_t_min:
		return _invalid_result("curve_parameter_bounds_must_be_increasing_within_zero_and_one")

	var prepared_line: Dictionary = _prepare_line(tangent_path, "tangent_path")
	if not bool(prepared_line.get("valid", false)):
		return prepared_line
	var search_bounds: Dictionary = _prepare_search_bounds(search_center, max_search_radius_m)
	if not bool(search_bounds.get("valid", false)):
		return search_bounds

	var sample_count: int = clampi(
		int(options.get("sample_count", DEFAULT_OFFSET_CURVE_SAMPLE_COUNT)),
		MIN_OFFSET_CURVE_SAMPLE_COUNT,
		MAX_OFFSET_CURVE_SAMPLE_COUNT)
	var root_value_tolerance: float = maxf(
		float(options.get("root_value_tolerance_m", DEFAULT_OFFSET_ROOT_VALUE_TOLERANCE_M)),
		INPUT_EPSILON)
	var sample_root_tolerance: float = minf(
		maxf(
			float(options.get("sample_root_tolerance_m", DEFAULT_OFFSET_SAMPLE_ROOT_TOLERANCE_M)),
			INPUT_EPSILON),
		root_value_tolerance)
	var residual_tolerance: float = maxf(
		float(options.get("residual_tolerance_m", DEFAULT_RESIDUAL_TOLERANCE_M)),
		INPUT_EPSILON)
	var tangent_contact_tolerance: float = maxf(
		float(options.get("tangent_contact_tolerance_m", DEFAULT_OFFSET_TANGENT_CONTACT_TOLERANCE_M)),
		INPUT_EPSILON)
	var station_tolerance: float = maxf(
		float(options.get("station_tolerance_m", DEFAULT_PARAMETER_EPSILON_M)),
		INPUT_EPSILON)
	var parameter_tolerance: float = maxf(
		float(options.get("parameter_tolerance", DEFAULT_OFFSET_PARAMETER_TOLERANCE)),
		INPUT_EPSILON)
	var duplicate_parameter_tolerance: float = maxf(
		float(options.get("duplicate_parameter_tolerance", DEFAULT_OFFSET_DUPLICATE_PARAMETER_TOLERANCE)),
		INPUT_EPSILON)
	var derivative_tolerance: float = maxf(
		float(options.get("stationary_derivative_tolerance", DEFAULT_OFFSET_STATIONARY_DERIVATIVE_TOLERANCE)),
		INPUT_EPSILON)
	var vertical_tolerance: float = maxf(
		float(options.get("vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M)),
		0.0)
	var coincident_tolerance: float = maxf(
		float(options.get("coincident_tolerance_m", DEFAULT_OFFSET_COINCIDENT_TOLERANCE_M)),
		INPUT_EPSILON)
	var coincident_derivative_tolerance: float = maxf(
		float(options.get("coincident_derivative_tolerance", DEFAULT_OFFSET_COINCIDENT_DERIVATIVE_TOLERANCE)),
		INPUT_EPSILON)

	var samples: Array[Dictionary] = []
	var invalid_sample_count: int = 0
	for sample_index in range(sample_count + 1):
		var fraction: float = float(sample_index) / float(sample_count)
		var parameter: float = lerpf(curve_t_min, curve_t_max, fraction)
		var sample: Dictionary = _evaluate_offset_line_sample(
			curve, span_index, lateral_offset_m, parameter, prepared_line)
		samples.append(sample)
		if not bool(sample.get("valid", false)):
			invalid_sample_count += 1

	if invalid_sample_count == samples.size():
		return _invalid_result("offset_curve_has_no_valid_samples")

	# A curve that lies along the tangent for an interval has infinitely many
	# common points. Do not return dozens of arbitrary sample intersections.
	# Still verify that the coincident portions overlap the finite tangent stations
	# and search disk before reporting an actual bounded overlap.
	if _samples_describe_coincident_interval(
			samples, coincident_tolerance, coincident_derivative_tolerance):
		var coincident_overlap: Dictionary = _get_coincident_bounded_overlap(
			samples, prepared_line, search_center, max_search_radius_m)
		var has_bounded_overlap: bool = bool(coincident_overlap.get("has_overlap", false))
		return {
			"valid": true,
			"has_intersections": false,
			"status": "coincident_or_collinear_overlap" if has_bounded_overlap else "coincident_but_disjoint",
			"candidate_type": "coincident_offset_curve_tangent_interval",
			"coordinate_space": "XZ",
			"curve_id": options.get("curve_id", "offset_curve"),
			"tangent_id": prepared_line["id"],
			"span_index": span_index,
			"curve_t_min": curve_t_min,
			"curve_t_max": curve_t_max,
			"has_bounded_overlap": has_bounded_overlap,
			"overlap_station_min_m": coincident_overlap.get("overlap_station_min_m"),
			"overlap_station_max_m": coincident_overlap.get("overlap_station_max_m"),
			"sample_count": sample_count + 1,
			"invalid_sample_count": invalid_sample_count,
			"reason": "coincident_paths_have_no_unique_isolated_intersections",
		}

	var root_parameters: Array[float] = []
	# Record only effectively exact sampled roots here, including domain endpoints.
	# The looser residual tolerance is reserved for validating a refined solution;
	# it must never turn a near miss at a sample or endpoint into a root.
	for sample_index in range(samples.size()):
		var sample: Dictionary = samples[sample_index]
		if not bool(sample.get("valid", false)):
			continue
		# Interior stationary samples are handled once by the tangency pass below.
		# Skipping them here prevents a quantized double root from being reported as
		# both a sampled root and a nearby refined root.
		if sample_index > 0 and sample_index < sample_count \
				and _is_near_tangent_contact_sample(sample, derivative_tolerance, tangent_contact_tolerance):
			continue
		var signed_distance: float = float(sample["signed_distance_m"])
		if absf(signed_distance) <= sample_root_tolerance:
			_append_unique_offset_root(
				root_parameters, float(sample["t"]), duplicate_parameter_tolerance)

	# Subdivide the bounded parameter interval. Sign changes find ordinary crossings;
	# derivative sign changes find even-multiplicity/tangent contacts that do not cross.
	for interval_index in range(sample_count):
		var sample_a: Dictionary = samples[interval_index]
		var sample_b: Dictionary = samples[interval_index + 1]
		if not bool(sample_a.get("valid", false)) or not bool(sample_b.get("valid", false)):
			continue

		var parameter_a: float = float(sample_a["t"])
		var parameter_b: float = float(sample_b["t"])
		var value_a: float = float(sample_a["signed_distance_m"])
		var value_b: float = float(sample_b["signed_distance_m"])
		var derivative_a: float = float(sample_a["signed_distance_derivative_m_per_t"])
		var derivative_b: float = float(sample_b["signed_distance_derivative_m_per_t"])

		var endpoint_a_is_tangent_contact: bool = interval_index > 0 \
				and _is_near_tangent_contact_sample(sample_a, derivative_tolerance, tangent_contact_tolerance)
		var endpoint_b_is_tangent_contact: bool = interval_index + 1 < sample_count \
				and _is_near_tangent_contact_sample(sample_b, derivative_tolerance, tangent_contact_tolerance)
		if ((value_a < 0.0 and value_b > 0.0) or (value_a > 0.0 and value_b < 0.0)) \
				and not endpoint_a_is_tangent_contact and not endpoint_b_is_tangent_contact:
			var crossing_root: Dictionary = _refine_offset_signed_distance_root(
				curve, span_index, lateral_offset_m, prepared_line,
				parameter_a, parameter_b, value_a,
				root_value_tolerance, parameter_tolerance)
			if bool(crossing_root.get("valid", false)):
				_append_unique_offset_root(
					root_parameters, float(crossing_root["t"]), duplicate_parameter_tolerance)

		if (derivative_a < 0.0 and derivative_b > 0.0) \
				or (derivative_a > 0.0 and derivative_b < 0.0):
			var stationary_root: Dictionary = _refine_offset_stationary_parameter(
				curve, span_index, lateral_offset_m, prepared_line,
				parameter_a, parameter_b, derivative_a,
				derivative_tolerance, parameter_tolerance)
			if bool(stationary_root.get("valid", false)):
				var stationary_parameter: float = float(stationary_root["t"])
				var stationary_sample: Dictionary = _evaluate_offset_line_sample(
					curve, span_index, lateral_offset_m,
					stationary_parameter, prepared_line)
				if bool(stationary_sample.get("valid", false)):
					var stationary_value: float = float(stationary_sample["signed_distance_m"])
					# A nominal double root can be represented by Vector3/Curve3D as
					# a microscopic positive/negative dip, producing two artificial
					# sign-changing roots. Coalesce that pair at the stationary point
					# when its distance is within the explicit tangency tolerance.
					if absf(stationary_value) <= tangent_contact_tolerance:
						_append_unique_offset_root(
							root_parameters, stationary_parameter, duplicate_parameter_tolerance)
					else:
						# Two real crossings can lie inside one coarse interval. The endpoints
						# then have the same sign, while the stationary value has the
						# opposite sign. Split at the extremum and refine both roots.
						if (value_a < 0.0 and stationary_value > 0.0) \
								or (value_a > 0.0 and stationary_value < 0.0):
							var first_root: Dictionary = _refine_offset_signed_distance_root(
								curve, span_index, lateral_offset_m, prepared_line,
								parameter_a, stationary_parameter, value_a,
								root_value_tolerance, parameter_tolerance)
							if bool(first_root.get("valid", false)):
								_append_unique_offset_root(
									root_parameters, float(first_root["t"]), duplicate_parameter_tolerance)
						if (stationary_value < 0.0 and value_b > 0.0) \
								or (stationary_value > 0.0 and value_b < 0.0):
							var second_root: Dictionary = _refine_offset_signed_distance_root(
								curve, span_index, lateral_offset_m, prepared_line,
								stationary_parameter, parameter_b, stationary_value,
								root_value_tolerance, parameter_tolerance)
							if bool(second_root.get("valid", false)):
								_append_unique_offset_root(
									root_parameters, float(second_root["t"]), duplicate_parameter_tolerance)
	# A stationary point may coincide exactly with a coarse sample. Suppress the
	# two adjacent sign-change brackets above and report the stationary contact once.
	# The tolerance accounts for Curve3D/Vector3 coordinate quantization, while
	# remaining well below the sub-millimetre near-miss rejection tolerance.
	for sample_index in range(1, sample_count):
		var stationary_sample: Dictionary = samples[sample_index]
		if not bool(stationary_sample.get("valid", false)):
			continue
		if _is_near_tangent_contact_sample(
				stationary_sample, derivative_tolerance, tangent_contact_tolerance):
			_append_unique_offset_root(
				root_parameters, float(stationary_sample["t"]), duplicate_parameter_tolerance)

	root_parameters.sort()
	var intersections: Array[Dictionary] = []
	var rejected_candidates: Array[Dictionary] = []
	for root_parameter in root_parameters:
		var offset_result: Dictionary = OffsetGeometry.evaluate(
			curve, span_index, root_parameter, lateral_offset_m)
		if not bool(offset_result.get("valid", false)):
			rejected_candidates.append({
				"t": root_parameter,
				"reason": str(offset_result.get("reason", "invalid_offset_evaluation")),
			})
			continue

		var curve_position: Vector3 = offset_result["position"]
		var curve_xz := Vector2(curve_position.x, curve_position.z)
		var line_origin: Vector3 = prepared_line["origin"]
		var line_direction_xz: Vector2 = prepared_line["direction_xz"]
		var tangent_station: float = (
			curve_xz - Vector2(line_origin.x, line_origin.z)
			).dot(line_direction_xz)
		var tangent_position: Vector3 = _position_at_station(prepared_line, tangent_station)
		var horizontal_residual: float = curve_xz.distance_to(
			Vector2(tangent_position.x, tangent_position.z))
		var distance_from_center: float = curve_xz.distance_to(
			Vector2(search_center.x, search_center.z))

		var rejection_reason: String = ""
		if not _station_in_range(tangent_station, prepared_line, station_tolerance):
			rejection_reason = "outside_tangent_station_bounds"
		elif horizontal_residual > residual_tolerance:
			rejection_reason = "horizontal_residual_exceeded"
		elif distance_from_center > max_search_radius_m + station_tolerance:
			rejection_reason = "outside_search_radius"

		var candidate: Dictionary = {
			"candidate_type": "offset_curve_tangent_intersection",
			"coordinate_space": "XZ",
			"intersects_supporting_line": true,
			"is_actual_intersection": rejection_reason.is_empty(),
			"is_bounded_intersection": rejection_reason.is_empty(),
			"span_index": span_index,
			"t": root_parameter,
			"lateral_offset_m": lateral_offset_m,
			"curve_position": curve_position,
			"tangent_station_m": tangent_station,
			"tangent_position": tangent_position,
			"point_xz": (curve_xz + Vector2(tangent_position.x, tangent_position.z)) * 0.5,
			"midpoint_3d": (curve_position + tangent_position) * 0.5,
			"horizontal_residual_m": horizontal_residual,
			"distance_from_search_center_m": distance_from_center,
			"vertical_separation_m": absf(curve_position.y - tangent_position.y),
			"elevation_compatible": absf(curve_position.y - tangent_position.y) < vertical_tolerance,
			"is_grade_separated": absf(curve_position.y - tangent_position.y) >= vertical_tolerance,
			"curve_id": options.get("curve_id", "offset_curve"),
			"tangent_id": prepared_line["id"],
		}
		if rejection_reason.is_empty():
			intersections.append(candidate)
		else:
			candidate["rejection_reason"] = rejection_reason
			rejected_candidates.append(candidate)

	var status: String = "no_intersection"
	if not intersections.is_empty():
		status = "intersections_found"
	elif not rejected_candidates.is_empty():
		status = "all_roots_rejected"
	return {
		"valid": true,
		"has_intersections": not intersections.is_empty(),
		"status": status,
		"candidate_type": "offset_curve_tangent_intersection",
		"intersections": intersections,
		"rejected_candidates": rejected_candidates,
		"intersection_count": intersections.size(),
		"rejected_candidate_count": rejected_candidates.size(),
		"raw_root_count": root_parameters.size(),
		"sample_count": sample_count + 1,
		"invalid_sample_count": invalid_sample_count,
		"curve_id": options.get("curve_id", "offset_curve"),
		"tangent_id": prepared_line["id"],
		"span_index": span_index,
		"curve_t_min": curve_t_min,
		"curve_t_max": curve_t_max,
		"lateral_offset_m": lateral_offset_m,
	}


static func _is_near_tangent_contact_sample(
		sample: Dictionary,
		derivative_tolerance: float,
		contact_tolerance: float) -> bool:
	if not bool(sample.get("valid", false)):
		return false
	return absf(float(sample["signed_distance_derivative_m_per_t"])) <= derivative_tolerance \
			and absf(float(sample["signed_distance_m"])) <= contact_tolerance


static func _evaluate_offset_line_sample(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		parameter: float,
		prepared_line: Dictionary) -> Dictionary:
	var offset_result: Dictionary = OffsetGeometry.evaluate(
		curve, span_index, parameter, lateral_offset_m)
	if not bool(offset_result.get("valid", false)):
		return {
			"valid": false,
			"t": parameter,
			"reason": str(offset_result.get("reason", "invalid_offset_evaluation")),
		}
	var position: Vector3 = offset_result["position"]
	var derivative: Vector3 = offset_result["derivative"]
	var line_origin: Vector3 = prepared_line["origin"]
	var line_direction: Vector2 = prepared_line["direction_xz"]
	var relative_xz := Vector2(position.x - line_origin.x, position.z - line_origin.z)
	var derivative_xz := Vector2(derivative.x, derivative.z)
	return {
		"valid": true,
		"t": parameter,
		"position": position,
		"signed_distance_m": relative_xz.cross(line_direction),
		"signed_distance_derivative_m_per_t": derivative_xz.cross(line_direction),
	}


static func _refine_offset_signed_distance_root(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		prepared_line: Dictionary,
		parameter_min: float,
		parameter_max: float,
		value_min: float,
		value_tolerance: float,
		parameter_tolerance: float) -> Dictionary:
	var low: float = parameter_min
	var high: float = parameter_max
	var low_value: float = value_min
	var best_parameter: float = (low + high) * 0.5
	var best_residual: float = INF
	for _iteration in range(64):
		var middle: float = (low + high) * 0.5
		var sample: Dictionary = _evaluate_offset_line_sample(
			curve, span_index, lateral_offset_m, middle, prepared_line)
		if not bool(sample.get("valid", false)):
			return {"valid": false, "reason": str(sample.get("reason", "invalid_refinement_sample"))}
		var value: float = float(sample["signed_distance_m"])
		if absf(value) < best_residual:
			best_residual = absf(value)
			best_parameter = middle
		if absf(value) <= value_tolerance or high - low <= parameter_tolerance:
			return {"valid": true, "t": middle, "residual_m": absf(value)}
		if (low_value < 0.0 and value > 0.0) or (low_value > 0.0 and value < 0.0):
			high = middle
		else:
			low = middle
			low_value = value
	return {"valid": true, "t": best_parameter, "residual_m": best_residual}


static func _refine_offset_stationary_parameter(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		prepared_line: Dictionary,
		parameter_min: float,
		parameter_max: float,
		derivative_min: float,
		derivative_tolerance: float,
		parameter_tolerance: float) -> Dictionary:
	var low: float = parameter_min
	var high: float = parameter_max
	var low_derivative: float = derivative_min
	var best_parameter: float = (low + high) * 0.5
	var best_derivative: float = INF
	for _iteration in range(64):
		var middle: float = (low + high) * 0.5
		var sample: Dictionary = _evaluate_offset_line_sample(
			curve, span_index, lateral_offset_m, middle, prepared_line)
		if not bool(sample.get("valid", false)):
			return {"valid": false, "reason": str(sample.get("reason", "invalid_stationary_sample"))}
		var derivative: float = float(sample["signed_distance_derivative_m_per_t"])
		if absf(derivative) < best_derivative:
			best_derivative = absf(derivative)
			best_parameter = middle
		if absf(derivative) <= derivative_tolerance or high - low <= parameter_tolerance:
			return {"valid": true, "t": middle, "derivative_residual": absf(derivative)}
		if (low_derivative < 0.0 and derivative > 0.0) \
				or (low_derivative > 0.0 and derivative < 0.0):
			high = middle
		else:
			low = middle
			low_derivative = derivative
	return {"valid": true, "t": best_parameter, "derivative_residual": best_derivative}


static func _append_unique_offset_root(
		roots: Array[float], parameter: float, tolerance: float) -> void:
	for existing_parameter in roots:
		if absf(float(existing_parameter) - parameter) <= tolerance:
			return
	roots.append(parameter)


static func _get_coincident_bounded_overlap(
		samples: Array[Dictionary],
		prepared_line: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float) -> Dictionary:
	var minimum_curve_station: float = INF
	var maximum_curve_station: float = -INF
	var line_origin: Vector3 = prepared_line["origin"]
	var line_direction: Vector2 = prepared_line["direction_xz"]
	var line_origin_xz := Vector2(line_origin.x, line_origin.z)
	for sample in samples:
		var position: Vector3 = sample["position"]
		var relative := Vector2(position.x, position.z) - line_origin_xz
		var station: float = relative.dot(line_direction)
		minimum_curve_station = minf(minimum_curve_station, station)
		maximum_curve_station = maxf(maximum_curve_station, station)

	var clipped_line: Dictionary = _clip_line_to_search_disk(
		prepared_line, search_center, max_search_radius_m)
	if not bool(clipped_line.get("valid", false)):
		return {"has_overlap": false}
	var overlap_minimum: float = maxf(
		minimum_curve_station, float(clipped_line["min_station_m"]))
	var overlap_maximum: float = minf(
		maximum_curve_station, float(clipped_line["max_station_m"]))
	if overlap_maximum < overlap_minimum - DEFAULT_PARAMETER_EPSILON_M:
		return {"has_overlap": false}
	return {
		"has_overlap": true,
		"overlap_station_min_m": overlap_minimum,
		"overlap_station_max_m": overlap_maximum,
	}


static func _samples_describe_coincident_interval(
		samples: Array[Dictionary],
		position_tolerance: float,
		derivative_tolerance: float) -> bool:
	if samples.is_empty():
		return false
	for sample in samples:
		if not bool(sample.get("valid", false)):
			return false
		if absf(float(sample["signed_distance_m"])) > position_tolerance:
			return false
		if absf(float(sample["signed_distance_derivative_m_per_t"])) > derivative_tolerance:
			return false
	return true


static func _prepare_line(line: Dictionary, label: String) -> Dictionary:
	if not line.has("origin") or typeof(line["origin"]) != TYPE_VECTOR3:
		return _invalid_result("%s_origin_must_be_vector3" % label)
	if not line.has("direction") or typeof(line["direction"]) != TYPE_VECTOR3:
		return _invalid_result("%s_direction_must_be_vector3" % label)
	if not line.has("min_station_m") or not line.has("max_station_m"):
		return _invalid_result("%s_requires_finite_station_bounds" % label)

	var origin: Vector3 = line["origin"]
	var direction: Vector3 = line["direction"]
	if not _is_finite_vector3(origin) or not _is_finite_vector3(direction):
		return _invalid_result("%s_contains_non_finite_vector" % label)
	var direction_xz_raw := Vector2(direction.x, direction.z)
	var horizontal_length: float = direction_xz_raw.length()
	if horizontal_length <= INPUT_EPSILON:
		return _invalid_result("%s_has_degenerate_horizontal_direction" % label)

	var minimum_station: float = float(line["min_station_m"])
	var maximum_station: float = float(line["max_station_m"])
	if not _is_finite_float(minimum_station) or not _is_finite_float(maximum_station):
		return _invalid_result("%s_station_bounds_must_be_finite" % label)
	if maximum_station < minimum_station:
		return _invalid_result("%s_station_bounds_are_reversed" % label)

	return {
		"valid": true,
		"origin": origin,
		"direction": direction,
		"direction_xz": direction_xz_raw / horizontal_length,
		"horizontal_length": horizontal_length,
		"vertical_rate_per_horizontal_m": direction.y / horizontal_length,
		"min_station_m": minimum_station,
		"max_station_m": maximum_station,
		"id": line.get("id", label),
	}


static func _prepare_search_bounds(search_center: Vector3, max_radius: float) -> Dictionary:
	if not _is_finite_vector3(search_center):
		return _invalid_result("search_center_must_be_finite")
	if not _is_finite_float(max_radius) or max_radius <= INPUT_EPSILON:
		return _invalid_result("max_search_radius_must_be_positive_and_finite")
	return {"valid": true}


static func _clip_line_to_search_disk(
		line: Dictionary, search_center: Vector3, radius: float) -> Dictionary:
	var relative: Vector2 = _to_xz(line["origin"]) - _to_xz(search_center)
	var direction: Vector2 = line["direction_xz"]
	var closest_station: float = -relative.dot(direction)
	var closest_delta: Vector2 = relative + direction * closest_station
	var perpendicular_squared: float = closest_delta.length_squared()
	var radius_squared: float = radius * radius
	if perpendicular_squared > radius_squared + SEARCH_DISK_SQUARED_EPSILON:
		return {"valid": false, "reason": "line_misses_search_disk"}
	var half_span: float = sqrt(maxf(0.0, radius_squared - perpendicular_squared))
	var clipped_minimum: float = maxf(
		float(line["min_station_m"]), closest_station - half_span)
	var clipped_maximum: float = minf(
		float(line["max_station_m"]), closest_station + half_span)
	if clipped_maximum < clipped_minimum - DEFAULT_PARAMETER_EPSILON_M:
		return {"valid": false, "reason": "finite_line_outside_search_disk"}
	return {
		"valid": true,
		"min_station_m": clipped_minimum,
		"max_station_m": clipped_maximum,
	}


static func _station_in_range(station: float, line: Dictionary, tolerance: float) -> bool:
	return station >= float(line["min_station_m"]) - tolerance \
		and station <= float(line["max_station_m"]) + tolerance


static func _position_at_station(line: Dictionary, station: float) -> Vector3:
	var origin: Vector3 = line["origin"]
	var direction_xz: Vector2 = line["direction_xz"]
	var vertical_rate: float = line["vertical_rate_per_horizontal_m"]
	return Vector3(
		origin.x + direction_xz.x * station,
		origin.y + vertical_rate * station,
		origin.z + direction_xz.y * station)


static func _add_pair_candidate(
		candidates: Array[Dictionary],
		line_a: Dictionary,
		line_b: Dictionary,
		station_a: float,
		station_b: float) -> void:
	var position_a: Vector3 = _position_at_station(line_a, station_a)
	var position_b: Vector3 = _position_at_station(line_b, station_b)
	var midpoint: Vector3 = (position_a + position_b) * 0.5
	candidates.append({
		"station_a_m": station_a,
		"station_b_m": station_b,
		"position_a": position_a,
		"position_b": position_b,
		"midpoint_3d": midpoint,
		"horizontal_separation_m": _to_xz(position_a).distance_to(_to_xz(position_b)),
	})


static func _no_pair_result(reason: String, line_a: Dictionary, line_b: Dictionary) -> Dictionary:
	return {
		"valid": true,
		"has_pair": false,
		"status": "no_bounded_pair",
		"reason": reason,
		"line_a_id": line_a["id"],
		"line_b_id": line_b["id"],
	}


static func _to_xz(position: Vector3) -> Vector2:
	return Vector2(position.x, position.z)


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)


static func _is_finite_vector3(value: Vector3) -> bool:
	return _is_finite_float(value.x) and _is_finite_float(value.y) and _is_finite_float(value.z)


static func _invalid_result(reason: String) -> Dictionary:
	return {"valid": false, "reason": reason}
