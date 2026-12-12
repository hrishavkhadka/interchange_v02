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
const DEFAULT_CURVE_CURVE_CANDIDATE_PROXIMITY_M: float = 0.08
const DEFAULT_CURVE_CURVE_CANDIDATE_WINDOW_PADDING_FRACTION: float = 0.25
const DEFAULT_CURVE_CURVE_ROOT_TOLERANCE_M: float = 0.0001
const DEFAULT_CURVE_CURVE_TANGENT_CONTACT_TOLERANCE_M: float = 0.00001
const DEFAULT_CURVE_CURVE_TANGENT_PARALLEL_SINE: float = 0.01
# Classification is deliberately much stricter than the solver's near-parallel
# refinement threshold. A shallow but genuine crossing can have a small tangent
# sine (e.g. the close-root regression is about 0.0021); it must not be labelled a
# tangency merely because Newton refinement may benefit from the parallel fallback.
const DEFAULT_CURVE_CURVE_TANGENT_CLASSIFICATION_SINE: float = 0.0001
const DEFAULT_CURVE_CURVE_DUPLICATE_POSITION_TOLERANCE_M: float = 0.0001
const DEFAULT_CURVE_CURVE_DUPLICATE_PARAMETER_TOLERANCE: float = 0.0001
const MAX_CURVE_CURVE_SAMPLE_COUNT: int = 256
const DEFAULT_CLOSEST_PAIR_SAMPLE_COUNT: int = 48
const MIN_CLOSEST_PAIR_SAMPLE_COUNT: int = 8
const MAX_CLOSEST_PAIR_SAMPLE_COUNT: int = 192
const DEFAULT_CLOSEST_PAIR_GRID_EPSILON_M2: float = 0.0000000001
const DEFAULT_CLOSEST_PAIR_TIE_TOLERANCE_M: float = 0.000001
const DEFAULT_CLOSEST_PAIR_GOLDEN_ITERATIONS: int = 28
const DEFAULT_CLOSEST_PAIR_COORDINATE_ROUNDS: int = 8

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


## Finds all distinct bounded intersections between two mathematical offset Bezier spans.
## Each source is one cubic Curve3D span; callers aggregate across VirtualRoadPath spans.
## The search is performed in XZ, while each curve retains its own 3D height at the
## projected intersection. Tangential contacts are found through bounded closest-pair
## refinement when the two local tangents are parallel and ordinary Newton refinement
## becomes singular. Coincident intervals are classified separately from isolated roots.
static func intersect_bounded_offset_curves(
		curve_a: Curve3D,
		span_index_a: int,
		lateral_offset_a_m: float,
		curve_b: Curve3D,
		span_index_b: int,
		lateral_offset_b_m: float,
		search_center: Vector3,
		max_search_radius_m: float,
		curve_a_t_min: float = 0.0,
		curve_a_t_max: float = 1.0,
		curve_b_t_min: float = 0.0,
		curve_b_t_max: float = 1.0,
		options: Dictionary = {}) -> Dictionary:
	if curve_a == null or curve_b == null:
		return _invalid_result("curve_a_and_curve_b_must_not_be_null")
	if curve_a.point_count < 2 or curve_b.point_count < 2:
		return _invalid_result("both_curves_must_have_at_least_two_points")
	if span_index_a < 0 or span_index_a >= curve_a.point_count - 1:
		return _invalid_result("curve_a_span_index_out_of_range")
	if span_index_b < 0 or span_index_b >= curve_b.point_count - 1:
		return _invalid_result("curve_b_span_index_out_of_range")
	if not _is_finite_float(lateral_offset_a_m) or not _is_finite_float(lateral_offset_b_m):
		return _invalid_result("lateral_offsets_must_be_finite")
	if not _valid_curve_parameter_bounds(curve_a_t_min, curve_a_t_max):
		return _invalid_result("curve_a_parameter_bounds_must_be_increasing_within_zero_and_one")
	if not _valid_curve_parameter_bounds(curve_b_t_min, curve_b_t_max):
		return _invalid_result("curve_b_parameter_bounds_must_be_increasing_within_zero_and_one")
	var search_bounds: Dictionary = _prepare_search_bounds(search_center, max_search_radius_m)
	if not bool(search_bounds.get("valid", false)):
		return search_bounds

	var sample_count: int = clampi(
		int(options.get("sample_count", DEFAULT_OFFSET_CURVE_SAMPLE_COUNT)),
		MIN_OFFSET_CURVE_SAMPLE_COUNT,
		MAX_CURVE_CURVE_SAMPLE_COUNT)
	var candidate_proximity: float = maxf(
		float(options.get("candidate_proximity_m", DEFAULT_CURVE_CURVE_CANDIDATE_PROXIMITY_M)), INPUT_EPSILON)
	# Keep each refinement window local to its source chord pair. The former full-step
	# padding could put two nearby crossings inside one minimization window, where a
	# unimodal closest-pair refinement could retain only one of them.
	var candidate_window_padding_fraction: float = clampf(
		float(options.get(
			"candidate_window_padding_fraction",
			DEFAULT_CURVE_CURVE_CANDIDATE_WINDOW_PADDING_FRACTION)), 0.0, 0.5)
	var root_tolerance: float = maxf(
		float(options.get("root_tolerance_m", DEFAULT_CURVE_CURVE_ROOT_TOLERANCE_M)), INPUT_EPSILON)
	var parameter_tolerance: float = maxf(
		float(options.get("parameter_tolerance", DEFAULT_OFFSET_PARAMETER_TOLERANCE)),
		INPUT_EPSILON)
	var duplicate_parameter_tolerance: float = maxf(
		float(options.get("duplicate_parameter_tolerance", DEFAULT_CURVE_CURVE_DUPLICATE_PARAMETER_TOLERANCE)), INPUT_EPSILON)
	var duplicate_position_tolerance: float = maxf(
		float(options.get("duplicate_position_tolerance_m", DEFAULT_CURVE_CURVE_DUPLICATE_POSITION_TOLERANCE_M)), INPUT_EPSILON)
	var vertical_tolerance: float = maxf(
		float(options.get("vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M)), 0.0)
	var coincident_tolerance: float = maxf(
		float(options.get("coincident_tolerance_m", DEFAULT_OFFSET_COINCIDENT_TOLERANCE_M)),
		INPUT_EPSILON)
	var coincident_tangent_tolerance: float = clampf(
		float(options.get("coincident_tangent_tolerance", 0.999)), 0.0, 1.0)

	var samples_a: Array[Dictionary] = _sample_offset_span(
		curve_a, span_index_a, lateral_offset_a_m,
		curve_a_t_min, curve_a_t_max, sample_count)
	var samples_b: Array[Dictionary] = _sample_offset_span(
		curve_b, span_index_b, lateral_offset_b_m,
		curve_b_t_min, curve_b_t_max, sample_count)
	var valid_a: int = _count_valid_samples(samples_a)
	var valid_b: int = _count_valid_samples(samples_b)
	if valid_a < 2:
		return _invalid_result("curve_a_has_fewer_than_two_valid_offset_samples")
	if valid_b < 2:
		return _invalid_result("curve_b_has_fewer_than_two_valid_offset_samples")

	# A shared interval has infinitely many common points. Detect it before isolated
	# candidate generation, so coincident paths don't produce one result per sample.
	var coincident: Dictionary = _detect_coincident_offset_interval(
		curve_a, span_index_a, lateral_offset_a_m, curve_a_t_min, curve_a_t_max,
		curve_b, span_index_b, lateral_offset_b_m, curve_b_t_min, curve_b_t_max,
		search_center, coincident_tolerance, coincident_tangent_tolerance)
	if bool(coincident.get("is_coincident_interval", false)):
		var coincident_center_distance: float = float(coincident.get("nearest_search_center_distance_m", INF))
		var within_search_radius: bool = coincident_center_distance <= max_search_radius_m
		return {
			"valid": true,
			"has_intersections": false,
			"status": "coincident_or_overlapping_interval" if within_search_radius else "coincident_outside_search_radius",
			"candidate_type": "coincident_offset_curve_interval",
			"is_coincident_interval": true,
			"has_bounded_overlap": within_search_radius,
			"coincident_interval": coincident,
			"minimum_vertical_separation_m": coincident.get("minimum_vertical_separation_m", INF),
			"maximum_vertical_separation_m": coincident.get("maximum_vertical_separation_m", INF),
			"elevation_compatible": float(coincident.get("minimum_vertical_separation_m", INF)) < vertical_tolerance,
			"is_grade_separated": float(coincident.get("minimum_vertical_separation_m", INF)) >= vertical_tolerance,
			"is_mixed_elevation": float(coincident.get("minimum_vertical_separation_m", INF)) < vertical_tolerance \
					and float(coincident.get("maximum_vertical_separation_m", INF)) >= vertical_tolerance,
			"curve_a_id": options.get("curve_a_id", "offset_curve_a"),
			"curve_b_id": options.get("curve_b_id", "offset_curve_b"),
			"span_index_a": span_index_a,
			"span_index_b": span_index_b,
		}

	var candidate_pairs: Array[Dictionary] = []
	var chord_crossing_candidate_pair_count: int = 0
	var parameter_step_a: float = (curve_a_t_max - curve_a_t_min) / float(sample_count)
	var parameter_step_b: float = (curve_b_t_max - curve_b_t_min) / float(sample_count)
	# Non-crossing chord pairs can seed the same even-multiplicity contact from
	# adjacent cells. Their independent bounded minimizations may finish at slightly
	# different sub-tolerance parameters. Consolidate only those tangent candidates
	# within half a source sample cell; transverse chord-crossing roots keep the
	# stricter duplicate tolerances so genuinely close crossings remain distinct.
	var tangent_duplicate_parameter_tolerance_a: float = maxf(
		duplicate_parameter_tolerance, parameter_step_a * 0.5)
	var tangent_duplicate_parameter_tolerance_b: float = maxf(
		duplicate_parameter_tolerance, parameter_step_b * 0.5)
	var tangent_contact_candidate_count: int = 0
	var tangent_contact_merge_count: int = 0
	var locally_associated_crossing_evidence_count: int = 0
	for index_a in range(sample_count):
		var sample_a0: Dictionary = samples_a[index_a]
		var sample_a1: Dictionary = samples_a[index_a + 1]
		if not bool(sample_a0.get("valid", false)) or not bool(sample_a1.get("valid", false)):
			continue
		var point_a0: Vector2 = _to_xz(sample_a0["position"])
		var point_a1: Vector2 = _to_xz(sample_a1["position"])
		var bounds_a: Rect2 = _segment_bounds(point_a0, point_a1)

		for index_b in range(sample_count):
			var sample_b0: Dictionary = samples_b[index_b]
			var sample_b1: Dictionary = samples_b[index_b + 1]
			if not bool(sample_b0.get("valid", false)) or not bool(sample_b1.get("valid", false)):
				continue
			var point_b0: Vector2 = _to_xz(sample_b0["position"])
			var point_b1: Vector2 = _to_xz(sample_b1["position"])
			var bounds_b: Rect2 = _segment_bounds(point_b0, point_b1)
			if not _expanded_rects_intersect(bounds_a, bounds_b, candidate_proximity):
				continue

			# Detect a finite chord crossing before applying the closest-pair proximity
			# filter. For a shallow genuine crossing, the closest-pair solver can treat
			# the small determinant as parallel and return a poor separation estimate.
			# A true chord crossing has zero separation by definition and must not be
			# discarded because of that fallback estimate.
			var chord_crossing: Dictionary = _finite_segment_intersection_fractions_xz(
				point_a0, point_a1, point_b0, point_b1)
			var chord_crosses: bool = bool(chord_crossing.get("valid", false))
			var chord_pair: Dictionary = _closest_segment_pair_xz(
				point_a0, point_a1, point_b0, point_b1)
			var chord_separation: float = 0.0 if chord_crosses else float(chord_pair["separation_m"])
			if chord_separation > candidate_proximity:
				continue

			# The closest-pair solver deliberately treats very small segment
			# determinants as parallel. For a shallow but genuine chord crossing that
			# fallback can return a poor seed (it is still useful for non-crossing pairs).
			# When the finite chords do cross, use their direct cross-product
			# intersection fractions to seed refinement accurately.
			var seed_fraction_a: float = float(chord_pair["fraction_a"])
			var seed_fraction_b: float = float(chord_pair["fraction_b"])
			if chord_crosses:
				seed_fraction_a = float(chord_crossing["fraction_a"])
				seed_fraction_b = float(chord_crossing["fraction_b"])
			var initial_t_a: float = lerpf(
				float(sample_a0["t"]), float(sample_a1["t"]), seed_fraction_a)
			var initial_t_b: float = lerpf(
				float(sample_b0["t"]), float(sample_b1["t"]), seed_fraction_b)
			if chord_crosses:
				chord_crossing_candidate_pair_count += 1
			var padding_a: float = parameter_step_a * candidate_window_padding_fraction
			var padding_b: float = parameter_step_b * candidate_window_padding_fraction
			candidate_pairs.append({
				"initial_t_a": initial_t_a,
				"initial_t_b": initial_t_b,
				"t_a_min": maxf(curve_a_t_min, float(sample_a0["t"]) - padding_a),
				"t_a_max": minf(curve_a_t_max, float(sample_a1["t"]) + padding_a),
				"t_b_min": maxf(curve_b_t_min, float(sample_b0["t"]) - padding_b),
				"t_b_max": minf(curve_b_t_max, float(sample_b1["t"]) + padding_b),
				"chord_separation_m": chord_separation,
				"chord_crosses": chord_crosses,
			})

	var intersections: Array[Dictionary] = []
	var rejected_candidates: Array[Dictionary] = []
	var nearest_rejected_residual: float = INF
	for candidate_pair in candidate_pairs:
		var refined: Dictionary = _refine_offset_curve_pair(
			curve_a, span_index_a, lateral_offset_a_m,
			curve_b, span_index_b, lateral_offset_b_m,
			float(candidate_pair["initial_t_a"]), float(candidate_pair["initial_t_b"]),
			float(candidate_pair["t_a_min"]), float(candidate_pair["t_a_max"]),
			float(candidate_pair["t_b_min"]), float(candidate_pair["t_b_max"]),
			curve_a_t_min, curve_a_t_max, curve_b_t_min, curve_b_t_max,
			bool(candidate_pair.get("chord_crosses", false)),
			root_tolerance, parameter_tolerance)
		if not bool(refined.get("valid", false)):
			var rejected_residual: float = float(refined.get("horizontal_residual_m", INF))
			nearest_rejected_residual = minf(nearest_rejected_residual, rejected_residual)
			if rejected_candidates.size() < 24:
				rejected_candidates.append({
					"initial_t_a": candidate_pair["initial_t_a"],
					"initial_t_b": candidate_pair["initial_t_b"],
					"horizontal_residual_m": rejected_residual,
					"reason": str(refined.get("reason", "curve_pair_refinement_failed")),
				})
			continue

		var position_a: Vector3 = refined["position_a"]
		var position_b: Vector3 = refined["position_b"]
		var point_a_xz: Vector2 = _to_xz(position_a)
		var point_b_xz: Vector2 = _to_xz(position_b)
		var midpoint_xz: Vector2 = (point_a_xz + point_b_xz) * 0.5
		var distance_from_center: float = midpoint_xz.distance_to(_to_xz(search_center))
		var rejection_reason: String = ""
		if distance_from_center > max_search_radius_m + parameter_tolerance:
			rejection_reason = "outside_search_radius"
		if rejection_reason.is_empty():
			var tangent_evaluation_a: Dictionary = OffsetGeometry.evaluate(
				curve_a, span_index_a, float(refined["t_a"]), lateral_offset_a_m)
			var tangent_evaluation_b: Dictionary = OffsetGeometry.evaluate(
				curve_b, span_index_b, float(refined["t_b"]), lateral_offset_b_m)
			var tangent_sine: float = 1.0
			if bool(tangent_evaluation_a.get("valid", false)) \
					and bool(tangent_evaluation_b.get("valid", false)):
				var derivative_a: Vector3 = tangent_evaluation_a["derivative"]
				var derivative_b: Vector3 = tangent_evaluation_b["derivative"]
				var tangent_a: Vector2 = Vector2(derivative_a.x, derivative_a.z)
				var tangent_b: Vector2 = Vector2(derivative_b.x, derivative_b.z)
				var tangent_product: float = tangent_a.length() * tangent_b.length()
				if tangent_product > INPUT_EPSILON:
					tangent_sine = absf(tangent_a.cross(tangent_b)) / tangent_product
			# Chord-crossing evidence belongs to a geometric root, not only to the
			# particular candidate pair that happened to refine it. A curved Bezier
			# and its straight chord can cross at slightly different parameters; for
			# shallow roots the chord seed may therefore refine from a nearby cell
			# while a non-crossing seed supplies the best final root. Associate local
			# crossing seeds by BOTH source parameters, using half a sample cell so
			# the two close-root regression roots remain independent.
			var nearby_crossing_seed_count: int = _count_nearby_curve_curve_crossing_seeds(
				candidate_pairs, float(refined["t_a"]), float(refined["t_b"]),
				parameter_step_a, parameter_step_b, parameter_tolerance)
			var has_chord_crossing_evidence: bool = bool(candidate_pair.get("chord_crosses", false)) \
					or nearby_crossing_seed_count > 0
			if has_chord_crossing_evidence and not bool(candidate_pair.get("chord_crosses", false)):
				locally_associated_crossing_evidence_count += 1
			var is_tangent_contact: bool = not has_chord_crossing_evidence \
					and tangent_sine <= DEFAULT_CURVE_CURVE_TANGENT_CLASSIFICATION_SINE
			if is_tangent_contact:
				tangent_contact_candidate_count += 1
			var intersection: Dictionary = {
				"candidate_type": "offset_curve_curve_intersection",
				"coordinate_space": "XZ",
				"is_actual_intersection": true,
				"is_bounded_intersection": true,
				"span_index_a": span_index_a,
				"t_a": float(refined["t_a"]),
				"lateral_offset_a_m": lateral_offset_a_m,
				"curve_position_a": position_a,
				"span_index_b": span_index_b,
				"t_b": float(refined["t_b"]),
				"lateral_offset_b_m": lateral_offset_b_m,
				"curve_position_b": position_b,
				"point_xz": midpoint_xz,
				"midpoint_3d": (position_a + position_b) * 0.5,
				"horizontal_residual_m": float(refined["horizontal_residual_m"]),
				"is_tangent_contact": is_tangent_contact,
				# Preserve the sampling evidence used to reach this result. Adjacent
				# non-crossing chord pairs can all converge to the same flat tangency,
				# even when float precision makes their final tangent-sine estimates
				# differ slightly. This lets deduplication merge only that seed family
				# without merging genuine roots seeded by crossing chords.
				"chord_crossing_seed": has_chord_crossing_evidence,
				"nearby_chord_crossing_seed_count": nearby_crossing_seed_count,
				"refinement_candidate_chord_crosses": bool(candidate_pair.get("chord_crosses", false)),
				"refinement_seed_t_a": float(candidate_pair["initial_t_a"]),
				"refinement_seed_t_b": float(candidate_pair["initial_t_b"]),
				"tangent_sine": tangent_sine,
				"tangent_classification_sine_threshold": DEFAULT_CURVE_CURVE_TANGENT_CLASSIFICATION_SINE,
				"distance_from_search_center_m": distance_from_center,
				"vertical_separation_m": absf(position_a.y - position_b.y),
				"elevation_compatible": absf(position_a.y - position_b.y) < vertical_tolerance,
				"is_grade_separated": absf(position_a.y - position_b.y) >= vertical_tolerance,
				"curve_a_id": options.get("curve_a_id", "offset_curve_a"),
				"curve_b_id": options.get("curve_b_id", "offset_curve_b"),
			}
			var merged_tangent_candidate: bool = _append_unique_curve_curve_intersection(
				intersections, intersection,
				duplicate_position_tolerance, duplicate_parameter_tolerance,
				tangent_duplicate_parameter_tolerance_a,
				tangent_duplicate_parameter_tolerance_b)
			if merged_tangent_candidate:
				tangent_contact_merge_count += 1
		else:
			if rejected_candidates.size() < 24:
				rejected_candidates.append({
					"t_a": refined["t_a"],
					"t_b": refined["t_b"],
					"horizontal_residual_m": refined["horizontal_residual_m"],
					"reason": rejection_reason,
				})

	_sort_curve_curve_intersections(intersections)
	var status: String = "no_intersection"
	if not intersections.is_empty():
		status = "intersections_found"
	elif not rejected_candidates.is_empty():
		status = "all_candidates_rejected"
	return {
		"valid": true,
		"has_intersections": not intersections.is_empty(),
		"status": status,
		"candidate_type": "offset_curve_curve_intersection",
		"intersections": intersections,
		"rejected_candidates": rejected_candidates,
		"intersection_count": intersections.size(),
		"rejected_candidate_count": rejected_candidates.size(),
		"raw_candidate_pair_count": candidate_pairs.size(),
		"chord_crossing_candidate_pair_count": chord_crossing_candidate_pair_count,
		"tangent_contact_candidate_count": tangent_contact_candidate_count,
		"tangent_contact_merge_count": tangent_contact_merge_count,
		"locally_associated_crossing_evidence_count": locally_associated_crossing_evidence_count,
		"tangent_classification_sine_threshold": DEFAULT_CURVE_CURVE_TANGENT_CLASSIFICATION_SINE,
		"tangent_duplicate_parameter_tolerance_a": tangent_duplicate_parameter_tolerance_a,
		"tangent_duplicate_parameter_tolerance_b": tangent_duplicate_parameter_tolerance_b,
		"candidate_window_padding_fraction": candidate_window_padding_fraction,
		"nearest_rejected_residual_m": nearest_rejected_residual,
		"sample_count_a": sample_count + 1,
		"sample_count_b": sample_count + 1,
		"invalid_sample_count_a": samples_a.size() - valid_a,
		"invalid_sample_count_b": samples_b.size() - valid_b,
		"curve_a_id": options.get("curve_a_id", "offset_curve_a"),
		"curve_b_id": options.get("curve_b_id", "offset_curve_b"),
		"span_index_a": span_index_a,
		"span_index_b": span_index_b,
		"curve_a_t_min": curve_a_t_min,
		"curve_a_t_max": curve_a_t_max,
		"curve_b_t_min": curve_b_t_min,
		"curve_b_t_max": curve_b_t_max,
	}

## Finds the bounded closest pair between two mathematical offset Bezier spans.
## The query is calculation-only and never modifies either Curve3D. If the spans
## have one or more bounded intersections, the nearest-to-centre intersection is
## returned as the zero-horizontal-separation closest pair. Otherwise, a sampled
## 2D parameter grid is used to identify every disconnected local-minimum basin;
## each basin is refined independently so a single global minimizer cannot miss a
## second, spatially separate closest approach.
##
## For a continuum of equal minima (for example, parallel straight offsets),
## adjacent grid minima are grouped into one connected basin and the representative
## nearest `search_center` is selected deterministically.
static func closest_bounded_offset_curve_pair(
		curve_a: Curve3D,
		span_index_a: int,
		lateral_offset_a_m: float,
		curve_b: Curve3D,
		span_index_b: int,
		lateral_offset_b_m: float,
		search_center: Vector3,
		max_search_radius_m: float,
		curve_a_t_min: float = 0.0,
		curve_a_t_max: float = 1.0,
		curve_b_t_min: float = 0.0,
		curve_b_t_max: float = 1.0,
		options: Dictionary = {}) -> Dictionary:
	# Reuse the intersection query as the single source of input validation and
	# to guarantee that true intersections are never downgraded to fallbacks.
	var intersection_query: Dictionary = intersect_bounded_offset_curves(
		curve_a, span_index_a, lateral_offset_a_m,
		curve_b, span_index_b, lateral_offset_b_m,
		search_center, max_search_radius_m,
		curve_a_t_min, curve_a_t_max, curve_b_t_min, curve_b_t_max,
		options)
	if not bool(intersection_query.get("valid", false)):
		return intersection_query

	var vertical_tolerance: float = maxf(
		float(options.get("vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M)), 0.0)
	var radius_tolerance: float = maxf(
		float(options.get("search_radius_tolerance_m", DEFAULT_RESIDUAL_TOLERANCE_M)), 0.0)
	var search_center_xz: Vector2 = _to_xz(search_center)
	var bounded_radius_m: float = max_search_radius_m + radius_tolerance
	var max_radius_sq: float = bounded_radius_m * bounded_radius_m

	# A genuine projected intersection is the unique zero-horizontal-separation
	# closest pair at that crossing. When multiple crossings exist, choose the one
	# nearest the caller's junction centre, not whichever root happened to be found first.
	if bool(intersection_query.get("has_intersections", false)):
		var best_intersection: Dictionary = {}
		var best_center_distance: float = INF
		var best_residual: float = INF
		for intersection_variant in intersection_query.get("intersections", []):
			var intersection: Dictionary = intersection_variant
			var position_a: Vector3 = intersection["curve_position_a"]
			var position_b: Vector3 = intersection["curve_position_b"]
			var point_a_xz: Vector2 = _to_xz(position_a)
			var point_b_xz: Vector2 = _to_xz(position_b)
			if point_a_xz.distance_squared_to(search_center_xz) > max_radius_sq \
					or point_b_xz.distance_squared_to(search_center_xz) > max_radius_sq:
				continue
			var midpoint_xz: Vector2 = (point_a_xz + point_b_xz) * 0.5
			var center_distance: float = midpoint_xz.distance_to(search_center_xz)
			var residual: float = float(intersection.get("horizontal_residual_m", INF))
			if center_distance < best_center_distance - DEFAULT_TIE_TOLERANCE_M \
					or (absf(center_distance - best_center_distance) <= DEFAULT_TIE_TOLERANCE_M \
					and residual < best_residual):
				best_intersection = intersection
				best_center_distance = center_distance
				best_residual = residual
		if not best_intersection.is_empty():
			var intersection_position_a: Vector3 = best_intersection["curve_position_a"]
			var intersection_position_b: Vector3 = best_intersection["curve_position_b"]
			var intersection_vertical_separation: float = absf(
				intersection_position_a.y - intersection_position_b.y)
			return {
				"valid": true,
				"has_pair": true,
				"status": "closest_pair_at_intersection",
				"relationship": "intersecting",
				"candidate_type": "bounded_offset_curve_closest_pair",
				"is_actual_intersection": true,
				"is_coincident_interval": false,
				"span_index_a": span_index_a,
				"span_index_b": span_index_b,
				"t_a": float(best_intersection["t_a"]),
				"t_b": float(best_intersection["t_b"]),
				"lateral_offset_a_m": lateral_offset_a_m,
				"lateral_offset_b_m": lateral_offset_b_m,
				"position_a": intersection_position_a,
				"position_b": intersection_position_b,
				"midpoint_3d": (intersection_position_a + intersection_position_b) * 0.5,
				"horizontal_separation_m": float(best_intersection.get("horizontal_residual_m", 0.0)),
				"vertical_separation_m": intersection_vertical_separation,
				"elevation_compatible": intersection_vertical_separation < vertical_tolerance,
				"is_grade_separated": intersection_vertical_separation >= vertical_tolerance,
				"distance_from_search_center_m": best_center_distance,
				"intersection_count": int(intersection_query.get("intersection_count", 0)),
				"selected_intersection": best_intersection.duplicate(true),
				"curve_a_id": options.get("curve_a_id", "offset_curve_a"),
				"curve_b_id": options.get("curve_b_id", "offset_curve_b"),
			}

	var coincident_interval: bool = bool(intersection_query.get("is_coincident_interval", false)) \
			and bool(intersection_query.get("has_bounded_overlap", false))
	# A pair of straight, parallel offset spans has a continuum of equally close
	# pairs wherever their longitudinal intervals overlap. Coordinate descent cannot
	# move along that flat diagonal valley reliably, so resolve this special case
	# analytically by projecting the search centre onto the shared station interval.
	if not coincident_interval:
		var parallel_continuum: Dictionary = _try_resolve_linear_parallel_offset_continuum(
			curve_a, span_index_a, lateral_offset_a_m, curve_a_t_min, curve_a_t_max,
			curve_b, span_index_b, lateral_offset_b_m, curve_b_t_min, curve_b_t_max,
			search_center, max_search_radius_m, vertical_tolerance, options)
		if bool(parallel_continuum.get("valid", false)) \
				and bool(parallel_continuum.get("has_pair", false)):
			parallel_continuum["intersection_query_status"] = str(
				intersection_query.get("status", "no_intersection"))
			parallel_continuum["curve_a_id"] = options.get("curve_a_id", "offset_curve_a")
			parallel_continuum["curve_b_id"] = options.get("curve_b_id", "offset_curve_b")
			return parallel_continuum
	var sample_count: int = clampi(
		int(options.get("closest_pair_sample_count", DEFAULT_CLOSEST_PAIR_SAMPLE_COUNT)),
		MIN_CLOSEST_PAIR_SAMPLE_COUNT, MAX_CLOSEST_PAIR_SAMPLE_COUNT)
	var grid_epsilon_m2: float = maxf(
		float(options.get("closest_pair_grid_minimum_epsilon_m2", DEFAULT_CLOSEST_PAIR_GRID_EPSILON_M2)),
		0.0)
	var tie_tolerance_m: float = maxf(
		float(options.get("closest_pair_tie_tolerance_m", DEFAULT_CLOSEST_PAIR_TIE_TOLERANCE_M)),
		0.0)
	var refinement_iterations: int = clampi(
		int(options.get("closest_pair_refinement_iterations", DEFAULT_CLOSEST_PAIR_GOLDEN_ITERATIONS)),
		8, 48)
	var coordinate_rounds: int = clampi(
		int(options.get("closest_pair_coordinate_rounds", DEFAULT_CLOSEST_PAIR_COORDINATE_ROUNDS)),
		2, 16)

	var samples_a: Array[Dictionary] = _sample_offset_span(
		curve_a, span_index_a, lateral_offset_a_m,
		curve_a_t_min, curve_a_t_max, sample_count)
	var samples_b: Array[Dictionary] = _sample_offset_span(
		curve_b, span_index_b, lateral_offset_b_m,
		curve_b_t_min, curve_b_t_max, sample_count)
	var grid: Array = []
	var finite_grid_sample_count: int = 0
	for index_a in range(sample_count + 1):
		var row: Array[float] = []
		var sample_a: Dictionary = samples_a[index_a]
		for index_b in range(sample_count + 1):
			var sample_b: Dictionary = samples_b[index_b]
			var distance_squared: float = INF
			if bool(sample_a.get("valid", false)) and bool(sample_b.get("valid", false)):
				var position_a: Vector3 = sample_a["position"]
				var position_b: Vector3 = sample_b["position"]
				var point_a_xz: Vector2 = _to_xz(position_a)
				var point_b_xz: Vector2 = _to_xz(position_b)
				# Bound both members of the pair, not merely their midpoint. This
				# prevents a long separated pair from straddling the search disk.
				if point_a_xz.distance_squared_to(search_center_xz) <= max_radius_sq \
						and point_b_xz.distance_squared_to(search_center_xz) <= max_radius_sq:
					distance_squared = point_a_xz.distance_squared_to(point_b_xz)
					finite_grid_sample_count += 1
			row.append(distance_squared)
		grid.append(row)
	if finite_grid_sample_count == 0:
		return {
			"valid": true,
			"has_pair": false,
			"status": "no_pair_within_search_radius",
			"reason": "no_parameter_pair_places_both_offsets_inside_search_radius",
			"candidate_type": "bounded_offset_curve_closest_pair",
			"is_actual_intersection": false,
			"is_coincident_interval": coincident_interval,
			"sample_count_a": sample_count + 1,
			"sample_count_b": sample_count + 1,
			"finite_grid_sample_count": 0,
		}

	var seed_cells: Array[Vector2i] = _collect_curve_pair_local_minimum_cells(
		grid, sample_count, grid_epsilon_m2)
	if seed_cells.is_empty():
		var fallback_cell: Vector2i = _find_best_curve_pair_grid_cell(
			grid, samples_a, samples_b, search_center_xz, tie_tolerance_m)
		if fallback_cell.x >= 0:
			seed_cells.append(fallback_cell)
	if seed_cells.is_empty():
		return {
			"valid": true,
			"has_pair": false,
			"status": "no_valid_local_minimum",
			"reason": "bounded_grid_has_no_finite_candidate_pair",
			"candidate_type": "bounded_offset_curve_closest_pair",
			"is_actual_intersection": false,
			"is_coincident_interval": coincident_interval,
			"finite_grid_sample_count": finite_grid_sample_count,
		}

	var components: Array = _connected_curve_pair_minimum_components(seed_cells)
	var step_a: float = (curve_a_t_max - curve_a_t_min) / float(sample_count)
	var step_b: float = (curve_b_t_max - curve_b_t_min) / float(sample_count)
	var local_minima: Array[Dictionary] = []
	for component_index in range(components.size()):
		var component: Array = components[component_index]
		var seed_cell: Vector2i = _find_best_curve_pair_component_cell(
			component, grid, samples_a, samples_b, search_center_xz, tie_tolerance_m)
		if seed_cell.x < 0:
			continue
		var seed_t_a: float = float(samples_a[seed_cell.x]["t"])
		var seed_t_b: float = float(samples_b[seed_cell.y]["t"])
		var seed_result: Dictionary = _make_offset_curve_pair_candidate(
			curve_a, span_index_a, lateral_offset_a_m,
			curve_b, span_index_b, lateral_offset_b_m,
			seed_t_a, seed_t_b, search_center_xz, vertical_tolerance,
			coincident_interval, component_index, component.size())
		if not bool(seed_result.get("valid", false)):
			continue

		var local_a_min: float = maxf(curve_a_t_min, seed_t_a - step_a)
		var local_a_max: float = minf(curve_a_t_max, seed_t_a + step_a)
		var local_b_min: float = maxf(curve_b_t_min, seed_t_b - step_b)
		var local_b_max: float = minf(curve_b_t_max, seed_t_b + step_b)
		var refined: Dictionary = _refine_bounded_offset_curve_pair_minimum(
			curve_a, span_index_a, lateral_offset_a_m,
			curve_b, span_index_b, lateral_offset_b_m,
			seed_t_a, seed_t_b,
			local_a_min, local_a_max, local_b_min, local_b_max,
			search_center_xz, refinement_iterations, coordinate_rounds)
		var selected_candidate: Dictionary = seed_result
		if bool(refined.get("valid", false)):
			var refined_position_a: Vector3 = refined["position_a"]
			var refined_position_b: Vector3 = refined["position_b"]
			var refined_in_search_disk: bool = \
					_to_xz(refined_position_a).distance_squared_to(search_center_xz) <= max_radius_sq \
					and _to_xz(refined_position_b).distance_squared_to(search_center_xz) <= max_radius_sq
			if refined_in_search_disk:
				var refined_candidate: Dictionary = _make_offset_curve_pair_candidate(
					curve_a, span_index_a, lateral_offset_a_m,
					curve_b, span_index_b, lateral_offset_b_m,
					float(refined["t_a"]), float(refined["t_b"]),
					search_center_xz, vertical_tolerance,
					coincident_interval, component_index, component.size())
				if bool(refined_candidate.get("valid", false)) \
						and _is_better_offset_curve_pair_candidate(
						refined_candidate, selected_candidate, tie_tolerance_m):
					selected_candidate = refined_candidate
		selected_candidate["seed_t_a"] = seed_t_a
		selected_candidate["seed_t_b"] = seed_t_b
		selected_candidate["seed_cell_count"] = component.size()
		local_minima.append(selected_candidate)

	if local_minima.is_empty():
		return {
			"valid": true,
			"has_pair": false,
			"status": "no_refined_pair_within_search_radius",
			"reason": "all_local_minima_failed_refinement_or_radius_validation",
			"candidate_type": "bounded_offset_curve_closest_pair",
			"is_actual_intersection": false,
			"is_coincident_interval": coincident_interval,
			"local_minimum_seed_count": seed_cells.size(),
			"local_minimum_component_count": components.size(),
		}

	var best_index: int = 0
	for candidate_index in range(1, local_minima.size()):
		if _is_better_offset_curve_pair_candidate(
			local_minima[candidate_index], local_minima[best_index], tie_tolerance_m):
			best_index = candidate_index
	var best_candidate: Dictionary = local_minima[best_index]
	local_minima.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		var separation_a: float = float(a["horizontal_separation_m"])
		var separation_b: float = float(b["horizontal_separation_m"])
		if absf(separation_a - separation_b) > tie_tolerance_m:
			return separation_a < separation_b
		return float(a["distance_from_search_center_m"]) < float(b["distance_from_search_center_m"]))
	var relationship: String = "coincident_interval" if coincident_interval else "non_intersecting"
	if not coincident_interval:
		var best_eval_a: Dictionary = OffsetGeometry.evaluate(
			curve_a, span_index_a, float(best_candidate["t_a"]), lateral_offset_a_m)
		var best_eval_b: Dictionary = OffsetGeometry.evaluate(
			curve_b, span_index_b, float(best_candidate["t_b"]), lateral_offset_b_m)
		if bool(best_eval_a.get("valid", false)) and bool(best_eval_b.get("valid", false)):
			var tangent_a: Vector2 = Vector2(best_eval_a["derivative"].x, best_eval_a["derivative"].z)
			var tangent_b: Vector2 = Vector2(best_eval_b["derivative"].x, best_eval_b["derivative"].z)
			var tangent_product: float = tangent_a.length() * tangent_b.length()
			if tangent_product > INPUT_EPSILON \
					and absf(tangent_a.cross(tangent_b)) / tangent_product <= DEFAULT_CURVE_CURVE_TANGENT_PARALLEL_SINE:
				relationship = "parallel_or_near_parallel"
	return {
		"valid": true,
		"has_pair": true,
		"status": "closest_pair_on_coincident_interval" if coincident_interval else "closest_pair",
		"relationship": relationship,
		"candidate_type": "bounded_offset_curve_closest_pair",
		"is_actual_intersection": false,
		"is_coincident_interval": coincident_interval,
		"span_index_a": span_index_a,
		"span_index_b": span_index_b,
		"t_a": float(best_candidate["t_a"]),
		"t_b": float(best_candidate["t_b"]),
		"lateral_offset_a_m": lateral_offset_a_m,
		"lateral_offset_b_m": lateral_offset_b_m,
		"position_a": best_candidate["position_a"],
		"position_b": best_candidate["position_b"],
		"midpoint_3d": best_candidate["midpoint_3d"],
		"horizontal_separation_m": float(best_candidate["horizontal_separation_m"]),
		"vertical_separation_m": float(best_candidate["vertical_separation_m"]),
		"elevation_compatible": bool(best_candidate["elevation_compatible"]),
		"is_grade_separated": bool(best_candidate["is_grade_separated"]),
		"distance_from_search_center_m": float(best_candidate["distance_from_search_center_m"]),
		"local_minima": local_minima,
		"local_minimum_count": local_minima.size(),
		"local_minimum_seed_count": seed_cells.size(),
		"local_minimum_component_count": components.size(),
		"finite_grid_sample_count": finite_grid_sample_count,
		"sample_count_a": sample_count + 1,
		"sample_count_b": sample_count + 1,
		"search_radius_m": max_search_radius_m,
		"curve_a_t_min": curve_a_t_min,
		"curve_a_t_max": curve_a_t_max,
		"curve_b_t_min": curve_b_t_min,
		"curve_b_t_max": curve_b_t_max,
		"curve_a_id": options.get("curve_a_id", "offset_curve_a"),
		"curve_b_id": options.get("curve_b_id", "offset_curve_b"),
		"intersection_query_status": str(intersection_query.get("status", "no_intersection")),
	}


## Finds a bounded closest pair between one mathematical offset Bezier span and a
## finite tangent path. The tangent point is the analytic XZ projection of each
## evaluated curve point, clamped to the finite station interval (and search disk).
## Step 5B remains authoritative for actual intersections and input validation.
## Disconnected minima are found and refined independently; straight parallel and
## coincident continua receive deterministic centre-nearest representatives.
static func closest_bounded_offset_curve_line_pair(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		tangent_path: Dictionary,
		search_center: Vector3,
		max_search_radius_m: float,
		curve_t_min: float = 0.0,
		curve_t_max: float = 1.0,
		options: Dictionary = {}) -> Dictionary:
	# Reuse Step 5B as the validation gate and preserve actual intersections.
	var intersection_query: Dictionary = intersect_bounded_offset_curve_with_line(
		curve, span_index, lateral_offset_m, tangent_path,
		search_center, max_search_radius_m, curve_t_min, curve_t_max, options)
	if not bool(intersection_query.get("valid", false)):
		return intersection_query

	var prepared_line: Dictionary = _prepare_line(tangent_path, "tangent_path")
	if not bool(prepared_line.get("valid", false)):
		return prepared_line
	var vertical_tolerance: float = maxf(
		float(options.get("vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M)), 0.0)
	var radius_tolerance: float = maxf(
		float(options.get("search_radius_tolerance_m", DEFAULT_RESIDUAL_TOLERANCE_M)), 0.0)
	var bounded_radius_m: float = max_search_radius_m + radius_tolerance
	var radius_squared: float = bounded_radius_m * bounded_radius_m
	var search_center_xz: Vector2 = _to_xz(search_center)
	var clipped_line: Dictionary = _clip_line_to_search_disk(
		prepared_line, search_center, bounded_radius_m)
	if not bool(clipped_line.get("valid", false)):
		return {
			"valid": true,
			"has_pair": false,
			"status": "no_pair_within_search_radius",
			"reason": "finite_tangent_path_does_not_enter_search_disk",
			"candidate_type": "bounded_offset_curve_tangent_closest_pair",
			"is_actual_intersection": false,
			"intersection_query_status": str(intersection_query.get("status", "no_intersection")),
		}

	# A true isolated intersection is always returned as such, never relabelled as
	# an ordinary proximity fallback. When there are several, choose nearest centre.
	var best_intersection: Dictionary = {}
	var best_intersection_center_distance: float = INF
	var best_intersection_residual: float = INF
	for intersection_variant in intersection_query.get("intersections", []):
		var intersection: Dictionary = intersection_variant
		var curve_position: Vector3 = intersection["curve_position"]
		var tangent_position: Vector3 = intersection["tangent_position"]
		var curve_xz: Vector2 = _to_xz(curve_position)
		var tangent_xz: Vector2 = _to_xz(tangent_position)
		if curve_xz.distance_squared_to(search_center_xz) > radius_squared \
				or tangent_xz.distance_squared_to(search_center_xz) > radius_squared:
			continue
		var midpoint: Vector3 = (curve_position + tangent_position) * 0.5
		var center_distance: float = _to_xz(midpoint).distance_to(search_center_xz)
		var residual: float = float(intersection.get("horizontal_residual_m", INF))
		if center_distance < best_intersection_center_distance - DEFAULT_TIE_TOLERANCE_M \
				or (absf(center_distance - best_intersection_center_distance) <= DEFAULT_TIE_TOLERANCE_M \
				and residual < best_intersection_residual):
			best_intersection = intersection
			best_intersection_center_distance = center_distance
			best_intersection_residual = residual
	if not best_intersection.is_empty():
		var intersection_curve_position: Vector3 = best_intersection["curve_position"]
		var intersection_tangent_position: Vector3 = best_intersection["tangent_position"]
		var intersection_vertical_separation: float = absf(
			intersection_curve_position.y - intersection_tangent_position.y)
		return {
			"valid": true,
			"has_pair": true,
			"status": "closest_pair_at_intersection",
			"relationship": "intersecting",
			"candidate_type": "bounded_offset_curve_tangent_closest_pair",
			"is_actual_intersection": true,
			"is_coincident_interval": false,
			"span_index": span_index,
			"t": float(best_intersection["t"]),
			"lateral_offset_m": lateral_offset_m,
			"tangent_station_m": float(best_intersection["tangent_station_m"]),
			"curve_position": intersection_curve_position,
			"tangent_position": intersection_tangent_position,
			"midpoint_3d": (intersection_curve_position + intersection_tangent_position) * 0.5,
			"horizontal_separation_m": float(best_intersection.get("horizontal_residual_m", 0.0)),
			"vertical_separation_m": intersection_vertical_separation,
			"elevation_compatible": intersection_vertical_separation < vertical_tolerance,
			"is_grade_separated": intersection_vertical_separation >= vertical_tolerance,
			"distance_from_search_center_m": best_intersection_center_distance,
			"intersection_count": int(intersection_query.get("intersection_count", 0)),
			"selected_intersection": best_intersection.duplicate(true),
			"curve_id": options.get("curve_id", "offset_curve"),
			"tangent_id": prepared_line["id"],
			"intersection_query_status": str(intersection_query.get("status", "no_intersection")),
		}

	var coincident_interval: bool = bool(intersection_query.get("has_bounded_overlap", false)) \
			and str(intersection_query.get("status", "")) == "coincident_or_collinear_overlap"
	if coincident_interval:
		var coincident_result: Dictionary = _try_resolve_coincident_offset_curve_line_interval(
			curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
			prepared_line, clipped_line, intersection_query,
			search_center_xz, radius_squared, max_search_radius_m, vertical_tolerance, options)
		if bool(coincident_result.get("valid", false)) \
				and bool(coincident_result.get("has_pair", false)):
			return coincident_result
	else:
		var parallel_continuum: Dictionary = _try_resolve_linear_parallel_offset_curve_line_continuum(
			curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
			prepared_line, clipped_line, search_center_xz,
			radius_squared, max_search_radius_m, vertical_tolerance, options)
		if bool(parallel_continuum.get("valid", false)) \
				and bool(parallel_continuum.get("has_pair", false)):
			parallel_continuum["intersection_query_status"] = str(
				intersection_query.get("status", "no_intersection"))
			return parallel_continuum

	var sample_count: int = clampi(
		int(options.get("closest_pair_sample_count", DEFAULT_CLOSEST_PAIR_SAMPLE_COUNT)),
		MIN_CLOSEST_PAIR_SAMPLE_COUNT, MAX_CLOSEST_PAIR_SAMPLE_COUNT)
	var grid_epsilon_m2: float = maxf(
		float(options.get("closest_pair_grid_minimum_epsilon_m2", DEFAULT_CLOSEST_PAIR_GRID_EPSILON_M2)),
		0.0)
	var tie_tolerance_m: float = maxf(
		float(options.get("closest_pair_tie_tolerance_m", DEFAULT_CLOSEST_PAIR_TIE_TOLERANCE_M)),
		0.0)
	var refinement_iterations: int = clampi(
		int(options.get("closest_pair_refinement_iterations", DEFAULT_CLOSEST_PAIR_GOLDEN_ITERATIONS)),
		8, 48)
	var search_distance_samples: Array[float] = []
	var sample_candidates: Array[Dictionary] = []
	var valid_sample_count: int = 0
	for sample_index in range(sample_count + 1):
		var sample_t: float = lerpf(
			curve_t_min, curve_t_max, float(sample_index) / float(sample_count))
		var candidate: Dictionary = _make_offset_curve_line_candidate(
			curve, span_index, lateral_offset_m, sample_t,
			prepared_line, clipped_line, search_center_xz, radius_squared, vertical_tolerance)
		sample_candidates.append(candidate)
		if bool(candidate.get("valid", false)):
			valid_sample_count += 1
			var separation: float = float(candidate["horizontal_separation_m"])
			search_distance_samples.append(separation * separation)
		else:
			search_distance_samples.append(INF)

	if valid_sample_count == 0:
		return {
			"valid": true,
			"has_pair": false,
			"status": "no_pair_within_search_radius",
			"reason": "no_sampled_curve_point_and_projected_tangent_point_are_both_inside_search_disk",
			"candidate_type": "bounded_offset_curve_tangent_closest_pair",
			"is_actual_intersection": false,
			"is_coincident_interval": coincident_interval,
			"sample_count": sample_count + 1,
			"valid_sample_count": 0,
			"intersection_query_status": str(intersection_query.get("status", "no_intersection")),
		}

	var seed_samples: Array[int] = _collect_offset_curve_line_local_minimum_samples(
		search_distance_samples, grid_epsilon_m2)
	if seed_samples.is_empty():
		var fallback_index: int = -1
		for sample_index in range(sample_candidates.size()):
			var candidate: Dictionary = sample_candidates[sample_index]
			if not bool(candidate.get("valid", false)):
				continue
			if fallback_index < 0 or _is_better_offset_curve_line_candidate(
				candidate, sample_candidates[fallback_index], tie_tolerance_m):
				fallback_index = sample_index
		if fallback_index >= 0:
			seed_samples.append(fallback_index)
	if seed_samples.is_empty():
		return {
			"valid": true,
			"has_pair": false,
			"status": "no_valid_local_minimum",
			"reason": "bounded_parameter_samples_have_no_finite_candidate",
			"candidate_type": "bounded_offset_curve_tangent_closest_pair",
			"is_actual_intersection": false,
			"is_coincident_interval": coincident_interval,
			"finite_sample_count": valid_sample_count,
		}

	var components: Array = _connected_offset_curve_line_minimum_components(seed_samples)
	var local_minima: Array[Dictionary] = []
	for component_index in range(components.size()):
		var component: Array = components[component_index]
		var seed_index: int = _find_best_offset_curve_line_component_sample(
			component, sample_candidates, tie_tolerance_m)
		if seed_index < 0:
			continue
		var seed_candidate: Dictionary = sample_candidates[seed_index].duplicate(true)
		var seed_t: float = float(seed_candidate["t"])
		var first_component_index: int = int(component[0])
		var last_component_index: int = int(component[component.size() - 1])
		var refinement_min: float = maxf(
			curve_t_min, lerpf(curve_t_min, curve_t_max,
				float(first_component_index - 1) / float(sample_count)))
		var refinement_max: float = minf(
			curve_t_max, lerpf(curve_t_min, curve_t_max,
				float(last_component_index + 1) / float(sample_count)))
		var selected_candidate: Dictionary = seed_candidate
		if refinement_max > refinement_min + INPUT_EPSILON:
			var refined: Dictionary = _minimize_bounded_offset_curve_line_parameter(
				curve, span_index, lateral_offset_m, prepared_line, clipped_line,
				search_center_xz, radius_squared, vertical_tolerance,
				refinement_min, refinement_max, seed_t, refinement_iterations)
			if bool(refined.get("valid", false)):
				var refined_candidate: Dictionary = _make_offset_curve_line_candidate(
					curve, span_index, lateral_offset_m, float(refined["t"]),
					prepared_line, clipped_line, search_center_xz, radius_squared, vertical_tolerance)
				if bool(refined_candidate.get("valid", false)) \
						and _is_better_offset_curve_line_candidate(
						refined_candidate, selected_candidate, tie_tolerance_m):
					selected_candidate = refined_candidate
		selected_candidate["local_minimum_index"] = component_index
		selected_candidate["seed_sample_count"] = component.size()
		selected_candidate["seed_t_min"] = lerpf(
			curve_t_min, curve_t_max, float(first_component_index) / float(sample_count))
		selected_candidate["seed_t_max"] = lerpf(
			curve_t_min, curve_t_max, float(last_component_index) / float(sample_count))
		local_minima.append(selected_candidate)

	if local_minima.is_empty():
		return {
			"valid": true,
			"has_pair": false,
			"status": "no_refined_pair_within_search_radius",
			"reason": "all_local_minimum_basins_failed_refinement_or_radius_validation",
			"candidate_type": "bounded_offset_curve_tangent_closest_pair",
			"is_actual_intersection": false,
			"is_coincident_interval": coincident_interval,
			"local_minimum_seed_count": seed_samples.size(),
			"local_minimum_component_count": components.size(),
		}

	local_minima.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		var separation_a: float = float(a["horizontal_separation_m"])
		var separation_b: float = float(b["horizontal_separation_m"])
		if absf(separation_a - separation_b) > tie_tolerance_m:
			return separation_a < separation_b
		var centre_distance_a: float = float(a["distance_from_search_center_m"])
		var centre_distance_b: float = float(b["distance_from_search_center_m"])
		if absf(centre_distance_a - centre_distance_b) > DEFAULT_TIE_TOLERANCE_M:
			return centre_distance_a < centre_distance_b
		return float(a["t"]) < float(b["t"]))
	var best_candidate: Dictionary = local_minima[0]
	var relationship: String = "coincident_interval" if coincident_interval else "non_intersecting"
	if not coincident_interval:
		var curve_evaluation: Dictionary = OffsetGeometry.evaluate(
			curve, span_index, float(best_candidate["t"]), lateral_offset_m)
		if bool(curve_evaluation.get("valid", false)):
			var curve_tangent: Vector2 = Vector2(
				curve_evaluation["derivative"].x, curve_evaluation["derivative"].z)
			var tangent_direction: Vector2 = prepared_line["direction_xz"]
			if curve_tangent.length_squared() > INPUT_EPSILON:
				var parallel_sine: float = absf(curve_tangent.normalized().cross(tangent_direction))
				if parallel_sine <= DEFAULT_CURVE_CURVE_TANGENT_CLASSIFICATION_SINE:
					relationship = "parallel_or_near_parallel"
	return {
		"valid": true,
		"has_pair": true,
		"status": "closest_pair_on_coincident_interval" if coincident_interval else "closest_pair",
		"relationship": relationship,
		"candidate_type": "bounded_offset_curve_tangent_closest_pair",
		"is_actual_intersection": false,
		"is_coincident_interval": coincident_interval,
		"span_index": span_index,
		"t": float(best_candidate["t"]),
		"lateral_offset_m": lateral_offset_m,
		"tangent_station_m": float(best_candidate["tangent_station_m"]),
		"curve_position": best_candidate["curve_position"],
		"tangent_position": best_candidate["tangent_position"],
		"midpoint_3d": best_candidate["midpoint_3d"],
		"horizontal_separation_m": float(best_candidate["horizontal_separation_m"]),
		"vertical_separation_m": float(best_candidate["vertical_separation_m"]),
		"elevation_compatible": bool(best_candidate["elevation_compatible"]),
		"is_grade_separated": bool(best_candidate["is_grade_separated"]),
		"distance_from_search_center_m": float(best_candidate["distance_from_search_center_m"]),
		"local_minima": local_minima,
		"local_minimum_count": local_minima.size(),
		"local_minimum_seed_count": seed_samples.size(),
		"local_minimum_component_count": components.size(),
		"sample_count": sample_count + 1,
		"valid_sample_count": valid_sample_count,
		"search_radius_m": max_search_radius_m,
		"curve_t_min": curve_t_min,
		"curve_t_max": curve_t_max,
		"tangent_station_min_m": float(clipped_line["min_station_m"]),
		"tangent_station_max_m": float(clipped_line["max_station_m"]),
		"curve_id": options.get("curve_id", "offset_curve"),
		"tangent_id": prepared_line["id"],
		"intersection_query_status": str(intersection_query.get("status", "no_intersection")),
		"selection_method": "sampled_projection_with_bounded_multi_basin_refinement",
	}


static func _collect_offset_curve_line_local_minimum_samples(
		distance_squared_samples: Array[float],
		grid_epsilon_m2: float) -> Array[int]:
	var seeds: Array[int] = []
	for sample_index in range(distance_squared_samples.size()):
		var current_distance: float = distance_squared_samples[sample_index]
		if not _is_finite_float(current_distance):
			continue
		var has_lower_neighbour: bool = false
		for neighbour_index in [sample_index - 1, sample_index + 1]:
			if neighbour_index < 0 or neighbour_index >= distance_squared_samples.size():
				continue
			var neighbour_distance: float = distance_squared_samples[neighbour_index]
			if _is_finite_float(neighbour_distance) \
					and neighbour_distance < current_distance - grid_epsilon_m2:
				has_lower_neighbour = true
				break
		if not has_lower_neighbour:
			seeds.append(sample_index)
	return seeds


static func _connected_offset_curve_line_minimum_components(seed_samples: Array[int]) -> Array:
	var components: Array = []
	var current_component: Array[int] = []
	var previous_index: int = -2
	for sample_index in seed_samples:
		if current_component.is_empty() or sample_index <= previous_index + 1:
			current_component.append(sample_index)
		else:
			components.append(current_component)
			current_component = []
			current_component.append(sample_index)
		previous_index = sample_index
	if not current_component.is_empty():
		components.append(current_component)
	return components


static func _find_best_offset_curve_line_component_sample(
		component: Array,
		sample_candidates: Array[Dictionary],
		tie_tolerance_m: float) -> int:
	var best_index: int = -1
	for sample_index_variant in component:
		var sample_index: int = int(sample_index_variant)
		var candidate: Dictionary = sample_candidates[sample_index]
		if not bool(candidate.get("valid", false)):
			continue
		if best_index < 0 or _is_better_offset_curve_line_candidate(
			candidate, sample_candidates[best_index], tie_tolerance_m):
			best_index = sample_index
	return best_index


static func _try_resolve_coincident_offset_curve_line_interval(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		curve_t_min: float,
		curve_t_max: float,
		prepared_line: Dictionary,
		clipped_line: Dictionary,
		intersection_query: Dictionary,
		search_center_xz: Vector2,
		radius_squared: float,
		max_search_radius_m: float,
		vertical_tolerance: float,
		options: Dictionary) -> Dictionary:
	var overlap_min: float = float(intersection_query.get("overlap_station_min_m", INF))
	var overlap_max: float = float(intersection_query.get("overlap_station_max_m", -INF))
	if not _is_finite_float(overlap_min) or not _is_finite_float(overlap_max) \
			or overlap_max < overlap_min - DEFAULT_PARAMETER_EPSILON_M:
		return {"valid": false, "reason": "coincident_overlap_station_bounds_are_invalid"}
	var line_origin_xz: Vector2 = _to_xz(prepared_line["origin"])
	var line_direction: Vector2 = prepared_line["direction_xz"]
	var centre_station: float = (search_center_xz - line_origin_xz).dot(line_direction)
	var target_station: float = clampf(centre_station, overlap_min, overlap_max)
	var selected_t: float = _parameter_at_offset_curve_line_station(
		curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
		prepared_line, target_station)
	var overlap_t_a: float = _parameter_at_offset_curve_line_station(
		curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
		prepared_line, overlap_min)
	var overlap_t_b: float = _parameter_at_offset_curve_line_station(
		curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
		prepared_line, overlap_max)
	var candidate: Dictionary = _make_offset_curve_line_candidate(
		curve, span_index, lateral_offset_m, selected_t,
		prepared_line, clipped_line, search_center_xz, radius_squared, vertical_tolerance)
	if not bool(candidate.get("valid", false)):
		return {"valid": false, "reason": "centre_nearest_coincident_pair_falls_outside_search_disk"}
	candidate["is_continuum"] = true
	candidate["continuum_station_min_m"] = overlap_min
	candidate["continuum_station_max_m"] = overlap_max
	candidate["continuum_t_min"] = minf(overlap_t_a, overlap_t_b)
	candidate["continuum_t_max"] = maxf(overlap_t_a, overlap_t_b)
	candidate["local_minimum_index"] = 0
	candidate["seed_sample_count"] = 0
	return {
		"valid": true,
		"has_pair": true,
		"status": "closest_pair_on_coincident_interval",
		"relationship": "coincident_interval",
		"candidate_type": "bounded_offset_curve_tangent_closest_pair",
		"is_actual_intersection": false,
		"is_coincident_interval": true,
		"span_index": span_index,
		"t": selected_t,
		"lateral_offset_m": lateral_offset_m,
		"tangent_station_m": float(candidate["tangent_station_m"]),
		"curve_position": candidate["curve_position"],
		"tangent_position": candidate["tangent_position"],
		"midpoint_3d": candidate["midpoint_3d"],
		"horizontal_separation_m": float(candidate["horizontal_separation_m"]),
		"vertical_separation_m": float(candidate["vertical_separation_m"]),
		"elevation_compatible": bool(candidate["elevation_compatible"]),
		"is_grade_separated": bool(candidate["is_grade_separated"]),
		"distance_from_search_center_m": float(candidate["distance_from_search_center_m"]),
		"local_minima": [candidate.duplicate(true)],
		"local_minimum_count": 1,
		"local_minimum_seed_count": 1,
		"local_minimum_component_count": 1,
		"sample_count": 0,
		"valid_sample_count": 0,
		"search_radius_m": max_search_radius_m,
		"curve_t_min": curve_t_min,
		"curve_t_max": curve_t_max,
		"tangent_station_min_m": float(clipped_line["min_station_m"]),
		"tangent_station_max_m": float(clipped_line["max_station_m"]),
		"curve_id": options.get("curve_id", "offset_curve"),
		"tangent_id": prepared_line["id"],
		"intersection_query_status": str(intersection_query.get("status", "coincident_or_collinear_overlap")),
		"selection_method": "centre_projection_on_coincident_station_interval",
	}


static func _try_resolve_linear_parallel_offset_curve_line_continuum(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		curve_t_min: float,
		curve_t_max: float,
		prepared_line: Dictionary,
		clipped_line: Dictionary,
		search_center_xz: Vector2,
		radius_squared: float,
		max_search_radius_m: float,
		vertical_tolerance: float,
		options: Dictionary) -> Dictionary:
	var straightness_tolerance: float = maxf(
		float(options.get("linear_continuum_straightness_tolerance_m", 0.0001)), 0.000001)
	var parallel_sine_tolerance: float = clampf(
		float(options.get("linear_continuum_parallel_sine_tolerance", 0.000001)),
		0.00000001, 0.001)
	var fractions: Array[float] = [0.0, 0.25, 0.5, 0.75, 1.0]
	var sampled_positions: Array[Vector3] = []
	var sampled_stations: Array[float] = []
	for fraction_variant in fractions:
		var fraction: float = float(fraction_variant)
		var parameter: float = lerpf(curve_t_min, curve_t_max, fraction)
		var evaluated: Dictionary = OffsetGeometry.evaluate(
			curve, span_index, parameter, lateral_offset_m)
		if not bool(evaluated.get("valid", false)):
			return {"valid": false, "reason": "invalid_parallel_continuum_curve_sample"}
		var position: Vector3 = evaluated["position"]
		var position_xz: Vector2 = _to_xz(position)
		var tangent: Vector2 = Vector2(evaluated["derivative"].x, evaluated["derivative"].z)
		if sampled_positions.is_empty():
			sampled_positions.append(position)
		else:
			var anchor_xz: Vector2 = _to_xz(sampled_positions[0])
			if absf((position_xz - anchor_xz).cross(prepared_line["direction_xz"])) > straightness_tolerance:
				return {"valid": false, "reason": "offset_curve_is_not_straight_and_parallel"}
			sampled_positions.append(position)
		if tangent.length_squared() > INPUT_EPSILON \
				and absf(tangent.normalized().cross(prepared_line["direction_xz"])) > parallel_sine_tolerance:
			return {"valid": false, "reason": "offset_curve_tangent_is_not_parallel"}
		var station: float = (position_xz - _to_xz(prepared_line["origin"])).dot(
			prepared_line["direction_xz"])
		sampled_stations.append(station)

	var station_start: float = sampled_stations[0]
	var station_end: float = sampled_stations[sampled_stations.size() - 1]
	if absf(station_end - station_start) <= straightness_tolerance:
		return {"valid": false, "reason": "parallel_offset_curve_has_no_longitudinal_extent"}
	var increasing: bool = station_end > station_start
	for station_index in range(1, sampled_stations.size()):
		var previous_station: float = sampled_stations[station_index - 1]
		var current_station: float = sampled_stations[station_index]
		if increasing and current_station < previous_station - straightness_tolerance:
			return {"valid": false, "reason": "parallel_offset_curve_station_is_not_monotonic"}
		if not increasing and current_station > previous_station + straightness_tolerance:
			return {"valid": false, "reason": "parallel_offset_curve_station_is_not_monotonic"}

	var overlap_min: float = maxf(
		minf(station_start, station_end), float(clipped_line["min_station_m"]))
	var overlap_max: float = minf(
		maxf(station_start, station_end), float(clipped_line["max_station_m"]))
	if overlap_max <= overlap_min + straightness_tolerance:
		return {"valid": false, "reason": "parallel_paths_have_no_shared_longitudinal_interval"}
	var centre_station: float = (
		search_center_xz - _to_xz(prepared_line["origin"])
		).dot(prepared_line["direction_xz"])
	var target_station: float = clampf(centre_station, overlap_min, overlap_max)
	var selected_t: float = _parameter_at_offset_curve_line_station(
		curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
		prepared_line, target_station)
	var overlap_t_a: float = _parameter_at_offset_curve_line_station(
		curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
		prepared_line, overlap_min)
	var overlap_t_b: float = _parameter_at_offset_curve_line_station(
		curve, span_index, lateral_offset_m, curve_t_min, curve_t_max,
		prepared_line, overlap_max)
	var candidate: Dictionary = _make_offset_curve_line_candidate(
		curve, span_index, lateral_offset_m, selected_t,
		prepared_line, clipped_line, search_center_xz, radius_squared, vertical_tolerance)
	if not bool(candidate.get("valid", false)):
		return {"valid": false, "reason": "centre_nearest_parallel_pair_falls_outside_search_disk"}
	var coincident_tolerance: float = maxf(
		float(options.get("coincident_tolerance_m", DEFAULT_OFFSET_COINCIDENT_TOLERANCE_M)),
		0.000001)
	if float(candidate["horizontal_separation_m"]) <= coincident_tolerance:
		return {"valid": false, "reason": "parallel_continuum_is_coincident"}
	candidate["is_continuum"] = true
	candidate["continuum_station_min_m"] = overlap_min
	candidate["continuum_station_max_m"] = overlap_max
	candidate["continuum_t_min"] = minf(overlap_t_a, overlap_t_b)
	candidate["continuum_t_max"] = maxf(overlap_t_a, overlap_t_b)
	candidate["local_minimum_index"] = 0
	candidate["seed_sample_count"] = fractions.size()
	return {
		"valid": true,
		"has_pair": true,
		"status": "closest_pair",
		"relationship": "parallel_or_near_parallel",
		"candidate_type": "bounded_offset_curve_tangent_closest_pair",
		"is_actual_intersection": false,
		"is_coincident_interval": false,
		"span_index": span_index,
		"t": selected_t,
		"lateral_offset_m": lateral_offset_m,
		"tangent_station_m": float(candidate["tangent_station_m"]),
		"curve_position": candidate["curve_position"],
		"tangent_position": candidate["tangent_position"],
		"midpoint_3d": candidate["midpoint_3d"],
		"horizontal_separation_m": float(candidate["horizontal_separation_m"]),
		"vertical_separation_m": float(candidate["vertical_separation_m"]),
		"elevation_compatible": bool(candidate["elevation_compatible"]),
		"is_grade_separated": bool(candidate["is_grade_separated"]),
		"distance_from_search_center_m": float(candidate["distance_from_search_center_m"]),
		"local_minima": [candidate.duplicate(true)],
		"local_minimum_count": 1,
		"local_minimum_seed_count": 1,
		"local_minimum_component_count": 1,
		"sample_count": fractions.size(),
		"valid_sample_count": fractions.size(),
		"search_radius_m": max_search_radius_m,
		"curve_t_min": curve_t_min,
		"curve_t_max": curve_t_max,
		"tangent_station_min_m": float(clipped_line["min_station_m"]),
		"tangent_station_max_m": float(clipped_line["max_station_m"]),
		"curve_id": options.get("curve_id", "offset_curve"),
		"tangent_id": prepared_line["id"],
		"selection_method": "centre_projection_on_shared_parallel_station_interval",
	}


static func _parameter_at_offset_curve_line_station(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		parameter_min: float,
		parameter_max: float,
		prepared_line: Dictionary,
		target_station: float) -> float:
	var origin_xz: Vector2 = _to_xz(prepared_line["origin"])
	var axis: Vector2 = prepared_line["direction_xz"]
	var start_evaluation: Dictionary = OffsetGeometry.evaluate(
		curve, span_index, parameter_min, lateral_offset_m)
	var end_evaluation: Dictionary = OffsetGeometry.evaluate(
		curve, span_index, parameter_max, lateral_offset_m)
	if not bool(start_evaluation.get("valid", false)) or not bool(end_evaluation.get("valid", false)):
		return parameter_min
	var start_station: float = (_to_xz(start_evaluation["position"]) - origin_xz).dot(axis)
	var end_station: float = (_to_xz(end_evaluation["position"]) - origin_xz).dot(axis)
	var increasing: bool = end_station >= start_station
	var low: float = parameter_min
	var high: float = parameter_max
	for _iteration in range(48):
		var middle: float = (low + high) * 0.5
		var evaluation: Dictionary = OffsetGeometry.evaluate(
			curve, span_index, middle, lateral_offset_m)
		if not bool(evaluation.get("valid", false)):
			break
		var station: float = (_to_xz(evaluation["position"]) - origin_xz).dot(axis)
		if increasing:
			if station < target_station:
				low = middle
			else:
				high = middle
		else:
			if station > target_station:
				low = middle
			else:
				high = middle
	return (low + high) * 0.5

static func _make_offset_curve_line_candidate(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		parameter: float,
		prepared_line: Dictionary,
		clipped_line: Dictionary,
		search_center_xz: Vector2,
		radius_squared: float,
		vertical_tolerance: float) -> Dictionary:
	var evaluated: Dictionary = OffsetGeometry.evaluate(
		curve, span_index, parameter, lateral_offset_m)
	if not bool(evaluated.get("valid", false)):
		return {"valid": false, "reason": str(evaluated.get("reason", "invalid_offset_evaluation"))}
	var curve_position: Vector3 = evaluated["position"]
	var curve_xz: Vector2 = _to_xz(curve_position)
	if curve_xz.distance_squared_to(search_center_xz) > radius_squared:
		return {"valid": false, "reason": "curve_position_outside_search_radius"}
	var line_origin: Vector3 = prepared_line["origin"]
	var line_origin_xz: Vector2 = _to_xz(line_origin)
	var line_direction: Vector2 = prepared_line["direction_xz"]
	var projected_station: float = (curve_xz - line_origin_xz).dot(line_direction)
	var tangent_station: float = clampf(
		projected_station,
		float(clipped_line["min_station_m"]),
		float(clipped_line["max_station_m"]))
	var tangent_position: Vector3 = _position_at_station(prepared_line, tangent_station)
	var tangent_xz: Vector2 = _to_xz(tangent_position)
	if tangent_xz.distance_squared_to(search_center_xz) > radius_squared:
		return {"valid": false, "reason": "projected_tangent_position_outside_search_radius"}
	var midpoint: Vector3 = (curve_position + tangent_position) * 0.5
	var vertical_separation: float = absf(curve_position.y - tangent_position.y)
	return {
		"valid": true,
		"t": parameter,
		"tangent_station_m": tangent_station,
		"unclamped_tangent_station_m": projected_station,
		"curve_position": curve_position,
		"tangent_position": tangent_position,
		"midpoint_3d": midpoint,
		"horizontal_separation_m": curve_xz.distance_to(tangent_xz),
		"vertical_separation_m": vertical_separation,
		"elevation_compatible": vertical_separation < vertical_tolerance,
		"is_grade_separated": vertical_separation >= vertical_tolerance,
		"distance_from_search_center_m": _to_xz(midpoint).distance_to(search_center_xz),
	}


static func _is_better_offset_curve_line_candidate(
		candidate: Dictionary,
		existing: Dictionary,
		tie_tolerance_m: float) -> bool:
	if existing.is_empty():
		return true
	var candidate_separation: float = float(candidate["horizontal_separation_m"])
	var existing_separation: float = float(existing["horizontal_separation_m"])
	if candidate_separation < existing_separation - tie_tolerance_m:
		return true
	if absf(candidate_separation - existing_separation) <= tie_tolerance_m:
		var candidate_center_distance: float = float(candidate["distance_from_search_center_m"])
		var existing_center_distance: float = float(existing["distance_from_search_center_m"])
		if candidate_center_distance < existing_center_distance - DEFAULT_TIE_TOLERANCE_M:
			return true
		if absf(candidate_center_distance - existing_center_distance) <= DEFAULT_TIE_TOLERANCE_M:
			return float(candidate["t"]) < float(existing["t"])
	return false


static func _minimize_bounded_offset_curve_line_parameter(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		prepared_line: Dictionary,
		clipped_line: Dictionary,
		search_center_xz: Vector2,
		radius_squared: float,
		vertical_tolerance: float,
		parameter_min: float,
		parameter_max: float,
		initial_parameter: float,
		iterations: int) -> Dictionary:
	if parameter_max <= parameter_min + INPUT_EPSILON:
		return {"valid": true, "t": parameter_min}
	const GOLDEN_RATIO: float = 0.6180339887498948
	var low: float = parameter_min
	var high: float = parameter_max
	var left_probe: float = high - (high - low) * GOLDEN_RATIO
	var right_probe: float = low + (high - low) * GOLDEN_RATIO
	var left_score: float = _offset_curve_line_parameter_score(
		curve, span_index, lateral_offset_m, prepared_line, clipped_line,
		search_center_xz, radius_squared, vertical_tolerance, left_probe)
	var right_score: float = _offset_curve_line_parameter_score(
		curve, span_index, lateral_offset_m, prepared_line, clipped_line,
		search_center_xz, radius_squared, vertical_tolerance, right_probe)
	for _iteration in range(iterations):
		if left_score <= right_score:
			high = right_probe
			right_probe = left_probe
			right_score = left_score
			left_probe = high - (high - low) * GOLDEN_RATIO
			left_score = _offset_curve_line_parameter_score(
				curve, span_index, lateral_offset_m, prepared_line, clipped_line,
				search_center_xz, radius_squared, vertical_tolerance, left_probe)
		else:
			low = left_probe
			left_probe = right_probe
			left_score = right_score
			right_probe = low + (high - low) * GOLDEN_RATIO
			right_score = _offset_curve_line_parameter_score(
				curve, span_index, lateral_offset_m, prepared_line, clipped_line,
				search_center_xz, radius_squared, vertical_tolerance, right_probe)
	var choices: Array[float] = [
		parameter_min, parameter_max, initial_parameter,
		left_probe, right_probe, (low + high) * 0.5]
	var best_t: float = initial_parameter
	var best_score: float = _offset_curve_line_parameter_score(
		curve, span_index, lateral_offset_m, prepared_line, clipped_line,
		search_center_xz, radius_squared, vertical_tolerance, best_t)
	for choice in choices:
		var score: float = _offset_curve_line_parameter_score(
			curve, span_index, lateral_offset_m, prepared_line, clipped_line,
			search_center_xz, radius_squared, vertical_tolerance, choice)
		if score < best_score:
			best_score = score
			best_t = choice
	return {"valid": best_score < INF, "t": best_t, "score": best_score}


static func _offset_curve_line_parameter_score(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		prepared_line: Dictionary,
		clipped_line: Dictionary,
		search_center_xz: Vector2,
		radius_squared: float,
		vertical_tolerance: float,
		parameter: float) -> float:
	var candidate: Dictionary = _make_offset_curve_line_candidate(
		curve, span_index, lateral_offset_m, parameter,
		prepared_line, clipped_line, search_center_xz, radius_squared, vertical_tolerance)
	if not bool(candidate.get("valid", false)):
		return INF
	var separation: float = float(candidate["horizontal_separation_m"])
	var center_distance: float = float(candidate["distance_from_search_center_m"])
	# Secondary centre term selects deterministically along a flat continuum without
	# materially changing the primary minimum-separation objective.
	return separation * separation + center_distance * center_distance * 0.000000000001


## Resolves the one-dimensional continuum of closest pairs for two geometrically
## straight, parallel offset spans whose projected longitudinal ranges overlap.
## The chosen pair is the one whose midpoint is nearest the requested search centre.
## Returns an invalid dictionary when the spans are curved, non-parallel, or have
## no longitudinal overlap, allowing the general sampled solver to handle them.
static func _try_resolve_linear_parallel_offset_continuum(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		a_min: float,
		a_max: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		b_min: float,
		b_max: float,
		search_center: Vector3,
		max_search_radius_m: float,
		vertical_tolerance: float,
		options: Dictionary) -> Dictionary:
	var straightness_tolerance: float = maxf(
		float(options.get("linear_continuum_straightness_tolerance_m", 0.0001)),
		0.000001)
	var parallel_sine_tolerance: float = clampf(
		float(options.get("linear_continuum_parallel_sine_tolerance", 0.000001)),
		0.00000001, 0.001)
	var sample_fractions: Array[float] = [0.0, 0.25, 0.5, 0.75, 1.0]
	var samples_a: Array[Dictionary] = []
	var samples_b: Array[Dictionary] = []
	for fraction_variant in sample_fractions:
		var fraction: float = float(fraction_variant)
		var t_a: float = lerpf(a_min, a_max, fraction)
		var t_b: float = lerpf(b_min, b_max, fraction)
		var eval_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, t_a, offset_a)
		var eval_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, t_b, offset_b)
		if not bool(eval_a.get("valid", false)) or not bool(eval_b.get("valid", false)):
			return {"valid": false, "reason": "invalid_linear_continuum_sample"}
		samples_a.append(eval_a)
		samples_b.append(eval_b)

	var start_a: Vector3 = samples_a[0]["position"]
	var end_a: Vector3 = samples_a[samples_a.size() - 1]["position"]
	var start_b: Vector3 = samples_b[0]["position"]
	var end_b: Vector3 = samples_b[samples_b.size() - 1]["position"]
	var start_a_xz: Vector2 = _to_xz(start_a)
	var end_a_xz: Vector2 = _to_xz(end_a)
	var start_b_xz: Vector2 = _to_xz(start_b)
	var end_b_xz: Vector2 = _to_xz(end_b)
	var direction_a_raw: Vector2 = end_a_xz - start_a_xz
	var direction_b_raw: Vector2 = end_b_xz - start_b_xz
	if direction_a_raw.length() <= INPUT_EPSILON or direction_b_raw.length() <= INPUT_EPSILON:
		return {"valid": false, "reason": "degenerate_linear_continuum_span"}
	var axis: Vector2 = direction_a_raw.normalized()
	var direction_b: Vector2 = direction_b_raw.normalized()
	if absf(axis.cross(direction_b)) > parallel_sine_tolerance:
		return {"valid": false, "reason": "spans_are_not_parallel"}

	# Verify every sample lies on its endpoint chord. This makes the analytical
	# continuum path deliberately narrow: gently curved and nearly parallel curves
	# continue through the general multi-basin solver.
	var progress_a: float = 1.0 if (end_a_xz - start_a_xz).dot(axis) >= 0.0 else -1.0
	var progress_b: float = 1.0 if (end_b_xz - start_b_xz).dot(axis) >= 0.0 else -1.0
	for sample_variant in samples_a:
		var point_a: Vector2 = _to_xz(sample_variant["position"])
		if absf(axis.cross(point_a - start_a_xz)) > straightness_tolerance:
			return {"valid": false, "reason": "curve_a_is_not_straight"}
		var tangent_a: Vector3 = sample_variant["derivative"]
		if Vector2(tangent_a.x, tangent_a.z).dot(axis) * progress_a <= INPUT_EPSILON:
			return {"valid": false, "reason": "curve_a_is_not_monotonic_along_its_line"}
	for sample_variant in samples_b:
		var point_b: Vector2 = _to_xz(sample_variant["position"])
		if absf(axis.cross(point_b - start_b_xz)) > straightness_tolerance:
			return {"valid": false, "reason": "curve_b_is_not_straight"}
		var tangent_b: Vector3 = sample_variant["derivative"]
		if Vector2(tangent_b.x, tangent_b.z).dot(axis) * progress_b <= INPUT_EPSILON:
			return {"valid": false, "reason": "curve_b_is_not_monotonic_along_its_line"}

	var station_a_start: float = start_a_xz.dot(axis)
	var station_a_end: float = end_a_xz.dot(axis)
	var station_b_start: float = start_b_xz.dot(axis)
	var station_b_end: float = end_b_xz.dot(axis)
	var overlap_min: float = maxf(
		minf(station_a_start, station_a_end), minf(station_b_start, station_b_end))
	var overlap_max: float = minf(
		maxf(station_a_start, station_a_end), maxf(station_b_start, station_b_end))
	if overlap_max <= overlap_min + straightness_tolerance:
		return {"valid": false, "reason": "parallel_spans_have_no_longitudinal_overlap"}

	# Project the junction reference onto the common longitudinal interval.
	var target_station: float = clampf(_to_xz(search_center).dot(axis), overlap_min, overlap_max)
	var t_a: float = _parameter_at_offset_projection(
		curve_a, span_a, offset_a, a_min, a_max, axis, target_station,
		station_a_start, station_a_end)
	var t_b: float = _parameter_at_offset_projection(
		curve_b, span_b, offset_b, b_min, b_max, axis, target_station,
		station_b_start, station_b_end)
	var final_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, t_a, offset_a)
	var final_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, t_b, offset_b)
	if not bool(final_a.get("valid", false)) or not bool(final_b.get("valid", false)):
		return {"valid": false, "reason": "linear_continuum_final_evaluation_failed"}
	var position_a: Vector3 = final_a["position"]
	var position_b: Vector3 = final_b["position"]
	var point_a_xz: Vector2 = _to_xz(position_a)
	var point_b_xz: Vector2 = _to_xz(position_b)
	var radius_with_tolerance: float = max_search_radius_m + maxf(
		float(options.get("search_radius_tolerance_m", DEFAULT_RESIDUAL_TOLERANCE_M)), 0.0)
	var radius_squared: float = radius_with_tolerance * radius_with_tolerance
	if point_a_xz.distance_squared_to(_to_xz(search_center)) > radius_squared \
			or point_b_xz.distance_squared_to(_to_xz(search_center)) > radius_squared:
		return {"valid": false, "reason": "centre_nearest_parallel_pair_outside_search_radius"}

	var separation: float = point_a_xz.distance_to(point_b_xz)
	# A zero-separation pair belongs to the coincident/intersection path, not the
	# separated closest-pair continuum shortcut.
	if separation <= maxf(float(options.get("coincident_tolerance_m", 0.00001)), 0.000001):
		return {"valid": false, "reason": "parallel_continuum_is_coincident"}
	var midpoint: Vector3 = (position_a + position_b) * 0.5
	var center_distance: float = _to_xz(midpoint).distance_to(_to_xz(search_center))
	var vertical_separation: float = absf(position_a.y - position_b.y)
	var local_candidate := {
		"valid": true,
		"candidate_type": "bounded_offset_curve_closest_pair_candidate",
		"is_actual_intersection": false,
		"is_coincident_interval": false,
		"local_minimum_index": 0,
		"seed_cell_count": 1,
		"t_a": t_a,
		"t_b": t_b,
		"position_a": position_a,
		"position_b": position_b,
		"midpoint_3d": midpoint,
		"horizontal_separation_m": separation,
		"vertical_separation_m": vertical_separation,
		"elevation_compatible": vertical_separation < vertical_tolerance,
		"is_grade_separated": vertical_separation >= vertical_tolerance,
		"distance_from_search_center_m": center_distance,
	}
	return {
		"valid": true,
		"has_pair": true,
		"status": "closest_pair",
		"relationship": "parallel_or_near_parallel",
		"candidate_type": "bounded_offset_curve_closest_pair",
		"is_actual_intersection": false,
		"is_coincident_interval": false,
		"span_index_a": span_a,
		"span_index_b": span_b,
		"t_a": t_a,
		"t_b": t_b,
		"lateral_offset_a_m": offset_a,
		"lateral_offset_b_m": offset_b,
		"position_a": position_a,
		"position_b": position_b,
		"midpoint_3d": midpoint,
		"horizontal_separation_m": separation,
		"vertical_separation_m": vertical_separation,
		"elevation_compatible": vertical_separation < vertical_tolerance,
		"is_grade_separated": vertical_separation >= vertical_tolerance,
		"distance_from_search_center_m": center_distance,
		"local_minima": [local_candidate],
		"local_minimum_count": 1,
		"local_minimum_seed_count": 1,
		"local_minimum_component_count": 1,
		"finite_grid_sample_count": 0,
		"sample_count_a": sample_fractions.size(),
		"sample_count_b": sample_fractions.size(),
		"search_radius_m": max_search_radius_m,
		"curve_a_t_min": a_min,
		"curve_a_t_max": a_max,
		"curve_b_t_min": b_min,
		"curve_b_t_max": b_max,
		"selection_method": "centre_projection_on_shared_parallel_station_interval",
	}


static func _parameter_at_offset_projection(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		parameter_min: float,
		parameter_max: float,
		axis: Vector2,
		target_station: float,
		station_at_min: float,
		station_at_max: float) -> float:
	var low: float = parameter_min
	var high: float = parameter_max
	var increasing: bool = station_at_max >= station_at_min
	for _iteration in range(48):
		var middle: float = (low + high) * 0.5
		var evaluated: Dictionary = OffsetGeometry.evaluate(
			curve, span_index, middle, lateral_offset_m)
		if not bool(evaluated.get("valid", false)):
			break
		var station: float = _to_xz(evaluated["position"]).dot(axis)
		if increasing:
			if station < target_station:
				low = middle
			else:
				high = middle
		else:
			if station > target_station:
				low = middle
			else:
				high = middle
	return (low + high) * 0.5


static func _collect_curve_pair_local_minimum_cells(
		distance_grid: Array,
		sample_count: int,
		grid_epsilon_m2: float) -> Array[Vector2i]:
	var seeds: Array[Vector2i] = []
	for index_a in range(sample_count + 1):
		var row: Array = distance_grid[index_a]
		for index_b in range(sample_count + 1):
			var current_distance: float = float(row[index_b])
			if not _is_finite_float(current_distance):
				continue
			var has_lower_neighbour: bool = false
			for delta_a in range(-1, 2):
				for delta_b in range(-1, 2):
					if delta_a == 0 and delta_b == 0:
						continue
					var neighbour_a: int = index_a + delta_a
					var neighbour_b: int = index_b + delta_b
					if neighbour_a < 0 or neighbour_a > sample_count \
							or neighbour_b < 0 or neighbour_b > sample_count:
						continue
					var neighbour_distance: float = float(distance_grid[neighbour_a][neighbour_b])
					if neighbour_distance < current_distance - grid_epsilon_m2:
						has_lower_neighbour = true
						break
				if has_lower_neighbour:
					break
			if not has_lower_neighbour:
				seeds.append(Vector2i(index_a, index_b))
	return seeds


static func _connected_curve_pair_minimum_components(
		seed_cells: Array[Vector2i]) -> Array:
	var seed_lookup: Dictionary = {}
	for cell in seed_cells:
		seed_lookup[cell] = true
	var visited: Dictionary = {}
	var components: Array = []
	for seed in seed_cells:
		if visited.has(seed):
			continue
		var component: Array[Vector2i] = []
		var pending: Array[Vector2i] = [seed]
		visited[seed] = true
		while not pending.is_empty():
			var current: Vector2i = pending.pop_back()
			component.append(current)
			for delta_a in range(-1, 2):
				for delta_b in range(-1, 2):
					if delta_a == 0 and delta_b == 0:
						continue
					var neighbour := Vector2i(current.x + delta_a, current.y + delta_b)
					if seed_lookup.has(neighbour) and not visited.has(neighbour):
						visited[neighbour] = true
						pending.append(neighbour)
		components.append(component)
	return components


static func _find_best_curve_pair_grid_cell(
		distance_grid: Array,
		samples_a: Array[Dictionary],
		samples_b: Array[Dictionary],
		search_center_xz: Vector2,
		tie_tolerance_m: float) -> Vector2i:
	var best_cell := Vector2i(-1, -1)
	var best_distance: float = INF
	var best_center_distance: float = INF
	for index_a in range(distance_grid.size()):
		for index_b in range(distance_grid[index_a].size()):
			var distance_squared: float = float(distance_grid[index_a][index_b])
			if not _is_finite_float(distance_squared):
				continue
			var position_a: Vector3 = samples_a[index_a]["position"]
			var position_b: Vector3 = samples_b[index_b]["position"]
			var midpoint_xz: Vector2 = (_to_xz(position_a) + _to_xz(position_b)) * 0.5
			var center_distance: float = midpoint_xz.distance_to(search_center_xz)
			var separation: float = sqrt(maxf(0.0, distance_squared))
			var best_separation: float = sqrt(maxf(0.0, best_distance))
			if separation < best_separation - tie_tolerance_m \
					or (absf(separation - best_separation) <= tie_tolerance_m \
					and center_distance < best_center_distance):
				best_cell = Vector2i(index_a, index_b)
				best_distance = distance_squared
				best_center_distance = center_distance
	return best_cell


static func _find_best_curve_pair_component_cell(
		component: Array,
		distance_grid: Array,
		samples_a: Array[Dictionary],
		samples_b: Array[Dictionary],
		search_center_xz: Vector2,
		tie_tolerance_m: float) -> Vector2i:
	var best_cell := Vector2i(-1, -1)
	var best_separation: float = INF
	var best_center_distance: float = INF
	for cell_variant in component:
		var cell: Vector2i = cell_variant
		var distance_squared: float = float(distance_grid[cell.x][cell.y])
		if not _is_finite_float(distance_squared):
			continue
		var position_a: Vector3 = samples_a[cell.x]["position"]
		var position_b: Vector3 = samples_b[cell.y]["position"]
		var midpoint_xz: Vector2 = (_to_xz(position_a) + _to_xz(position_b)) * 0.5
		var center_distance: float = midpoint_xz.distance_to(search_center_xz)
		var separation: float = sqrt(maxf(0.0, distance_squared))
		if separation < best_separation - tie_tolerance_m \
				or (absf(separation - best_separation) <= tie_tolerance_m \
				and center_distance < best_center_distance):
			best_cell = cell
			best_separation = separation
			best_center_distance = center_distance
	return best_cell


static func _refine_bounded_offset_curve_pair_minimum(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		seed_t_a: float,
		seed_t_b: float,
		t_a_min: float,
		t_a_max: float,
		t_b_min: float,
		t_b_max: float,
		search_center_xz: Vector2,
		golden_iterations: int,
		coordinate_rounds: int) -> Dictionary:
	var t_a: float = seed_t_a
	var t_b: float = seed_t_b
	for _round in range(coordinate_rounds):
		t_a = _minimize_curve_pair_parameter(
			curve_a, span_a, offset_a, curve_b, span_b, offset_b,
			true, t_b, t_a_min, t_a_max, search_center_xz, golden_iterations)
		t_b = _minimize_curve_pair_parameter(
			curve_a, span_a, offset_a, curve_b, span_b, offset_b,
			false, t_a, t_b_min, t_b_max, search_center_xz, golden_iterations)
	var evaluated_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, t_a, offset_a)
	var evaluated_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, t_b, offset_b)
	if not bool(evaluated_a.get("valid", false)) or not bool(evaluated_b.get("valid", false)):
		return {"valid": false, "reason": "refined_closest_pair_has_invalid_offset_evaluation"}
	return {
		"valid": true,
		"t_a": t_a,
		"t_b": t_b,
		"position_a": evaluated_a["position"],
		"position_b": evaluated_b["position"],
	}


static func _minimize_curve_pair_parameter(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		optimize_curve_a: bool,
		fixed_parameter: float,
		parameter_min: float,
		parameter_max: float,
		search_center_xz: Vector2,
		iterations: int) -> float:
	if parameter_max <= parameter_min + INPUT_EPSILON:
		return parameter_min
	const GOLDEN_RATIO: float = 0.6180339887498948
	var low: float = parameter_min
	var high: float = parameter_max
	var left_probe: float = high - (high - low) * GOLDEN_RATIO
	var right_probe: float = low + (high - low) * GOLDEN_RATIO
	var left_score: float = _curve_pair_parameter_score(
		curve_a, span_a, offset_a, curve_b, span_b, offset_b,
		optimize_curve_a, fixed_parameter, left_probe, search_center_xz)
	var right_score: float = _curve_pair_parameter_score(
		curve_a, span_a, offset_a, curve_b, span_b, offset_b,
		optimize_curve_a, fixed_parameter, right_probe, search_center_xz)
	for _iteration in range(iterations):
		if left_score <= right_score:
			high = right_probe
			right_probe = left_probe
			right_score = left_score
			left_probe = high - (high - low) * GOLDEN_RATIO
			left_score = _curve_pair_parameter_score(
				curve_a, span_a, offset_a, curve_b, span_b, offset_b,
				optimize_curve_a, fixed_parameter, left_probe, search_center_xz)
		else:
			low = left_probe
			left_probe = right_probe
			left_score = right_score
			right_probe = low + (high - low) * GOLDEN_RATIO
			right_score = _curve_pair_parameter_score(
				curve_a, span_a, offset_a, curve_b, span_b, offset_b,
				optimize_curve_a, fixed_parameter, right_probe, search_center_xz)
	var candidate_parameters: Array[float] = [
		parameter_min, parameter_max, left_probe, right_probe, (low + high) * 0.5]
	var best_parameter: float = candidate_parameters[0]
	var best_score: float = _curve_pair_parameter_score(
		curve_a, span_a, offset_a, curve_b, span_b, offset_b,
		optimize_curve_a, fixed_parameter, best_parameter, search_center_xz)
	for candidate_parameter in candidate_parameters:
		var score: float = _curve_pair_parameter_score(
			curve_a, span_a, offset_a, curve_b, span_b, offset_b,
			optimize_curve_a, fixed_parameter, candidate_parameter, search_center_xz)
		if score < best_score:
			best_score = score
			best_parameter = candidate_parameter
	return best_parameter


static func _curve_pair_parameter_score(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		optimize_curve_a: bool,
		fixed_parameter: float,
		variable_parameter: float,
		search_center_xz: Vector2) -> float:
	var t_a: float = variable_parameter if optimize_curve_a else fixed_parameter
	var t_b: float = fixed_parameter if optimize_curve_a else variable_parameter
	var evaluated_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, t_a, offset_a)
	var evaluated_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, t_b, offset_b)
	if not bool(evaluated_a.get("valid", false)) or not bool(evaluated_b.get("valid", false)):
		return INF
	var position_a: Vector3 = evaluated_a["position"]
	var position_b: Vector3 = evaluated_b["position"]
	var midpoint_xz: Vector2 = (_to_xz(position_a) + _to_xz(position_b)) * 0.5
	var separation_squared: float = _to_xz(position_a).distance_squared_to(_to_xz(position_b))
	# A negligible secondary term makes a flat continuum deterministic near the
	# requested centre without materially changing the primary separation objective.
	var center_distance_squared: float = midpoint_xz.distance_squared_to(search_center_xz)
	return separation_squared + center_distance_squared * 0.000000000001


static func _make_offset_curve_pair_candidate(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		t_a: float,
		t_b: float,
		search_center_xz: Vector2,
		vertical_tolerance: float,
		is_coincident_interval: bool,
		local_minimum_index: int,
		seed_cell_count: int) -> Dictionary:
	var evaluated_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, t_a, offset_a)
	var evaluated_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, t_b, offset_b)
	if not bool(evaluated_a.get("valid", false)) or not bool(evaluated_b.get("valid", false)):
		return {"valid": false, "reason": "invalid_closest_pair_offset_evaluation"}
	var position_a: Vector3 = evaluated_a["position"]
	var position_b: Vector3 = evaluated_b["position"]
	var point_a_xz: Vector2 = _to_xz(position_a)
	var point_b_xz: Vector2 = _to_xz(position_b)
	var midpoint: Vector3 = (position_a + position_b) * 0.5
	var center_distance: float = _to_xz(midpoint).distance_to(search_center_xz)
	var vertical_separation: float = absf(position_a.y - position_b.y)
	return {
		"valid": true,
		"candidate_type": "bounded_offset_curve_closest_pair_candidate",
		"is_actual_intersection": false,
		"is_coincident_interval": is_coincident_interval,
		"local_minimum_index": local_minimum_index,
		"seed_cell_count": seed_cell_count,
		"t_a": t_a,
		"t_b": t_b,
		"position_a": position_a,
		"position_b": position_b,
		"midpoint_3d": midpoint,
		"horizontal_separation_m": point_a_xz.distance_to(point_b_xz),
		"vertical_separation_m": vertical_separation,
		"elevation_compatible": vertical_separation < vertical_tolerance,
		"is_grade_separated": vertical_separation >= vertical_tolerance,
		"distance_from_search_center_m": center_distance,
	}


static func _is_better_offset_curve_pair_candidate(
		candidate: Dictionary,
		existing: Dictionary,
		tie_tolerance_m: float) -> bool:
	var candidate_separation: float = float(candidate["horizontal_separation_m"])
	var existing_separation: float = float(existing["horizontal_separation_m"])
	if candidate_separation < existing_separation - tie_tolerance_m:
		return true
	if absf(candidate_separation - existing_separation) <= tie_tolerance_m:
		return float(candidate["distance_from_search_center_m"]) \
				< float(existing["distance_from_search_center_m"])
	return false


static func _valid_curve_parameter_bounds(parameter_min: float, parameter_max: float) -> bool:
	return _is_finite_float(parameter_min) and _is_finite_float(parameter_max) \
			and parameter_min >= 0.0 and parameter_max <= 1.0 \
			and parameter_max > parameter_min


static func _sample_offset_span(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		parameter_min: float,
		parameter_max: float,
		sample_count: int) -> Array[Dictionary]:
	var samples: Array[Dictionary] = []
	for sample_index in range(sample_count + 1):
		var fraction: float = float(sample_index) / float(sample_count)
		var parameter: float = lerpf(parameter_min, parameter_max, fraction)
		var evaluated: Dictionary = OffsetGeometry.evaluate(
			curve, span_index, parameter, lateral_offset_m)
		if bool(evaluated.get("valid", false)):
			samples.append({
				"valid": true,
				"t": parameter,
				"position": evaluated["position"],
				"derivative": evaluated["derivative"],
			})
		else:
			samples.append({"valid": false, "t": parameter, "reason": evaluated.get("reason", "invalid_offset_sample")})
	return samples


static func _count_valid_samples(samples: Array[Dictionary]) -> int:
	var count: int = 0
	for sample in samples:
		if bool(sample.get("valid", false)):
			count += 1
	return count


static func _segment_bounds(point_a: Vector2, point_b: Vector2) -> Rect2:
	var minimum := Vector2(minf(point_a.x, point_b.x), minf(point_a.y, point_b.y))
	var maximum := Vector2(maxf(point_a.x, point_b.x), maxf(point_a.y, point_b.y))
	return Rect2(minimum, maximum - minimum)


static func _expanded_rects_intersect(bounds_a: Rect2, bounds_b: Rect2, expansion: float) -> bool:
	var a_min: Vector2 = bounds_a.position - Vector2.ONE * expansion
	var a_max: Vector2 = bounds_a.end + Vector2.ONE * expansion
	var b_min: Vector2 = bounds_b.position - Vector2.ONE * expansion
	var b_max: Vector2 = bounds_b.end + Vector2.ONE * expansion
	return a_min.x <= b_max.x and a_max.x >= b_min.x \
			and a_min.y <= b_max.y and a_max.y >= b_min.y


## Counts finite-chord crossing seeds whose initial parameters support the same
## refined curve/curve root. Chord intersections approximate the true Bezier root,
## so their initial parameters can differ by a fraction of a sample cell.
static func _count_nearby_curve_curve_crossing_seeds(
		candidate_pairs: Array[Dictionary],
		t_a: float,
		t_b: float,
		parameter_step_a: float,
		parameter_step_b: float,
		parameter_tolerance: float) -> int:
	var tolerance_a: float = maxf(parameter_step_a * 0.5, parameter_tolerance * 2.0)
	var tolerance_b: float = maxf(parameter_step_b * 0.5, parameter_tolerance * 2.0)
	var count: int = 0
	for candidate_pair in candidate_pairs:
		if not bool(candidate_pair.get("chord_crosses", false)):
			continue
		if absf(t_a - float(candidate_pair.get("initial_t_a", INF))) <= tolerance_a \
				and absf(t_b - float(candidate_pair.get("initial_t_b", INF))) <= tolerance_b:
			count += 1
	return count


## Returns finite chord intersection fractions when the two XZ chords cross,
## including endpoint contact. Parallel/collinear chords are handled by closest-pair
## and coincident-interval logic instead. Fractions are used to seed shallow crossings
## more accurately than the ill-conditioned closest-pair fallback.
static func _finite_segment_intersection_fractions_xz(
		point_a0: Vector2,
		point_a1: Vector2,
		point_b0: Vector2,
		point_b1: Vector2) -> Dictionary:
	var direction_a: Vector2 = point_a1 - point_a0
	var direction_b: Vector2 = point_b1 - point_b0
	var denominator: float = direction_a.cross(direction_b)
	var scale: float = direction_a.length() * direction_b.length()
	if scale <= INPUT_EPSILON or absf(denominator) <= scale * 0.00000001:
		return {"valid": false, "reason": "parallel_or_degenerate_chords"}
	var relative: Vector2 = point_b0 - point_a0
	var fraction_a: float = relative.cross(direction_b) / denominator
	var fraction_b: float = relative.cross(direction_a) / denominator
	const FRACTION_TOLERANCE: float = 0.000001
	if fraction_a < -FRACTION_TOLERANCE or fraction_a > 1.0 + FRACTION_TOLERANCE \
			or fraction_b < -FRACTION_TOLERANCE or fraction_b > 1.0 + FRACTION_TOLERANCE:
		return {"valid": false, "reason": "intersection_outside_finite_chords"}
	return {
		"valid": true,
		"fraction_a": clampf(fraction_a, 0.0, 1.0),
		"fraction_b": clampf(fraction_b, 0.0, 1.0),
		"point_xz": point_a0 + direction_a * clampf(fraction_a, 0.0, 1.0),
	}


static func _closest_segment_pair_xz(
		point_a0: Vector2,
		point_a1: Vector2,
		point_b0: Vector2,
		point_b1: Vector2) -> Dictionary:
	# Standard finite-segment closest-pair solution. It handles crossing, parallel,
	# collinear, endpoint-clamped, and degenerate chords without relying on a line
	# intersection formula whose parameters can be wrong after segment clamping.
	var direction_a: Vector2 = point_a1 - point_a0
	var direction_b: Vector2 = point_b1 - point_b0
	var relative: Vector2 = point_a0 - point_b0
	var length_a_sq: float = direction_a.length_squared()
	var length_b_sq: float = direction_b.length_squared()
	var dot_ab: float = direction_a.dot(direction_b)
	var dot_a_relative: float = direction_a.dot(relative)
	var dot_b_relative: float = direction_b.dot(relative)
	var fraction_a: float = 0.0
	var fraction_b: float = 0.0
	if length_a_sq <= INPUT_EPSILON and length_b_sq <= INPUT_EPSILON:
		fraction_a = 0.0
		fraction_b = 0.0
	elif length_a_sq <= INPUT_EPSILON:
		fraction_a = 0.0
		fraction_b = clampf(dot_b_relative / length_b_sq, 0.0, 1.0)
	elif length_b_sq <= INPUT_EPSILON:
		fraction_b = 0.0
		fraction_a = clampf(-dot_a_relative / length_a_sq, 0.0, 1.0)
	else:
		var denominator: float = length_a_sq * length_b_sq - dot_ab * dot_ab
		if absf(denominator) > INPUT_EPSILON:
			fraction_a = clampf(
				(dot_ab * dot_b_relative - dot_a_relative * length_b_sq) / denominator,
				0.0, 1.0)
		else:
			fraction_a = 0.0
		fraction_b = (dot_ab * fraction_a + dot_b_relative) / length_b_sq
		if fraction_b < 0.0:
			fraction_b = 0.0
			fraction_a = clampf(-dot_a_relative / length_a_sq, 0.0, 1.0)
		elif fraction_b > 1.0:
			fraction_b = 1.0
			fraction_a = clampf((dot_ab - dot_a_relative) / length_a_sq, 0.0, 1.0)
	var closest_a: Vector2 = point_a0 + direction_a * fraction_a
	var closest_b: Vector2 = point_b0 + direction_b * fraction_b
	return {
		"fraction_a": fraction_a,
		"fraction_b": fraction_b,
		"point_a": closest_a,
		"point_b": closest_b,
		"separation_m": closest_a.distance_to(closest_b),
	}


static func _detect_coincident_offset_interval(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		t_min_a: float,
		t_max_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		t_min_b: float,
		t_max_b: float,
		search_center: Vector3,
		position_tolerance: float,
		tangent_dot_tolerance: float) -> Dictionary:
	var forward: Dictionary = _find_coincident_run(
		curve_a, span_a, offset_a, t_min_a, t_max_a,
		curve_b, span_b, offset_b, t_min_b, t_max_b,
		search_center, position_tolerance, tangent_dot_tolerance)
	if bool(forward.get("is_coincident_interval", false)):
		return forward
	var reverse: Dictionary = _find_coincident_run(
		curve_b, span_b, offset_b, t_min_b, t_max_b,
		curve_a, span_a, offset_a, t_min_a, t_max_a,
		search_center, position_tolerance, tangent_dot_tolerance)
	if bool(reverse.get("is_coincident_interval", false)):
		reverse["is_reversed_source_order"] = true
		return reverse
	return {"is_coincident_interval": false}


static func _find_coincident_run(
		source_curve: Curve3D,
		source_span: int,
		source_offset: float,
		source_t_min: float,
		source_t_max: float,
		target_curve: Curve3D,
		target_span: int,
		target_offset: float,
		target_t_min: float,
		target_t_max: float,
		search_center: Vector3,
		position_tolerance: float,
		tangent_dot_tolerance: float) -> Dictionary:
	const COINCIDENT_SAMPLE_COUNT: int = 24
	var run_start: int = -1
	var run_end: int = -1
	var best_start: int = -1
	var best_end: int = -1
	var best_run_minimum_separation: float = INF
	var best_run_nearest_center_distance: float = INF
	var best_run_minimum_vertical_separation: float = INF
	var best_run_maximum_vertical_separation: float = -INF
	var minimum_separation: float = INF
	var run_nearest_center_distance: float = INF
	var run_minimum_vertical_separation: float = INF
	var run_maximum_vertical_separation: float = -INF
	for sample_index in range(COINCIDENT_SAMPLE_COUNT + 1):
		var source_t: float = lerpf(
			source_t_min, source_t_max,
			float(sample_index) / float(COINCIDENT_SAMPLE_COUNT))
		var source_result: Dictionary = OffsetGeometry.evaluate(
			source_curve, source_span, source_t, source_offset)
		var matches: bool = false
		var separation: float = INF
		var center_distance: float = INF
		var vertical_separation: float = INF
		if bool(source_result.get("valid", false)):
			var source_position: Vector3 = source_result["position"]
			var closest_target: Dictionary = _closest_parameter_to_offset_point(
				target_curve, target_span, target_offset,
				_to_xz(source_position), target_t_min, target_t_max, 32, 24)
			if bool(closest_target.get("valid", false)):
				separation = float(closest_target["separation_m"])
				var target_result: Dictionary = OffsetGeometry.evaluate(
					target_curve, target_span, float(closest_target["t"]), target_offset)
				if bool(target_result.get("valid", false)):
					var target_position: Vector3 = target_result["position"]
					vertical_separation = absf(source_position.y - target_position.y)
					var source_tangent := Vector2(source_result["derivative"].x, source_result["derivative"].z)
					var target_tangent := Vector2(target_result["derivative"].x, target_result["derivative"].z)
					if source_tangent.length_squared() > INPUT_EPSILON \
							and target_tangent.length_squared() > INPUT_EPSILON:
						var alignment: float = absf(source_tangent.normalized().dot(target_tangent.normalized()))
						matches = separation <= position_tolerance and alignment >= tangent_dot_tolerance
			if matches:
				center_distance = _to_xz(source_position).distance_to(_to_xz(search_center))
		if matches:
			if run_start < 0:
				run_start = sample_index
				run_minimum_vertical_separation = INF
				run_maximum_vertical_separation = -INF
				run_nearest_center_distance = INF
				minimum_separation = INF
			run_end = sample_index
			minimum_separation = minf(minimum_separation, separation)
			run_nearest_center_distance = minf(run_nearest_center_distance, center_distance)
			run_minimum_vertical_separation = minf(run_minimum_vertical_separation, vertical_separation)
			run_maximum_vertical_separation = maxf(run_maximum_vertical_separation, vertical_separation)
		else:
			if run_start >= 0 and run_end - run_start + 1 > best_end - best_start + 1:
				best_start = run_start
				best_end = run_end
				best_run_minimum_separation = minimum_separation
				best_run_nearest_center_distance = run_nearest_center_distance
				best_run_minimum_vertical_separation = run_minimum_vertical_separation
				best_run_maximum_vertical_separation = run_maximum_vertical_separation
			run_start = -1
			run_end = -1
			minimum_separation = INF
			run_nearest_center_distance = INF
			run_minimum_vertical_separation = INF
			run_maximum_vertical_separation = -INF
	if run_start >= 0 and run_end - run_start + 1 > best_end - best_start + 1:
		best_start = run_start
		best_end = run_end
		best_run_minimum_separation = minimum_separation
		best_run_nearest_center_distance = run_nearest_center_distance
		best_run_minimum_vertical_separation = run_minimum_vertical_separation
		best_run_maximum_vertical_separation = run_maximum_vertical_separation
	if best_start >= 0 and best_end - best_start >= 2:
		return {
			"is_coincident_interval": true,
			"source_t_min": lerpf(source_t_min, source_t_max, float(best_start) / COINCIDENT_SAMPLE_COUNT),
			"source_t_max": lerpf(source_t_min, source_t_max, float(best_end) / COINCIDENT_SAMPLE_COUNT),
			"minimum_separation_m": best_run_minimum_separation,
			"nearest_search_center_distance_m": best_run_nearest_center_distance,
			"minimum_vertical_separation_m": best_run_minimum_vertical_separation,
			"maximum_vertical_separation_m": best_run_maximum_vertical_separation,
			"sample_run_count": best_end - best_start + 1,
		}
	return {"is_coincident_interval": false}


static func _closest_parameter_to_offset_point(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		target_xz: Vector2,
		parameter_min: float,
		parameter_max: float,
		coarse_sample_count: int = 32,
		golden_iterations: int = 32) -> Dictionary:
	var best_t: float = parameter_min
	var best_distance_sq: float = INF
	for sample_index in range(coarse_sample_count + 1):
		var candidate_t: float = lerpf(
			parameter_min, parameter_max,
			float(sample_index) / float(coarse_sample_count))
		var evaluated: Dictionary = OffsetGeometry.evaluate(
			curve, span_index, candidate_t, lateral_offset_m)
		if not bool(evaluated.get("valid", false)):
			continue
		var distance_sq: float = _to_xz(evaluated["position"]).distance_squared_to(target_xz)
		if distance_sq < best_distance_sq:
			best_distance_sq = distance_sq
			best_t = candidate_t
	if best_distance_sq == INF:
		return {"valid": false, "reason": "target_offset_curve_has_no_valid_samples"}
	var sample_step: float = (parameter_max - parameter_min) / float(coarse_sample_count)
	var low: float = maxf(parameter_min, best_t - sample_step)
	var high: float = minf(parameter_max, best_t + sample_step)
	const GOLDEN_RATIO: float = 0.6180339887498948
	var left_probe: float = high - (high - low) * GOLDEN_RATIO
	var right_probe: float = low + (high - low) * GOLDEN_RATIO
	var left_value: float = _offset_point_distance_squared(
		curve, span_index, lateral_offset_m, left_probe, target_xz)
	var right_value: float = _offset_point_distance_squared(
		curve, span_index, lateral_offset_m, right_probe, target_xz)
	for _iteration in range(golden_iterations):
		if left_value <= right_value:
			high = right_probe
			right_probe = left_probe
			right_value = left_value
			left_probe = high - (high - low) * GOLDEN_RATIO
			left_value = _offset_point_distance_squared(
				curve, span_index, lateral_offset_m, left_probe, target_xz)
		else:
			low = left_probe
			left_probe = right_probe
			left_value = right_value
			right_probe = low + (high - low) * GOLDEN_RATIO
			right_value = _offset_point_distance_squared(
				curve, span_index, lateral_offset_m, right_probe, target_xz)
	var refined_t: float = (low + high) * 0.5
	var refined_distance_sq: float = _offset_point_distance_squared(
		curve, span_index, lateral_offset_m, refined_t, target_xz)
	if best_distance_sq < refined_distance_sq:
		refined_t = best_t
		refined_distance_sq = best_distance_sq
	return {
		"valid": true,
		"t": refined_t,
		"separation_m": sqrt(maxf(0.0, refined_distance_sq)),
	}


static func _offset_point_distance_squared(
		curve: Curve3D,
		span_index: int,
		lateral_offset_m: float,
		parameter: float,
		target_xz: Vector2) -> float:
	var evaluated: Dictionary = OffsetGeometry.evaluate(
		curve, span_index, parameter, lateral_offset_m)
	if not bool(evaluated.get("valid", false)):
		return INF
	return _to_xz(evaluated["position"]).distance_squared_to(target_xz)


static func _refine_offset_curve_pair(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		initial_t_a: float,
		initial_t_b: float,
		t_a_min: float,
		t_a_max: float,
		t_b_min: float,
		t_b_max: float,
		global_t_a_min: float,
		global_t_a_max: float,
		global_t_b_min: float,
		global_t_b_max: float,
		prefer_transverse_refinement: bool,
		root_tolerance: float,
		parameter_tolerance: float) -> Dictionary:
	var t_a: float = clampf(initial_t_a, t_a_min, t_a_max)
	var t_b: float = clampf(initial_t_b, t_b_min, t_b_max)
	for _iteration in range(24):
		var evaluated_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, t_a, offset_a)
		var evaluated_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, t_b, offset_b)
		if not bool(evaluated_a.get("valid", false)) or not bool(evaluated_b.get("valid", false)):
			break
		var position_a: Vector3 = evaluated_a["position"]
		var position_b: Vector3 = evaluated_b["position"]
		var delta_position: Vector2 = _to_xz(position_b) - _to_xz(position_a)
		var residual: float = delta_position.length()
		var derivative_a := Vector2(evaluated_a["derivative"].x, evaluated_a["derivative"].z)
		var derivative_b := Vector2(evaluated_b["derivative"].x, evaluated_b["derivative"].z)
		var derivative_product: float = derivative_a.length() * derivative_b.length()
		var determinant: float = derivative_a.cross(derivative_b)
		var tangent_sine: float = absf(determinant) / derivative_product if derivative_product > INPUT_EPSILON else 0.0
		if residual <= root_tolerance and not prefer_transverse_refinement:
			# A non-crossing seed may be a tangent contact. Accept a clearly transverse
			# result directly; otherwise refine it as a bounded closest-pair minimum.
			if tangent_sine > DEFAULT_CURVE_CURVE_TANGENT_PARALLEL_SINE:
				return _curve_pair_refinement_result(t_a, t_b, position_a, position_b, residual)
			break
		if absf(determinant) <= 0.00000001:
			if prefer_transverse_refinement and residual <= root_tolerance:
				return _curve_pair_refinement_result(t_a, t_b, position_a, position_b, residual)
			break
		var delta_t_a: float = delta_position.cross(derivative_b) / determinant
		var delta_t_b: float = delta_position.cross(derivative_a) / determinant
		var accepted: bool = false
		var damping: float = 1.0
		for _line_search in range(8):
			var trial_t_a: float = clampf(t_a + delta_t_a * damping, t_a_min, t_a_max)
			var trial_t_b: float = clampf(t_b + delta_t_b * damping, t_b_min, t_b_max)
			var trial_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, trial_t_a, offset_a)
			var trial_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, trial_t_b, offset_b)
			if bool(trial_a.get("valid", false)) and bool(trial_b.get("valid", false)):
				var trial_residual: float = _to_xz(trial_a["position"]).distance_to(_to_xz(trial_b["position"]))
				if trial_residual < residual:
					t_a = trial_t_a
					t_b = trial_t_b
					accepted = true
					break
			damping *= 0.5
		if not accepted:
			if prefer_transverse_refinement and residual <= root_tolerance:
				return _curve_pair_refinement_result(t_a, t_b, position_a, position_b, residual)
			break
		if absf(delta_t_a * damping) <= parameter_tolerance \
				and absf(delta_t_b * damping) <= parameter_tolerance:
			break

	# For tangencies and nearly parallel contacts, minimize the distance between the
	# actual offset functions as a nested bounded 1D problem. Alternating projections
	# alone can stall along the shared tangent direction (e.g. a parabola touching a
	# straight line), producing many nearby sub-tolerance pseudo-roots.
	var closest: Dictionary = _minimize_bounded_offset_curve_pair(
		curve_a, span_a, offset_a, curve_b, span_b, offset_b,
		t_a_min, t_a_max, t_b_min, t_b_max)
	if not bool(closest.get("valid", false)):
		return closest
	var final_t_a: float = float(closest["t_a"])
	var final_t_b: float = float(closest["t_b"])
	var final_position_a: Vector3 = closest["position_a"]
	var final_position_b: Vector3 = closest["position_b"]
	var final_residual: float = float(closest["horizontal_residual_m"])
	var local_boundary_tolerance: float = maxf(parameter_tolerance * 4.0, 0.000001)
	var hit_interior_local_boundary: bool = (
		(absf(final_t_a - t_a_min) <= local_boundary_tolerance and t_a_min > global_t_a_min + local_boundary_tolerance)
		or (absf(final_t_a - t_a_max) <= local_boundary_tolerance and t_a_max < global_t_a_max - local_boundary_tolerance)
		or (absf(final_t_b - t_b_min) <= local_boundary_tolerance and t_b_min > global_t_b_min + local_boundary_tolerance)
		or (absf(final_t_b - t_b_max) <= local_boundary_tolerance and t_b_max < global_t_b_max - local_boundary_tolerance)
	)
	if hit_interior_local_boundary:
		return {
			"valid": false,
			"reason": "closest_pair_stopped_at_candidate_window_boundary",
			"horizontal_residual_m": final_residual,
		}
	var final_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, final_t_a, offset_a)
	var final_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, final_t_b, offset_b)
	if bool(final_a.get("valid", false)) and bool(final_b.get("valid", false)):
		var final_derivative_a := Vector2(final_a["derivative"].x, final_a["derivative"].z)
		var final_derivative_b := Vector2(final_b["derivative"].x, final_b["derivative"].z)
		var final_product: float = final_derivative_a.length() * final_derivative_b.length()
		var final_sine: float = absf(final_derivative_a.cross(final_derivative_b)) / final_product \
				if final_product > INPUT_EPSILON else 0.0
		var required_tolerance: float = root_tolerance
		if final_sine <= DEFAULT_CURVE_CURVE_TANGENT_PARALLEL_SINE:
			required_tolerance = minf(
				root_tolerance, DEFAULT_CURVE_CURVE_TANGENT_CONTACT_TOLERANCE_M)
		if final_residual <= required_tolerance:
			return _curve_pair_refinement_result(
				final_t_a, final_t_b, final_position_a, final_position_b, final_residual)
	return {
		"valid": false,
		"reason": "closest_pair_residual_exceeded_root_tolerance",
		"horizontal_residual_m": final_residual,
	}


static func _minimize_bounded_offset_curve_pair(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		t_a_min: float,
		t_a_max: float,
		t_b_min: float,
		t_b_max: float) -> Dictionary:
	const OUTER_COARSE_COUNT: int = 24
	var best_t_a: float = t_a_min
	var best_t_b: float = t_b_min
	var best_residual: float = INF
	for sample_index in range(OUTER_COARSE_COUNT + 1):
		var candidate_t_a: float = lerpf(
			t_a_min, t_a_max, float(sample_index) / float(OUTER_COARSE_COUNT))
		var candidate_a: Dictionary = OffsetGeometry.evaluate(
			curve_a, span_a, candidate_t_a, offset_a)
		if not bool(candidate_a.get("valid", false)):
			continue
		var closest_b: Dictionary = _closest_parameter_to_offset_point(
			curve_b, span_b, offset_b, _to_xz(candidate_a["position"]),
			t_b_min, t_b_max, 16, 24)
		if not bool(closest_b.get("valid", false)):
			continue
		var residual: float = float(closest_b["separation_m"])
		if residual < best_residual:
			best_residual = residual
			best_t_a = candidate_t_a
			best_t_b = float(closest_b["t"])
	if best_residual == INF:
		return {"valid": false, "reason": "no_valid_bounded_curve_pair_samples"}

	var outer_step: float = (t_a_max - t_a_min) / float(OUTER_COARSE_COUNT)
	var low: float = maxf(t_a_min, best_t_a - outer_step)
	var high: float = minf(t_a_max, best_t_a + outer_step)
	const GOLDEN_RATIO: float = 0.6180339887498948
	var left_probe: float = high - (high - low) * GOLDEN_RATIO
	var right_probe: float = low + (high - low) * GOLDEN_RATIO
	var left_result: Dictionary = _closest_pair_for_fixed_a_parameter(
		curve_a, span_a, offset_a, curve_b, span_b, offset_b,
		left_probe, t_b_min, t_b_max)
	var right_result: Dictionary = _closest_pair_for_fixed_a_parameter(
		curve_a, span_a, offset_a, curve_b, span_b, offset_b,
		right_probe, t_b_min, t_b_max)
	if not bool(left_result.get("valid", false)) or not bool(right_result.get("valid", false)):
		return {"valid": false, "reason": "invalid_bounded_curve_pair_minimization_sample"}
	for _iteration in range(48):
		if float(left_result["horizontal_residual_m"]) <= float(right_result["horizontal_residual_m"]):
			high = right_probe
			right_probe = left_probe
			right_result = left_result
			left_probe = high - (high - low) * GOLDEN_RATIO
			left_result = _closest_pair_for_fixed_a_parameter(
				curve_a, span_a, offset_a, curve_b, span_b, offset_b,
				left_probe, t_b_min, t_b_max)
		else:
			low = left_probe
			left_probe = right_probe
			left_result = right_result
			right_probe = low + (high - low) * GOLDEN_RATIO
			right_result = _closest_pair_for_fixed_a_parameter(
				curve_a, span_a, offset_a, curve_b, span_b, offset_b,
				right_probe, t_b_min, t_b_max)
		if not bool(left_result.get("valid", false)) or not bool(right_result.get("valid", false)):
			return {"valid": false, "reason": "invalid_bounded_curve_pair_minimization_sample"}

	var final_t_a: float = (low + high) * 0.5
	var final_result: Dictionary = _closest_pair_for_fixed_a_parameter(
		curve_a, span_a, offset_a, curve_b, span_b, offset_b,
		final_t_a, t_b_min, t_b_max)
	if not bool(final_result.get("valid", false)):
		return final_result
	if float(best_residual) < float(final_result["horizontal_residual_m"]):
		var best_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, best_t_a, offset_a)
		var best_b: Dictionary = OffsetGeometry.evaluate(curve_b, span_b, best_t_b, offset_b)
		if bool(best_a.get("valid", false)) and bool(best_b.get("valid", false)):
			return {
				"valid": true,
				"t_a": best_t_a,
				"t_b": best_t_b,
				"position_a": best_a["position"],
				"position_b": best_b["position"],
				"horizontal_residual_m": best_residual,
			}
	return final_result


static func _closest_pair_for_fixed_a_parameter(
		curve_a: Curve3D,
		span_a: int,
		offset_a: float,
		curve_b: Curve3D,
		span_b: int,
		offset_b: float,
		t_a: float,
		t_b_min: float,
		t_b_max: float) -> Dictionary:
	var evaluated_a: Dictionary = OffsetGeometry.evaluate(curve_a, span_a, t_a, offset_a)
	if not bool(evaluated_a.get("valid", false)):
		return {"valid": false, "reason": "invalid_curve_a_minimization_sample"}
	var closest_b: Dictionary = _closest_parameter_to_offset_point(
		curve_b, span_b, offset_b, _to_xz(evaluated_a["position"]),
		t_b_min, t_b_max, 24, 32)
	if not bool(closest_b.get("valid", false)):
		return closest_b
	var evaluated_b: Dictionary = OffsetGeometry.evaluate(
		curve_b, span_b, float(closest_b["t"]), offset_b)
	if not bool(evaluated_b.get("valid", false)):
		return {"valid": false, "reason": "invalid_curve_b_minimization_sample"}
	var position_a: Vector3 = evaluated_a["position"]
	var position_b: Vector3 = evaluated_b["position"]
	return {
		"valid": true,
		"t_a": t_a,
		"t_b": float(closest_b["t"]),
		"position_a": position_a,
		"position_b": position_b,
		"horizontal_residual_m": _to_xz(position_a).distance_to(_to_xz(position_b)),
	}


static func _curve_pair_refinement_result(
		t_a: float,
		t_b: float,
		position_a: Vector3,
		position_b: Vector3,
		residual: float) -> Dictionary:
	return {
		"valid": true,
		"t_a": t_a,
		"t_b": t_b,
		"position_a": position_a,
		"position_b": position_b,
		"horizontal_residual_m": residual,
	}


static func _append_unique_curve_curve_intersection(
		intersections: Array[Dictionary],
		candidate: Dictionary,
		position_tolerance: float,
		parameter_tolerance: float,
		tangent_parameter_tolerance_a: float,
		tangent_parameter_tolerance_b: float) -> bool:
	for existing_index in range(intersections.size()):
		var existing: Dictionary = intersections[existing_index]
		var both_from_non_crossing_chords: bool = \
				not bool(existing.get("chord_crossing_seed", false)) \
				and not bool(candidate.get("chord_crossing_seed", false))
		if both_from_non_crossing_chords:
			# A flat even-multiplicity contact may be seeded by several adjacent
			# non-crossing chord pairs. Due to float32 Curve3D storage, their refined
			# tangent-sine values can straddle the strict classification threshold.
			# Use the preserved chord evidence for deduplication, not the derived
			# tangent classification. Crossing-chord seeds remain protected so two
			# genuinely close transverse roots cannot be merged here.
			var tangent_parameters_match: bool = \
					absf(float(existing["t_a"]) - float(candidate["t_a"])) <= tangent_parameter_tolerance_a \
					and absf(float(existing["t_b"]) - float(candidate["t_b"])) <= tangent_parameter_tolerance_b
			if tangent_parameters_match:
				var existing_is_tangent: bool = bool(existing.get("is_tangent_contact", false))
				var candidate_is_tangent: bool = bool(candidate.get("is_tangent_contact", false))
				var prefer_candidate: bool = candidate_is_tangent and not existing_is_tangent
				if not prefer_candidate and candidate_is_tangent == existing_is_tangent:
					prefer_candidate = float(candidate["horizontal_residual_m"]) < float(existing["horizontal_residual_m"])
				if prefer_candidate:
					intersections[existing_index] = candidate
				return true
		var existing_point: Vector2 = existing["point_xz"]
		var candidate_point: Vector2 = candidate["point_xz"]
		if existing_point.distance_to(candidate_point) <= position_tolerance \
				and absf(float(existing["t_a"]) - float(candidate["t_a"])) <= parameter_tolerance \
				and absf(float(existing["t_b"]) - float(candidate["t_b"])) <= parameter_tolerance:
			# A single geometric root can be reached by both a non-crossing chord
			# pair and a crossing chord pair. The non-crossing candidate may be
			# appended first; when the crossing-seeded refinement reaches the same
			# root, promote the stored result so its provenance records that stronger
			# evidence. Do not append another result, and do not downgrade crossing
			# provenance when a later non-crossing seed reaches the same root.
			var existing_has_crossing_seed: bool = bool(existing.get("chord_crossing_seed", false))
			var candidate_has_crossing_seed: bool = bool(candidate.get("chord_crossing_seed", false))
			var candidate_has_better_residual: bool = float(candidate["horizontal_residual_m"]) \
					< float(existing["horizontal_residual_m"])
			if candidate_has_crossing_seed and not existing_has_crossing_seed:
				var promoted_candidate: Dictionary = candidate.duplicate(true)
				promoted_candidate["chord_crossing_seed"] = true
				promoted_candidate["is_tangent_contact"] = false
				intersections[existing_index] = promoted_candidate
			elif candidate_has_better_residual and candidate_has_crossing_seed == existing_has_crossing_seed:
				intersections[existing_index] = candidate.duplicate(true)
			return false
	intersections.append(candidate)
	return false


static func _sort_curve_curve_intersections(intersections: Array[Dictionary]) -> void:
	for index in range(1, intersections.size()):
		var current: Dictionary = intersections[index]
		var cursor: int = index - 1
		while cursor >= 0 and float(intersections[cursor]["t_a"]) > float(current["t_a"]):
			intersections[cursor + 1] = intersections[cursor]
			cursor -= 1
		intersections[cursor + 1] = current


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
