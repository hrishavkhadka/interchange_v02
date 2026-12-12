class_name BoundedGeometryIntersections
extends RefCounted

## Bounded XZ intersection and closest-pair operations for finite line/tangent paths.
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
