class_name CurveMath
extends RefCounted

## Exact geometric operations for Curve3D resources.
## Distances accepted by this class are true 3D arc lengths, not baked-polyline offsets.
## Curve3D baking remains a rendering/sampling approximation and is intentionally
## kept separate from the calculation geometry used for subdivision.

const ARC_LENGTH_TOLERANCE: float = 0.00001
const ARC_LENGTH_MAX_DEPTH: int = 16
const INVERSE_MAX_ITERATIONS: int = 30
const DISTANCE_EPSILON: float = 0.0000001
const POSITION_EPSILON: float = 0.0001


## Returns the numerically integrated 3D arc length of every cubic span in `curve`.
static func get_arc_length(curve: Curve3D) -> float:
	if curve == null or curve.point_count < 2:
		return 0.0

	var total_length: float = 0.0
	for span_index in range(curve.point_count - 1):
		total_length += _span_arc_length(curve, span_index, 0.0, 1.0)
	return total_length


## Maps a true 3D arc-length distance to a cubic span and its local Bezier parameter.
## The returned dictionary contains `valid`, `segment_index`, `t`, `distance`, and `total_length`.
static func distance_to_parameter(curve: Curve3D, distance: float) -> Dictionary:
	if curve == null or curve.point_count < 2:
		return {"valid": false, "reason": "curve_has_fewer_than_two_points"}

	var span_lengths: Array[float] = _get_span_lengths(curve)
	var total_length: float = _sum_lengths(span_lengths)
	if total_length <= DISTANCE_EPSILON:
		return {"valid": false, "reason": "curve_has_no_length"}

	var safe_distance: float = clampf(distance, 0.0, total_length)
	if safe_distance <= DISTANCE_EPSILON:
		for span_index in range(span_lengths.size()):
			if span_lengths[span_index] > DISTANCE_EPSILON:
				return {
					"valid": true,
					"segment_index": span_index,
					"t": 0.0,
					"distance": 0.0,
					"total_length": total_length,
				}

	if total_length - safe_distance <= DISTANCE_EPSILON:
		for span_index in range(span_lengths.size() - 1, -1, -1):
			if span_lengths[span_index] > DISTANCE_EPSILON:
				return {
					"valid": true,
					"segment_index": span_index,
					"t": 1.0,
					"distance": total_length,
					"total_length": total_length,
				}

	var distance_at_span_start: float = 0.0
	for span_index in range(span_lengths.size()):
		var span_length: float = span_lengths[span_index]
		var distance_at_span_end: float = distance_at_span_start + span_length
		var is_last_span: bool = span_index == span_lengths.size() - 1
		# At a shared waypoint, choose the next non-degenerate span at t = 0.
		# This gives a deterministic forward-facing sample at a parameter boundary.
		if span_length > DISTANCE_EPSILON \
				and (safe_distance < distance_at_span_end - DISTANCE_EPSILON or is_last_span):
			var local_distance: float = clampf(
				safe_distance - distance_at_span_start, 0.0, span_length)
			var parameter: float = _parameter_at_span_distance(
				curve, span_index, local_distance, span_length)
			return {
				"valid": true,
				"segment_index": span_index,
				"t": parameter,
				"distance": safe_distance,
				"total_length": total_length,
			}
		distance_at_span_start = distance_at_span_end

	return {
		"valid": true,
		"segment_index": span_lengths.size() - 1,
		"t": 1.0,
		"distance": total_length,
		"total_length": total_length,
	}


## Maps a span parameter back to true 3D arc length from the start of the whole curve.
## Returns -1.0 for an invalid span.
static func parameter_to_distance(curve: Curve3D, segment_index: int, t: float) -> float:
	if curve == null or curve.point_count < 2:
		return -1.0
	if segment_index < 0 or segment_index >= curve.point_count - 1:
		return -1.0

	var distance: float = 0.0
	for span_index in range(segment_index):
		distance += _span_arc_length(curve, span_index, 0.0, 1.0)
	distance += _span_arc_length(curve, segment_index, 0.0, clampf(t, 0.0, 1.0))
	return distance


## Evaluates the original Curve3D at a true arc-length distance.
## The result includes the exact cubic position and derivative at the mapped parameter.
static func sample_at_distance(curve: Curve3D, distance: float) -> Dictionary:
	var mapping: Dictionary = distance_to_parameter(curve, distance)
	if not bool(mapping.get("valid", false)):
		return mapping

	var span_index: int = int(mapping["segment_index"])
	var parameter: float = float(mapping["t"])
	var control_points: Array[Vector3] = _get_span_control_points(curve, span_index)
	var position: Vector3 = _cubic_point(control_points, parameter)
	var derivative: Vector3 = _cubic_derivative(control_points, parameter)
	return {
		"valid": true,
		"position": position,
		"derivative": derivative,
		"tangent": derivative.normalized() if derivative.length_squared() > 0.0000000001 else Vector3.ZERO,
		"segment_index": span_index,
		"t": parameter,
		"distance": float(mapping["distance"]),
	}


## Returns an exact De Casteljau sub-curve between two true 3D arc-length distances.
## Every source span intersected by the requested range remains a separate cubic span.
## This preserves the source geometry rather than fitting a new endpoint-to-endpoint cubic.
static func slice(curve: Curve3D, start_dist: float, end_dist: float) -> Curve3D:
	var result := Curve3D.new()
	if curve == null or curve.point_count < 2:
		return result

	result.bake_interval = curve.bake_interval
	result.up_vector_enabled = curve.up_vector_enabled

	var span_lengths: Array[float] = _get_span_lengths(curve)
	var total_length: float = _sum_lengths(span_lengths)
	if total_length <= DISTANCE_EPSILON:
		return result

	var safe_start: float = clampf(start_dist, 0.0, total_length)
	var safe_end: float = clampf(end_dist, 0.0, total_length)
	if safe_end - safe_start <= DISTANCE_EPSILON:
		return result

	var distance_at_span_start: float = 0.0
	for span_index in range(span_lengths.size()):
		var span_length: float = span_lengths[span_index]
		var distance_at_span_end: float = distance_at_span_start + span_length
		if span_length <= DISTANCE_EPSILON:
			distance_at_span_start = distance_at_span_end
			continue

		var overlap_start: float = maxf(safe_start, distance_at_span_start)
		var overlap_end: float = minf(safe_end, distance_at_span_end)
		if overlap_end - overlap_start <= DISTANCE_EPSILON:
			distance_at_span_start = distance_at_span_end
			continue

		var local_start: float = overlap_start - distance_at_span_start
		var local_end: float = overlap_end - distance_at_span_start
		var t0: float = 0.0 if local_start <= DISTANCE_EPSILON else _parameter_at_span_distance(
			curve, span_index, local_start, span_length)
		var t1: float = 1.0 if span_length - local_end <= DISTANCE_EPSILON else _parameter_at_span_distance(
			curve, span_index, local_end, span_length)
		if t1 - t0 <= 0.000000001:
			distance_at_span_start = distance_at_span_end
			continue

		var source_control_points: Array[Vector3] = _get_span_control_points(curve, span_index)
		var sub_control_points: Array[Vector3] = _subcurve_control_points(source_control_points, t0, t1)
		var start_tilt: float = lerpf(
			curve.get_point_tilt(span_index), curve.get_point_tilt(span_index + 1), t0)
		var end_tilt: float = lerpf(
			curve.get_point_tilt(span_index), curve.get_point_tilt(span_index + 1), t1)

		if result.point_count == 0:
			result.add_point(
				sub_control_points[0],
				Vector3.ZERO,
				sub_control_points[1] - sub_control_points[0])
			result.set_point_tilt(0, start_tilt)
		else:
			var join_index: int = result.point_count - 1
			var join_position: Vector3 = result.get_point_position(join_index)
			if join_position.distance_to(sub_control_points[0]) > POSITION_EPSILON:
				# A valid slice of a continuous Curve3D must not contain a gap.
				return Curve3D.new()
			# Keep the incoming handle already written by the previous span and
			# attach this span's exact outgoing handle to the shared point.
			result.set_point_out(join_index, sub_control_points[1] - sub_control_points[0])

		result.add_point(
			sub_control_points[3],
			sub_control_points[2] - sub_control_points[3],
			Vector3.ZERO)
		result.set_point_tilt(result.point_count - 1, end_tilt)
		distance_at_span_start = distance_at_span_end

	return result


static func _get_span_lengths(curve: Curve3D) -> Array[float]:
	var lengths: Array[float] = []
	if curve == null or curve.point_count < 2:
		return lengths
	for span_index in range(curve.point_count - 1):
		lengths.append(_span_arc_length(curve, span_index, 0.0, 1.0))
	return lengths


static func _sum_lengths(lengths: Array[float]) -> float:
	var total: float = 0.0
	for span_length in lengths:
		total += span_length
	return total


static func _span_arc_length(curve: Curve3D, span_index: int, t0: float, t1: float) -> float:
	if curve == null or span_index < 0 or span_index >= curve.point_count - 1:
		return 0.0
	var start_t: float = clampf(t0, 0.0, 1.0)
	var end_t: float = clampf(t1, 0.0, 1.0)
	if end_t - start_t <= DISTANCE_EPSILON:
		return 0.0
	var control_points: Array[Vector3] = _get_span_control_points(curve, span_index)
	return _integrate_speed(control_points, start_t, end_t, ARC_LENGTH_TOLERANCE)


static func _parameter_at_span_distance(
		curve: Curve3D, span_index: int, target_distance: float, span_length: float) -> float:
	if target_distance <= DISTANCE_EPSILON:
		return 0.0
	if span_length - target_distance <= DISTANCE_EPSILON:
		return 1.0

	var control_points: Array[Vector3] = _get_span_control_points(curve, span_index)
	var low: float = 0.0
	var high: float = 1.0
	for _iteration in range(INVERSE_MAX_ITERATIONS):
		var middle: float = (low + high) * 0.5
		var partial_length: float = _integrate_speed(
			control_points, 0.0, middle, ARC_LENGTH_TOLERANCE * 0.5)
		if partial_length < target_distance:
			low = middle
		else:
			high = middle
	return (low + high) * 0.5


static func _integrate_speed(
		control_points: Array[Vector3], t0: float, t1: float, tolerance: float) -> float:
	if t1 - t0 <= DISTANCE_EPSILON:
		return 0.0
	var middle: float = (t0 + t1) * 0.5
	var value_start: float = _cubic_derivative(control_points, t0).length()
	var value_middle: float = _cubic_derivative(control_points, middle).length()
	var value_end: float = _cubic_derivative(control_points, t1).length()
	var whole: float = _simpson_estimate(t0, t1, value_start, value_middle, value_end)
	return _adaptive_simpson(
		control_points,
		t0,
		t1,
		value_start,
		value_middle,
		value_end,
		whole,
		maxf(tolerance, 0.000000001),
		ARC_LENGTH_MAX_DEPTH)


static func _adaptive_simpson(
		control_points: Array[Vector3],
		t0: float,
		t1: float,
		value_start: float,
		value_middle: float,
		value_end: float,
		whole_estimate: float,
		tolerance: float,
		remaining_depth: int) -> float:
	var middle: float = (t0 + t1) * 0.5
	var left_middle: float = (t0 + middle) * 0.5
	var right_middle: float = (middle + t1) * 0.5
	var value_left_middle: float = _cubic_derivative(control_points, left_middle).length()
	var value_right_middle: float = _cubic_derivative(control_points, right_middle).length()

	var left_estimate: float = _simpson_estimate(
		t0, middle, value_start, value_left_middle, value_middle)
	var right_estimate: float = _simpson_estimate(
		middle, t1, value_middle, value_right_middle, value_end)
	var combined_estimate: float = left_estimate + right_estimate
	var error_estimate: float = combined_estimate - whole_estimate

	if remaining_depth <= 0 or absf(error_estimate) <= 15.0 * tolerance:
		return maxf(0.0, combined_estimate + error_estimate / 15.0)

	return _adaptive_simpson(
		control_points,
		t0,
		middle,
		value_start,
		value_left_middle,
		value_middle,
		left_estimate,
		tolerance * 0.5,
		remaining_depth - 1) \
		+ _adaptive_simpson(
		control_points,
		middle,
		t1,
		value_middle,
		value_right_middle,
		value_end,
		right_estimate,
		tolerance * 0.5,
		remaining_depth - 1)


static func _simpson_estimate(
		t0: float, t1: float, value_start: float, value_middle: float, value_end: float) -> float:
	return (t1 - t0) * (value_start + 4.0 * value_middle + value_end) / 6.0


static func _get_span_control_points(curve: Curve3D, span_index: int) -> Array[Vector3]:
	var p0: Vector3 = curve.get_point_position(span_index)
	var p1: Vector3 = p0 + curve.get_point_out(span_index)
	var p3: Vector3 = curve.get_point_position(span_index + 1)
	var p2: Vector3 = p3 + curve.get_point_in(span_index + 1)
	var control_points: Array[Vector3] = [p0, p1, p2, p3]
	return control_points


static func _cubic_point(control_points: Array[Vector3], t: float) -> Vector3:
	var p0: Vector3 = control_points[0]
	var p1: Vector3 = control_points[1]
	var p2: Vector3 = control_points[2]
	var p3: Vector3 = control_points[3]
	var u: float = 1.0 - t
	return u * u * u * p0 \
		+ 3.0 * u * u * t * p1 \
		+ 3.0 * u * t * t * p2 \
		+ t * t * t * p3


static func _cubic_derivative(control_points: Array[Vector3], t: float) -> Vector3:
	var p0: Vector3 = control_points[0]
	var p1: Vector3 = control_points[1]
	var p2: Vector3 = control_points[2]
	var p3: Vector3 = control_points[3]
	var u: float = 1.0 - t
	return 3.0 * u * u * (p1 - p0) \
		+ 6.0 * u * t * (p2 - p1) \
		+ 3.0 * t * t * (p3 - p2)


## Returns the four control points of the exact sub-curve [t0, t1].
static func _subcurve_control_points(
		control_points: Array[Vector3], t0: float, t1: float) -> Array[Vector3]:
	if t0 <= DISTANCE_EPSILON and t1 >= 1.0 - DISTANCE_EPSILON:
		return [control_points[0], control_points[1], control_points[2], control_points[3]]

	var after_start: Array[Vector3] = _subdivide_cubic(control_points, t0)
	var right_side: Array[Vector3] = [after_start[3], after_start[4], after_start[5], after_start[6]]
	var local_end: float = clampf((t1 - t0) / maxf(1.0 - t0, DISTANCE_EPSILON), 0.0, 1.0)
	var before_end: Array[Vector3] = _subdivide_cubic(right_side, local_end)
	return [before_end[0], before_end[1], before_end[2], before_end[3]]


## Returns [left P0, left P1, left P2, split point, right P1, right P2, right P3].
static func _subdivide_cubic(control_points: Array[Vector3], t: float) -> Array[Vector3]:
	var p0: Vector3 = control_points[0]
	var p1: Vector3 = control_points[1]
	var p2: Vector3 = control_points[2]
	var p3: Vector3 = control_points[3]
	var q0: Vector3 = p0.lerp(p1, t)
	var q1: Vector3 = p1.lerp(p2, t)
	var q2: Vector3 = p2.lerp(p3, t)
	var r0: Vector3 = q0.lerp(q1, t)
	var r1: Vector3 = q1.lerp(q2, t)
	var split_point: Vector3 = r0.lerp(r1, t)
	var result: Array[Vector3] = [p0, q0, r0, split_point, r1, q2, p3]
	return result
