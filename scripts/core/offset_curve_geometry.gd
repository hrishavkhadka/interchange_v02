class_name OffsetCurveGeometry
extends RefCounted

## Mathematical evaluator for a horizontal lateral offset of one cubic Curve3D span.
## This is calculation geometry only. It does not generate or modify render curves.
## Positive offsets follow the same convention as RoadType.lane_right_offset():
## the segment's forward tangent crossed with Vector3.UP.

const EPSILON: float = 0.000001


## Evaluates one cubic span at t and returns its centreline/offset geometry.
## `segment_index` selects the span between Curve3D points i and i + 1.
## The offset is applied in XZ; the centreline's Y value is retained.
## A false `valid` result indicates a degenerate horizontal tangent or offset cusp.
static func evaluate(
		curve: Curve3D,
		segment_index: int,
		t: float,
		lateral_offset: float) -> Dictionary:
	if curve == null:
		return _invalid_result("curve_is_null")
	if curve.point_count < 2:
		return _invalid_result("curve_has_fewer_than_two_points")
	if segment_index < 0 or segment_index >= curve.point_count - 1:
		return _invalid_result("segment_index_out_of_range")

	var parameter: float = clampf(t, 0.0, 1.0)
	var p0: Vector3 = curve.get_point_position(segment_index)
	var p1: Vector3 = p0 + curve.get_point_out(segment_index)
	var p3: Vector3 = curve.get_point_position(segment_index + 1)
	var p2: Vector3 = p3 + curve.get_point_in(segment_index + 1)

	var center: Vector3 = _cubic_point(p0, p1, p2, p3, parameter)
	var first_derivative: Vector3 = _cubic_first_derivative(p0, p1, p2, p3, parameter)
	var second_derivative: Vector3 = _cubic_second_derivative(p0, p1, p2, p3, parameter)

	var tangent_xz := Vector2(first_derivative.x, first_derivative.z)
	var horizontal_speed: float = tangent_xz.length()
	if horizontal_speed <= EPSILON:
		return _invalid_result("degenerate_horizontal_tangent")

	var unit_tangent_xz: Vector2 = tangent_xz / horizontal_speed
	# For a forward tangent (tx, tz), tangent x UP is (-tz, tx) in XZ.
	# This matches LaneBuilder's right = tangent.cross(Vector3.UP).
	var right_normal_xz := Vector2(-unit_tangent_xz.y, unit_tangent_xz.x)

	# Differentiate the normalized horizontal tangent exactly:
	# dT/dt = (C'' - T * dot(T, C'')) / |C'|.
	var acceleration_xz := Vector2(second_derivative.x, second_derivative.z)
	var tangent_derivative_xz: Vector2 = (
		acceleration_xz - unit_tangent_xz * unit_tangent_xz.dot(acceleration_xz)
		) / horizontal_speed
	var right_normal_derivative_xz := Vector2(
		-tangent_derivative_xz.y,
		tangent_derivative_xz.x)

	var center_xz := Vector2(center.x, center.z)
	var offset_xz: Vector2 = center_xz + right_normal_xz * lateral_offset
	var offset_derivative_xz: Vector2 = tangent_xz + right_normal_derivative_xz * lateral_offset
	var offset_derivative := Vector3(
		offset_derivative_xz.x,
		first_derivative.y,
		offset_derivative_xz.y)
	if offset_derivative_xz.length_squared() <= EPSILON * EPSILON:
		return _invalid_result("degenerate_offset_cusp")

	var offset_position := Vector3(offset_xz.x, center.y, offset_xz.y)
	return {
		"valid": true,
		"segment_index": segment_index,
		"t": parameter,
		"center_position": center,
		"centerline_derivative": first_derivative,
		"centerline_second_derivative": second_derivative,
		"centerline_tangent": first_derivative.normalized(),
		"right_normal": Vector3(right_normal_xz.x, 0.0, right_normal_xz.y),
		"position": offset_position,
		"derivative": offset_derivative,
		"tangent": offset_derivative.normalized(),
		"lateral_offset": lateral_offset,
	}


static func _cubic_point(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var u: float = 1.0 - t
	return u * u * u * p0 \
		+ 3.0 * u * u * t * p1 \
		+ 3.0 * u * t * t * p2 \
		+ t * t * t * p3


static func _cubic_first_derivative(
		p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var u: float = 1.0 - t
	return 3.0 * u * u * (p1 - p0) \
		+ 6.0 * u * t * (p2 - p1) \
		+ 3.0 * t * t * (p3 - p2)


static func _cubic_second_derivative(
		p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3, t: float) -> Vector3:
	var u: float = 1.0 - t
	return 6.0 * u * (p2 - 2.0 * p1 + p0) \
		+ 6.0 * t * (p3 - 2.0 * p2 + p1)


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"reason": reason,
	}
