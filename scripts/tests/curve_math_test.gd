extends SceneTree

const CurveMathHelper = preload("res://scripts/core/curve_math.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_straight_arc_length_and_mapping()
	_test_single_span_slice_matches_parent()
	_test_multi_span_slice_matches_parent()
	_test_endpoint_tangents_and_handles()
	_test_parameter_distance_round_trip()
	_test_split_pair_reproduces_original()
	_test_clamping_and_empty_ranges()
	_test_slice_preserves_curve_settings()
	_test_level_io_style_handle_round_trip()

	if _failures == 0:
		print("[curve_math] PASS: all tests passed")
		quit(0)
	else:
		push_error("[curve_math] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_straight_arc_length_and_mapping() -> void:
	var curve := _make_straight_curve(12.0)
	var length: float = CurveMathHelper.get_arc_length(curve)
	_expect(absf(length - 12.0) < 0.00001, "straight cubic arc length is exact")

	var mapping: Dictionary = CurveMathHelper.distance_to_parameter(curve, 3.0)
	_expect(bool(mapping.get("valid", false)), "straight distance maps to a valid parameter")
	if bool(mapping.get("valid", false)):
		_expect(int(mapping["segment_index"]) == 0, "straight distance maps to the only span")
		_expect(absf(float(mapping["t"]) - 0.25) < 0.00001, "straight distance maps to expected Bezier parameter")
		var sampled: Dictionary = CurveMathHelper.sample_at_distance(curve, 3.0)
		var position: Vector3 = sampled["position"]
		_expect(position.distance_to(Vector3(0.0, 0.0, -3.0)) < 0.00001, "distance sampling returns exact straight-curve position")


func _test_single_span_slice_matches_parent() -> void:
	var curve := _make_curved_single_span()
	var start_t: float = 0.17
	var end_t: float = 0.86
	var start_distance: float = CurveMathHelper.parameter_to_distance(curve, 0, start_t)
	var end_distance: float = CurveMathHelper.parameter_to_distance(curve, 0, end_t)
	var sliced: Curve3D = CurveMathHelper.slice(curve, start_distance, end_distance)

	_expect(sliced.point_count == 2, "single-span slice remains one exact cubic span")
	if sliced.point_count != 2:
		return
	for sample_index in range(21):
		var local_t: float = float(sample_index) / 20.0
		var parent_t: float = lerpf(start_t, end_t, local_t)
		var expected: Vector3 = _evaluate_span(curve, 0, parent_t)
		var actual: Vector3 = _evaluate_span(sliced, 0, local_t)
		_expect(actual.distance_to(expected) < 0.00002, "single-span slice matches parent at sample %d" % sample_index)


func _test_multi_span_slice_matches_parent() -> void:
	var curve := _make_multi_span_curve()
	var start_distance: float = CurveMathHelper.parameter_to_distance(curve, 0, 0.23)
	var end_distance: float = CurveMathHelper.parameter_to_distance(curve, 1, 0.72)
	var sliced: Curve3D = CurveMathHelper.slice(curve, start_distance, end_distance)

	_expect(sliced.point_count == 3, "slice crossing a source waypoint retains both exact cubic spans")
	if sliced.point_count != 3:
		return

	var sliced_length: float = CurveMathHelper.get_arc_length(sliced)
	_expect(
		absf(sliced_length - (end_distance - start_distance)) < 0.0001,
		"multi-span slice arc length equals the requested source interval")
	for sample_index in range(41):
		var local_distance: float = sliced_length * float(sample_index) / 40.0
		var source_sample: Dictionary = CurveMathHelper.sample_at_distance(
			curve, start_distance + local_distance)
		var slice_sample: Dictionary = CurveMathHelper.sample_at_distance(sliced, local_distance)
		var source_position: Vector3 = source_sample["position"]
		var slice_position: Vector3 = slice_sample["position"]
		_expect(
			source_position.distance_to(slice_position) < 0.0001,
			"multi-span slice follows source geometry at sample %d" % sample_index)


func _test_endpoint_tangents_and_handles() -> void:
	var curve := _make_curved_single_span()
	var start_t: float = 0.28
	var end_t: float = 0.79
	var start_distance: float = CurveMathHelper.parameter_to_distance(curve, 0, start_t)
	var end_distance: float = CurveMathHelper.parameter_to_distance(curve, 0, end_t)
	var sliced: Curve3D = CurveMathHelper.slice(curve, start_distance, end_distance)
	if sliced.point_count != 2:
		_expect(false, "tangent test creates a single cubic span")
		return

	var expected_start: Vector3 = _derivative_span(curve, 0, start_t).normalized()
	var actual_start: Vector3 = sliced.get_point_out(0).normalized()
	var expected_end: Vector3 = _derivative_span(curve, 0, end_t).normalized()
	var actual_end: Vector3 = (-sliced.get_point_in(1)).normalized()
	_expect(actual_start.distance_to(expected_start) < 0.00001, "subdivision preserves the start tangent direction")
	_expect(actual_end.distance_to(expected_end) < 0.00001, "subdivision preserves the end tangent direction")

	var expected_start_handle_length: float = _derivative_span(curve, 0, start_t).length() * (end_t - start_t) / 3.0
	var actual_start_handle_length: float = sliced.get_point_out(0).length()
	_expect(
		absf(actual_start_handle_length - expected_start_handle_length) < 0.0001,
		"subdivision preserves the exact parameter-scaled start handle")


func _test_parameter_distance_round_trip() -> void:
	var curve := _make_multi_span_curve()
	for span_index in range(curve.point_count - 1):
		for sample_index in range(1, 10):
			var expected_t: float = float(sample_index) / 10.0
			var distance: float = CurveMathHelper.parameter_to_distance(curve, span_index, expected_t)
			var mapping: Dictionary = CurveMathHelper.distance_to_parameter(curve, distance)
			_expect(bool(mapping.get("valid", false)), "parameter-distance round trip is valid")
			if not bool(mapping.get("valid", false)):
				continue
			_expect(
				int(mapping["segment_index"]) == span_index,
				"parameter-distance round trip returns the original span")
			_expect(
				absf(float(mapping["t"]) - expected_t) < 0.00001,
				"parameter-distance round trip recovers the original parameter")


func _test_split_pair_reproduces_original() -> void:
	var curve := _make_multi_span_curve()
	var total_length: float = CurveMathHelper.get_arc_length(curve)
	var split_distance: float = total_length * 0.43
	var first: Curve3D = CurveMathHelper.slice(curve, 0.0, split_distance)
	var second: Curve3D = CurveMathHelper.slice(curve, split_distance, total_length)
	_expect(first.point_count >= 2, "first split result has geometry")
	_expect(second.point_count >= 2, "second split result has geometry")
	if first.point_count < 2 or second.point_count < 2:
		return

	var first_end: Vector3 = first.get_point_position(first.point_count - 1)
	var second_start: Vector3 = second.get_point_position(0)
	_expect(first_end.distance_to(second_start) < 0.000001, "two split pieces share the exact same endpoint")
	_expect(
		absf(CurveMathHelper.get_arc_length(first) + CurveMathHelper.get_arc_length(second) - total_length) < 0.0001,
		"split piece lengths sum to the original length")

	for sample_index in range(41):
		var source_distance: float = total_length * float(sample_index) / 40.0
		var source_sample: Dictionary = CurveMathHelper.sample_at_distance(curve, source_distance)
		var piece_sample: Dictionary
		if source_distance <= split_distance:
			piece_sample = CurveMathHelper.sample_at_distance(first, source_distance)
		else:
			piece_sample = CurveMathHelper.sample_at_distance(second, source_distance - split_distance)
		var source_position: Vector3 = source_sample["position"]
		var piece_position: Vector3 = piece_sample["position"]
		_expect(
			source_position.distance_to(piece_position) < 0.0001,
			"split pair reproduces original geometry at sample %d" % sample_index)


func _test_clamping_and_empty_ranges() -> void:
	var curve := _make_curved_single_span()
	var total_length: float = CurveMathHelper.get_arc_length(curve)
	var full_slice: Curve3D = CurveMathHelper.slice(curve, -10.0, total_length + 10.0)
	_expect(full_slice.point_count == curve.point_count, "out-of-range slice clamps to the full source curve")
	var empty_slice: Curve3D = CurveMathHelper.slice(curve, total_length * 0.5, total_length * 0.5)
	_expect(empty_slice.point_count == 0, "zero-length slice returns an empty curve")
	var reversed_slice: Curve3D = CurveMathHelper.slice(curve, total_length * 0.8, total_length * 0.2)
	_expect(reversed_slice.point_count == 0, "reversed slice returns an empty curve")


func _test_slice_preserves_curve_settings() -> void:
	var curve := _make_multi_span_curve()
	curve.bake_interval = 0.13
	curve.up_vector_enabled = false
	var total_length: float = CurveMathHelper.get_arc_length(curve)
	var sliced: Curve3D = CurveMathHelper.slice(curve, total_length * 0.1, total_length * 0.9)
	_expect(absf(sliced.bake_interval - curve.bake_interval) < 0.000001,
		"slice preserves the source bake interval")
	_expect(sliced.up_vector_enabled == curve.up_vector_enabled,
		"slice preserves the source up-vector setting")


func _test_level_io_style_handle_round_trip() -> void:
	# LevelIO serializes every point position and its in/out handles, then
	# reconstructs the Curve3D with add_point(). Mirror that exact operation.
	var original := _make_multi_span_curve()
	var copied := Curve3D.new()
	for point_index in range(original.point_count):
		copied.add_point(
			original.get_point_position(point_index),
			original.get_point_in(point_index),
			original.get_point_out(point_index))

	_expect(copied.point_count == original.point_count, "LevelIO-style round trip retains every Bezier point")
	_expect(absf(CurveMathHelper.get_arc_length(copied) - CurveMathHelper.get_arc_length(original)) < 0.000001,
		"LevelIO-style round trip retains exact geometry length")
	for sample_index in range(21):
		var distance: float = CurveMathHelper.get_arc_length(original) * float(sample_index) / 20.0
		var original_sample: Dictionary = CurveMathHelper.sample_at_distance(original, distance)
		var copied_sample: Dictionary = CurveMathHelper.sample_at_distance(copied, distance)
		var original_position: Vector3 = original_sample["position"]
		var copied_position: Vector3 = copied_sample["position"]
		_expect(original_position.distance_to(copied_position) < 0.000001,
			"LevelIO-style round trip matches source at sample %d" % sample_index)


func _make_straight_curve(length: float) -> Curve3D:
	var curve := Curve3D.new()
	var p0 := Vector3.ZERO
	var p3 := Vector3(0.0, 0.0, -length)
	var p1 := p0 + (p3 - p0) / 3.0
	var p2 := p0 + (p3 - p0) * (2.0 / 3.0)
	curve.add_point(p0, Vector3.ZERO, p1 - p0)
	curve.add_point(p3, p2 - p3, Vector3.ZERO)
	return curve


func _make_curved_single_span() -> Curve3D:
	var curve := Curve3D.new()
	var p0 := Vector3(0.0, 0.0, 0.0)
	var p1 := Vector3(2.0, 1.0, -1.0)
	var p2 := Vector3(8.0, 2.0, -9.0)
	var p3 := Vector3(11.0, 4.0, -5.0)
	curve.add_point(p0, Vector3.ZERO, p1 - p0)
	curve.add_point(p3, p2 - p3, Vector3.ZERO)
	return curve


func _make_multi_span_curve() -> Curve3D:
	var curve := Curve3D.new()
	curve.add_point(
		Vector3(-3.0, 0.0, 2.0),
		Vector3.ZERO,
		Vector3(2.5, 0.0, -1.0))
	curve.add_point(
		Vector3(6.0, 1.0, -4.0),
		Vector3(-2.0, 0.3, 1.0),
		Vector3(3.0, 1.2, -2.5))
	curve.add_point(
		Vector3(14.0, 3.0, -11.0),
		Vector3(-2.5, -0.4, -1.5),
		Vector3.ZERO)
	return curve


func _evaluate_span(curve: Curve3D, span_index: int, t: float) -> Vector3:
	var p0: Vector3 = curve.get_point_position(span_index)
	var p1: Vector3 = p0 + curve.get_point_out(span_index)
	var p3: Vector3 = curve.get_point_position(span_index + 1)
	var p2: Vector3 = p3 + curve.get_point_in(span_index + 1)
	var u: float = 1.0 - t
	return u * u * u * p0 \
		+ 3.0 * u * u * t * p1 \
		+ 3.0 * u * t * t * p2 \
		+ t * t * t * p3


func _derivative_span(curve: Curve3D, span_index: int, t: float) -> Vector3:
	var p0: Vector3 = curve.get_point_position(span_index)
	var p1: Vector3 = p0 + curve.get_point_out(span_index)
	var p3: Vector3 = curve.get_point_position(span_index + 1)
	var p2: Vector3 = p3 + curve.get_point_in(span_index + 1)
	var u: float = 1.0 - t
	return 3.0 * u * u * (p1 - p0) \
		+ 6.0 * u * t * (p2 - p1) \
		+ 3.0 * t * t * (p3 - p2)


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
