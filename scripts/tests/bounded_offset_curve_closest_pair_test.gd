extends SceneTree

const Solver = preload("res://scripts/core/bounded_geometry_intersections.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_parallel_offset_curves_choose_centre_nearest_pair()
	_test_reversed_parallel_span_uses_centre_projection()
	_test_actual_intersection_is_not_downgraded()
	_test_multiple_disconnected_local_minima()
	_test_parameter_bounds_are_respected()
	_test_search_radius_bounds_both_pair_positions()
	_test_vertical_separation_is_reported()
	_test_invalid_inputs_are_rejected()

	if _failures == 0:
		print("[bounded_offset_curve_closest_pair] PASS: all tests passed")
		quit(0)
	else:
		push_error("[bounded_offset_curve_closest_pair] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_parallel_offset_curves_choose_centre_nearest_pair() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var curve_b := _make_horizontal(2.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _closest(
		curve_a, 0.0, curve_b, 0.0, Vector3(0.0, 0.0, 1.0), 12.0)
	_expect(bool(result.get("valid", false)), "parallel curve closest-pair query is valid")
	_expect(bool(result.get("has_pair", false)), "parallel offset curves produce a bounded closest pair")
	if not bool(result.get("has_pair", false)):
		return
	_expect(str(result.get("status", "")) == "closest_pair", "separated curves return closest-pair status")
	_expect(str(result.get("relationship", "")) == "parallel_or_near_parallel", "parallel relationship is identified")
	_expect(not bool(result.get("is_actual_intersection", true)), "parallel closest pair is not called an intersection")
	_expect(absf(float(result["horizontal_separation_m"]) - 2.0) < 0.0001,
			"parallel curve separation is correct")
	_expect(absf(float(result["t_a"]) - 0.5) < 0.002 and absf(float(result["t_b"]) - 0.5) < 0.002,
			"continuum of parallel minima resolves nearest the search centre")
	_expect(int(result.get("local_minimum_count", 0)) == 1,
			"parallel continuum is represented as one connected minimum basin")
	var midpoint: Vector3 = result["midpoint_3d"]
	_expect(Vector2(midpoint.x, midpoint.z).distance_to(Vector2(0.0, 1.0)) < 0.01,
			"selected parallel pair is centred near the requested junction reference")


func _test_reversed_parallel_span_uses_centre_projection() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var curve_b := _make_horizontal_reversed(2.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _closest(
		curve_a, 0.0, curve_b, 0.0, Vector3(0.0, 0.0, 1.0), 12.0)
	_expect(bool(result.get("has_pair", false)), "reversed parallel paths produce a closest pair")
	if not bool(result.get("has_pair", false)):
		return
	_expect(absf(float(result["t_a"]) - 0.5) < 0.002,
			"forward path parameter resolves at the search-centre projection")
	_expect(absf(float(result["t_b"]) - 0.5) < 0.002,
			"reversed path parameter resolves at the same physical station")
	var midpoint: Vector3 = result["midpoint_3d"]
	_expect(Vector2(midpoint.x, midpoint.z).distance_to(Vector2(0.0, 1.0)) < 0.01,
			"reversed parallel pair is selected near the search centre")
	_expect(int(result.get("local_minimum_count", 0)) == 1,
			"reversed parallel continuum is returned as one basin")


func _test_actual_intersection_is_not_downgraded() -> void:
	var horizontal := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var vertical := _make_vertical(0.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _closest(
		horizontal, 0.0, vertical, 0.0, Vector3.ZERO, 5.0)
	_expect(bool(result.get("valid", false)), "intersecting curve closest-pair query is valid")
	_expect(bool(result.get("has_pair", false)), "intersecting curves produce a closest pair")
	if not bool(result.get("has_pair", false)):
		return
	_expect(bool(result.get("is_actual_intersection", false)), "actual intersection remains explicitly identified")
	_expect(str(result.get("status", "")) == "closest_pair_at_intersection",
			"actual crossing is returned as the zero-separation closest pair")
	_expect(float(result["horizontal_separation_m"]) < 0.0001,
			"actual crossing has negligible horizontal separation")
	_expect(absf(float(result["t_a"]) - 0.5) < 0.0005 and absf(float(result["t_b"]) - 0.5) < 0.0005,
			"closest pair retains both intersection parameters")


func _test_multiple_disconnected_local_minima() -> void:
	# An arch over a lower horizontal span has two equally close endpoint minima.
	# They are separate basins, not a single flat/parallel continuum.
	var arch := _make_cubic(
		Vector3(-10.0, 0.0, 0.0),
		Vector3(-10.0 / 3.0, 0.0, 13.333333),
		Vector3(10.0 / 3.0, 0.0, 13.333333),
		Vector3(10.0, 0.0, 0.0))
	var lower_line := _make_horizontal(-2.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _closest(
		arch, 0.0, lower_line, 0.0, Vector3.ZERO, 12.0)
	_expect(bool(result.get("valid", false)), "multiple-minimum curve query is valid")
	_expect(bool(result.get("has_pair", false)), "multiple-minimum curves produce a closest pair")
	_expect(not bool(result.get("is_actual_intersection", true)), "separated arch and baseline are not reported as intersecting")
	var minima: Array = result.get("local_minima", [])
	_expect(minima.size() == 2, "two disconnected closest-approach basins are retained")
	if minima.size() == 2:
		var first_t: float = float(minima[0]["t_a"])
		var second_t: float = float(minima[1]["t_a"])
		_expect((first_t < 0.01 and second_t > 0.99) or (second_t < 0.01 and first_t > 0.99),
				"both endpoint minima remain independently parameterized")
		_expect(absf(float(minima[0]["horizontal_separation_m"]) - 2.0) < 0.002 \
				and absf(float(minima[1]["horizontal_separation_m"]) - 2.0) < 0.002,
				"both local minima have the expected separation")


func _test_parameter_bounds_are_respected() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var curve_b := _make_horizontal(3.0, 0.0, -10.0, 10.0)
	var result: Dictionary = Solver.closest_bounded_offset_curve_pair(
		curve_a, 0, 0.0, curve_b, 0, 0.0,
		Vector3.ZERO, 12.0, 0.25, 0.75, 0.2, 0.8)
	_expect(bool(result.get("valid", false)), "parameter-bounded closest-pair query is valid")
	_expect(bool(result.get("has_pair", false)), "parameter-bounded query finds a pair")
	if bool(result.get("has_pair", false)):
		_expect(float(result["t_a"]) >= 0.25 and float(result["t_a"]) <= 0.75,
				"curve A closest parameter respects caller bounds")
		_expect(float(result["t_b"]) >= 0.2 and float(result["t_b"]) <= 0.8,
				"curve B closest parameter respects caller bounds")


func _test_search_radius_bounds_both_pair_positions() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -5.0, 5.0)
	var curve_b := _make_horizontal(2.0, 0.0, -5.0, 5.0)
	var result: Dictionary = _closest(
		curve_a, 0.0, curve_b, 0.0, Vector3(20.0, 0.0, 0.0), 2.0)
	_expect(bool(result.get("valid", false)), "out-of-radius closest-pair query is valid")
	_expect(not bool(result.get("has_pair", true)), "pair is rejected when both paths remain outside the search disk")
	_expect(str(result.get("status", "")) == "no_pair_within_search_radius",
			"out-of-radius query reports a specific no-pair status")


func _test_vertical_separation_is_reported() -> void:
	var lower := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var upper := _make_horizontal(2.0, 6.0, -10.0, 10.0)
	var result: Dictionary = _closest(
		lower, 0.0, upper, 0.0, Vector3(0.0, 0.0, 1.0), 12.0)
	_expect(bool(result.get("has_pair", false)), "elevated parallel paths produce a closest pair")
	if bool(result.get("has_pair", false)):
		_expect(absf(float(result["horizontal_separation_m"]) - 2.0) < 0.0001,
				"horizontal separation excludes height difference")
		_expect(absf(float(result["vertical_separation_m"]) - 6.0) < 0.0001,
				"vertical separation is reported independently")
		_expect(bool(result.get("is_grade_separated", false)), "grade-separated closest pair is identified")


func _test_invalid_inputs_are_rejected() -> void:
	var curve := _make_horizontal(0.0, 0.0, -5.0, 5.0)
	var result: Dictionary = Solver.closest_bounded_offset_curve_pair(
		null, 0, 0.0, curve, 0, 0.0, Vector3.ZERO, 5.0)
	_expect(not bool(result.get("valid", true)), "null curve input is rejected")


func _closest(
	curve_a: Curve3D,
	offset_a: float,
	curve_b: Curve3D,
	offset_b: float,
	search_center: Vector3,
	radius: float,
	options: Dictionary = {}) -> Dictionary:
	return Solver.closest_bounded_offset_curve_pair(
		curve_a, 0, offset_a, curve_b, 0, offset_b,
		search_center, radius, 0.0, 1.0, 0.0, 1.0, options)


func _make_horizontal(z: float, y: float, x_min: float, x_max: float) -> Curve3D:
	var length: float = x_max - x_min
	return _make_cubic(
		Vector3(x_min, y, z),
		Vector3(x_min + length / 3.0, y, z),
		Vector3(x_min + 2.0 * length / 3.0, y, z),
		Vector3(x_max, y, z))


func _make_horizontal_reversed(z: float, y: float, x_min: float, x_max: float) -> Curve3D:
	var length: float = x_max - x_min
	return _make_cubic(
		Vector3(x_max, y, z),
		Vector3(x_max - length / 3.0, y, z),
		Vector3(x_min + length / 3.0, y, z),
		Vector3(x_min, y, z))


func _make_vertical(x: float, y: float, z_min: float, z_max: float) -> Curve3D:
	var length: float = z_max - z_min
	return _make_cubic(
		Vector3(x, y, z_min),
		Vector3(x, y, z_min + length / 3.0),
		Vector3(x, y, z_min + 2.0 * length / 3.0),
		Vector3(x, y, z_max))


func _make_cubic(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	curve.add_point(p0, Vector3.ZERO, p1 - p0)
	curve.add_point(p3, p2 - p3, Vector3.ZERO)
	return curve


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
