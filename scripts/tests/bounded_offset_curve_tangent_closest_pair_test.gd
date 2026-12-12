extends SceneTree

const Solver = preload("res://scripts/core/bounded_geometry_intersections.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_interior_projection_finds_curve_minimum()
	_test_projection_clamps_to_both_finite_tangent_endpoints()
	_test_curve_parameter_bounds_are_respected()
	_test_search_radius_bounds_both_pair_positions()
	_test_sloped_tangent_height_is_preserved()
	_test_actual_intersection_is_not_downgraded()
	_test_invalid_inputs_are_rejected()

	if _failures == 0:
		print("[bounded_offset_curve_tangent_closest_pair] PASS: all tests passed")
		quit(0)
	else:
		push_error("[bounded_offset_curve_tangent_closest_pair] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_interior_projection_finds_curve_minimum() -> void:
	var arch := _make_arch(0.0)
	var result: Dictionary = _closest(
		arch, _horizontal_tangent(-10.0, 0.0, 20.0), Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "interior curve/tangent closest-pair query is valid")
	_expect(bool(result.get("has_pair", false)), "interior projection produces a bounded pair")
	if not bool(result.get("has_pair", false)):
		return
	_expect(str(result.get("status", "")) == "closest_pair", "separated paths return closest-pair status")
	_expect(not bool(result.get("is_actual_intersection", true)), "separated paths are not called an intersection")
	_expect(absf(float(result["t"]) - 0.5) < 0.002, "curve minimum is refined near the interior midpoint")
	_expect(absf(float(result["tangent_station_m"]) - 10.0) < 0.01,
			"interior curve point projects to the expected tangent station")
	_expect(absf(float(result["horizontal_separation_m"]) - 3.5) < 0.01,
			"interior closest horizontal separation is correct")


func _test_projection_clamps_to_both_finite_tangent_endpoints() -> void:
	var tangent := _horizontal_tangent(0.0, 0.0, 10.0)
	var before_line := _make_horizontal(3.0, 0.0, -10.0, -2.0)
	var after_line := _make_horizontal(3.0, 0.0, 12.0, 20.0)
	var before_result: Dictionary = _closest(
		before_line, tangent, Vector3(5.0, 0.0, 0.0), 20.0)
	var after_result: Dictionary = _closest(
		after_line, tangent, Vector3(5.0, 0.0, 0.0), 20.0)
	_expect(bool(before_result.get("has_pair", false)), "minimum-station endpoint case produces a pair")
	_expect(bool(after_result.get("has_pair", false)), "maximum-station endpoint case produces a pair")
	if bool(before_result.get("has_pair", false)):
		_expect(absf(float(before_result["t"]) - 1.0) < 0.002,
				"minimum-station case selects the closest curve endpoint")
		_expect(absf(float(before_result["tangent_station_m"])) < 0.0001,
				"projection before finite tangent clamps to its minimum station")
		_expect(absf(float(before_result["horizontal_separation_m"]) - sqrt(13.0)) < 0.01,
				"minimum-station endpoint separation is correct")
	if bool(after_result.get("has_pair", false)):
		_expect(absf(float(after_result["t"])) < 0.002,
				"maximum-station case selects the closest curve endpoint")
		_expect(absf(float(after_result["tangent_station_m"]) - 10.0) < 0.0001,
				"projection beyond finite tangent clamps to its maximum station")
		_expect(absf(float(after_result["horizontal_separation_m"]) - sqrt(13.0)) < 0.01,
				"maximum-station endpoint separation is correct")


func _test_curve_parameter_bounds_are_respected() -> void:
	var result: Dictionary = Solver.closest_bounded_offset_curve_line_pair(
		_make_arch(0.0), 0, 0.0, _horizontal_tangent(-10.0, 0.0, 20.0),
		Vector3.ZERO, 15.0, 0.6, 1.0)
	_expect(bool(result.get("valid", false)), "parameter-bounded curve/tangent query is valid")
	_expect(bool(result.get("has_pair", false)), "parameter-bounded query finds a pair")
	if bool(result.get("has_pair", false)):
		_expect(float(result["t"]) >= 0.6 and float(result["t"]) <= 1.0,
				"selected curve parameter respects caller bounds")


func _test_search_radius_bounds_both_pair_positions() -> void:
	var curve := _make_horizontal(5.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _closest(
		curve, _horizontal_tangent(-10.0, 0.0, 20.0), Vector3.ZERO, 3.0)
	_expect(bool(result.get("valid", false)), "out-of-radius curve/tangent query is valid")
	_expect(not bool(result.get("has_pair", true)), "pair is rejected when curve position stays outside search disk")
	_expect(str(result.get("status", "")) == "no_pair_within_search_radius",
			"out-of-radius query reports a specific no-pair status")


func _test_sloped_tangent_height_is_preserved() -> void:
	var tangent := {
		"origin": Vector3(-10.0, 0.0, 0.0),
		"direction": Vector3(1.0, 0.5, 0.0),
		"min_station_m": 0.0,
		"max_station_m": 20.0,
		"id": "sloped_tangent",
	}
	var result: Dictionary = _closest(_make_arch(4.0), tangent, Vector3.ZERO, 15.0)
	_expect(bool(result.get("has_pair", false)), "sloped tangent produces a closest pair")
	if bool(result.get("has_pair", false)):
		_expect(absf(float(result["horizontal_separation_m"]) - 3.5) < 0.01,
				"horizontal separation is calculated in XZ only")
		_expect(absf(float(result["vertical_separation_m"]) - 1.0) < 0.01,
				"tangent grade is used to calculate vertical separation")
		_expect(absf(float(result["tangent_position"].y) - 5.0) < 0.01,
				"finite tangent projection preserves its vertical rate")


func _test_actual_intersection_is_not_downgraded() -> void:
	var curve := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var tangent := {
		"origin": Vector3(0.0, 0.0, -10.0),
		"direction": Vector3(0.0, 0.0, 1.0),
		"min_station_m": 0.0,
		"max_station_m": 20.0,
	}
	var result: Dictionary = _closest(curve, tangent, Vector3.ZERO, 5.0)
	_expect(bool(result.get("has_pair", false)), "crossing curve/tangent produces a pair")
	if bool(result.get("has_pair", false)):
		_expect(bool(result.get("is_actual_intersection", false)), "actual crossing remains explicitly identified")
		_expect(str(result.get("status", "")) == "closest_pair_at_intersection",
				"actual crossing has a distinct closest-pair status")
		_expect(float(result["horizontal_separation_m"]) < 0.0001,
				"actual crossing has negligible horizontal separation")


func _test_invalid_inputs_are_rejected() -> void:
	var result: Dictionary = Solver.closest_bounded_offset_curve_line_pair(
		null, 0, 0.0, _horizontal_tangent(-5.0, 0.0, 10.0),
		Vector3.ZERO, 5.0)
	_expect(not bool(result.get("valid", true)), "null curve input is rejected")


func _closest(
	curve: Curve3D,
	tangent_path: Dictionary,
	search_center: Vector3,
	radius: float,
	curve_t_min: float = 0.0,
	curve_t_max: float = 1.0,
	options: Dictionary = {}) -> Dictionary:
	return Solver.closest_bounded_offset_curve_line_pair(
		curve, 0, 0.0, tangent_path, search_center, radius,
		curve_t_min, curve_t_max, options)


func _horizontal_tangent(x_start: float, z: float, length: float) -> Dictionary:
	return {
		"origin": Vector3(x_start, 0.0, z),
		"direction": Vector3.RIGHT,
		"min_station_m": 0.0,
		"max_station_m": length,
		"id": "test_tangent",
	}


func _make_arch(y: float) -> Curve3D:
	return _make_cubic(
		Vector3(-10.0, y, 8.0),
		Vector3(-10.0 / 3.0, y, 2.0),
		Vector3(10.0 / 3.0, y, 2.0),
		Vector3(10.0, y, 8.0))


func _make_horizontal(z: float, y: float, x_min: float, x_max: float) -> Curve3D:
	var length: float = x_max - x_min
	return _make_cubic(
		Vector3(x_min, y, z),
		Vector3(x_min + length / 3.0, y, z),
		Vector3(x_min + 2.0 * length / 3.0, y, z),
		Vector3(x_max, y, z))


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
