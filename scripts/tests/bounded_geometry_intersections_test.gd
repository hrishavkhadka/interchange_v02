extends SceneTree

const Solver = preload("res://scripts/core/bounded_geometry_intersections.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_bounded_tangent_intersection()
	_test_finite_path_bounds()
	_test_search_radius()
	_test_vertical_separation()
	_test_parallel_lines_and_closest_pair()
	_test_center_referenced_parallel_pair()
	_test_near_parallel_remote_intersection()
	_test_collinear_overlap()
	_test_reversed_station_direction()
	_test_sloped_line_height()
	_test_degenerate_inputs()
	_test_invalid_bounds()

	if _failures == 0:
		print("[bounded_geometry_intersections] PASS: all tests passed")
		quit(0)
	else:
		push_error("[bounded_geometry_intersections] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_bounded_tangent_intersection() -> void:
	var line_a: Dictionary = _line(
		Vector3(-10.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 20.0, "east_approach")
	var line_b: Dictionary = _line(
		Vector3(0.0, 0.0, -10.0), Vector3.BACK, 0.0, 20.0, "north_approach")
	var result: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "perpendicular tangent query is valid")
	_expect(bool(result.get("has_intersection", false)), "perpendicular finite tangents intersect")
	_expect(bool(result.get("is_actual_intersection", false)), "tangent crossing is marked as an actual intersection")
	if not bool(result.get("has_intersection", false)):
		return
	var point: Vector2 = result["point_xz"]
	_expect(point.length() < 0.0001, "perpendicular tangent intersection is at the origin")
	_expect(absf(float(result["station_a_m"]) - 10.0) < 0.0001, "first tangent station is correct")
	_expect(absf(float(result["station_b_m"]) - 10.0) < 0.0001, "second tangent station is correct")
	_expect(float(result["horizontal_residual_m"]) < 0.0001, "intersection residual is negligible")
	_expect(str(result["line_a_id"]) == "east_approach", "first approach identity is retained")
	_expect(str(result["line_b_id"]) == "north_approach", "second approach identity is retained")
	var closest: Dictionary = Solver.closest_bounded_line_pair(
		line_a, line_b, Vector3.ZERO, 15.0)
	_expect(bool(closest.get("has_pair", false)), "intersecting paths also have a closest-pair result")
	_expect(bool(closest.get("is_actual_intersection", false)), "zero-distance closest pair preserves actual-intersection identity")


func _test_finite_path_bounds() -> void:
	var line_a: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -2.0, 5.0)
	var line_b: Dictionary = _line(Vector3(8.0, 0.0, -4.0), Vector3.BACK, 0.0, 8.0)
	var result: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 20.0)
	_expect(bool(result.get("valid", false)), "finite-bound query is valid")
	_expect(not bool(result.get("has_intersection", true)), "intersection outside finite tangent extent is rejected")
	_expect(str(result.get("status", "")) == "outside_parameter_bounds", "finite-bound rejection has an explicit reason")
	_expect(absf(float(result.get("station_a_m", 0.0)) - 8.0) < 0.0001, "rejected candidate retains its diagnostic station")


func _test_search_radius() -> void:
	var line_a: Dictionary = _line(Vector3(-10.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 20.0)
	var line_b: Dictionary = _line(Vector3(8.0, 0.0, -10.0), Vector3.BACK, 0.0, 20.0)
	var result: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 5.0)
	_expect(bool(result.get("valid", false)), "search-radius query is valid")
	_expect(not bool(result.get("has_intersection", true)), "intersection outside junction search radius is rejected")
	_expect(str(result.get("status", "")) == "outside_search_radius", "search-radius rejection is explicit")
	_expect(float(result.get("distance_from_search_center_m", 0.0)) > 5.0, "outside candidate reports its distance")


func _test_vertical_separation() -> void:
	var line_a: Dictionary = _line(Vector3(-5.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 10.0)
	var line_b: Dictionary = _line(Vector3(0.0, 6.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 10.0)
	_expect(bool(result.get("has_intersection", false)), "grade-separated paths still report their projected intersection")
	if bool(result.get("has_intersection", false)):
		_expect(absf(float(result["vertical_separation_m"]) - 6.0) < 0.0001, "vertical separation uses both line heights")
		_expect(not bool(result["elevation_compatible"]), "six-metre vertical separation is not elevation-compatible")
		_expect(bool(result["is_grade_separated"]), "grade-separated state is explicit")

	var threshold_line: Dictionary = _line(Vector3(0.0, 5.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var threshold_result: Dictionary = Solver.intersect_bounded_lines(
		line_a, threshold_line, Vector3.ZERO, 10.0)
	if bool(threshold_result.get("has_intersection", false)):
		_expect(bool(threshold_result["is_grade_separated"]), "exact clearance threshold is grade-separated")


func _test_parallel_lines_and_closest_pair() -> void:
	var line_a: Dictionary = _line(Vector3(-10.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 20.0, "lane_a")
	var line_b: Dictionary = _line(Vector3(-10.0, 0.0, 3.0), Vector3.RIGHT, 0.0, 20.0, "lane_b")
	var intersection: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 15.0)
	_expect(bool(intersection.get("valid", false)), "parallel-line intersection query is valid")
	_expect(not bool(intersection.get("has_intersection", true)), "distinct parallel lines have no unique intersection")
	_expect(str(intersection.get("status", "")) == "parallel", "parallel relationship is identified")

	var pair: Dictionary = Solver.closest_bounded_line_pair(
		line_a, line_b, Vector3.ZERO, 15.0)
	_expect(bool(pair.get("has_pair", false)), "parallel lines produce a bounded closest pair")
	_expect(not bool(pair.get("is_actual_intersection", true)), "parallel closest pair is not mislabeled as an intersection")
	if bool(pair.get("has_pair", false)):
		_expect(absf(float(pair["horizontal_separation_m"]) - 3.0) < 0.0001, "parallel closest separation is three metres")
		var first: Vector3 = pair["position_a"]
		var second: Vector3 = pair["position_b"]
		_expect(absf(first.x - second.x) < 0.0001, "parallel closest pair uses corresponding longitudinal positions")
		_expect(absf(absf(first.z - second.z) - 3.0) < 0.0001, "parallel closest pair preserves lateral offset")
		_expect(str(pair["relationship"]) == "parallel_or_near_parallel", "closest pair records parallel relationship")


func _test_center_referenced_parallel_pair() -> void:
	var line_a: Dictionary = _line(Vector3(-20.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 40.0)
	var line_b: Dictionary = _line(Vector3(-20.0, 0.0, 2.0), Vector3.RIGHT, 0.0, 40.0)
	var pair: Dictionary = Solver.closest_bounded_line_pair(
		line_a, line_b, Vector3(4.0, 0.0, 0.0), 10.0)
	_expect(bool(pair.get("has_pair", false)), "centre-referenced parallel pair is valid")
	if bool(pair.get("has_pair", false)):
		var midpoint: Vector3 = pair["midpoint_3d"]
		_expect(absf(midpoint.x - 4.0) < 0.0001, "parallel closest-pair tie is resolved near the search centre")
		_expect(midpoint.distance_to(Vector3(4.0, 0.0, 1.0)) < 0.0001, "parallel closest-pair midpoint is correct")


func _test_near_parallel_remote_intersection() -> void:
	var line_a: Dictionary = _line(Vector3(-10.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 20.0)
	var line_b: Dictionary = _line(Vector3(-10.0, 0.0, 0.1), Vector3(1.0, 0.0, -0.001), 0.0, 20.0)
	var intersection: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 5.0)
	_expect(bool(intersection.get("valid", false)), "near-parallel query is valid")
	_expect(not bool(intersection.get("has_intersection", true)), "remote near-parallel intersection is outside bounded domain")
	_expect(str(intersection.get("status", "")) == "outside_parameter_bounds" or str(intersection.get("status", "")) == "outside_search_radius", "remote intersection is explicitly rejected")

	var pair: Dictionary = Solver.closest_bounded_line_pair(
		line_a, line_b, Vector3.ZERO, 5.0)
	_expect(bool(pair.get("has_pair", false)), "near-parallel bounded paths still produce a closest pair")
	if bool(pair.get("has_pair", false)):
		_expect(float(pair["horizontal_separation_m"]) < 0.11, "near-parallel closest pair remains local rather than following remote crossing")


func _test_collinear_overlap() -> void:
	var line_a: Dictionary = _line(Vector3(-5.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 10.0)
	var line_b: Dictionary = _line(Vector3(-2.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 10.0)
	var intersection: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 10.0)
	_expect(not bool(intersection.get("has_intersection", true)), "collinear paths do not invent one unique intersection")
	_expect(str(intersection.get("status", "")) == "collinear", "collinear relationship is identified")
	var pair: Dictionary = Solver.closest_bounded_line_pair(
		line_a, line_b, Vector3.ZERO, 10.0)
	_expect(bool(pair.get("has_pair", false)), "collinear overlapping paths have a closest pair")
	if bool(pair.get("has_pair", false)):
		_expect(float(pair["horizontal_separation_m"]) < 0.0001, "collinear overlap has zero closest separation")
		_expect(str(pair["relationship"]) == "collinear_overlap", "collinear overlap remains distinguishable from a crossing")

	var disjoint_b: Dictionary = _line(Vector3(8.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 4.0)
	var disjoint_pair: Dictionary = Solver.closest_bounded_line_pair(
		line_a, disjoint_b, Vector3.ZERO, 15.0)
	_expect(bool(disjoint_pair.get("has_pair", false)), "disjoint collinear finite paths still return a closest pair")
	if bool(disjoint_pair.get("has_pair", false)):
		_expect(str(disjoint_pair["relationship"]) == "collinear_disjoint", "disjoint collinear paths are not mislabeled as overlapping")


func _test_reversed_station_direction() -> void:
	var line_a: Dictionary = _line(Vector3(5.0, 0.0, 0.0), Vector3.LEFT, -5.0, 5.0)
	var line_b: Dictionary = _line(Vector3(0.0, 0.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 10.0)
	_expect(bool(result.get("has_intersection", false)), "reversed tangent direction intersects correctly")
	if bool(result.get("has_intersection", false)):
		_expect(absf(float(result["station_a_m"]) - 5.0) < 0.0001, "reversed tangent station follows its own positive direction")
		_expect(absf(float(result["station_b_m"]) - 5.0) < 0.0001, "second tangent station remains correct")


func _test_sloped_line_height() -> void:
	var line_a: Dictionary = _line(Vector3(-5.0, 1.0, 0.0), Vector3(2.0, 1.0, 0.0), 0.0, 10.0)
	var line_b: Dictionary = _line(Vector3(0.0, 5.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_lines(
		line_a, line_b, Vector3.ZERO, 10.0)
	_expect(bool(result.get("has_intersection", false)), "sloped tangent intersects in XZ")
	if bool(result.get("has_intersection", false)):
		var position_a: Vector3 = result["position_a"]
		_expect(absf(position_a.y - 3.5) < 0.0001, "line height follows its vertical-to-horizontal direction ratio")
		_expect(absf(float(result["vertical_separation_m"]) - 1.5) < 0.0001, "vertical separation is calculated at the crossing")


func _test_degenerate_inputs() -> void:
	var valid_line: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -5.0, 5.0)
	var vertical_only: Dictionary = _line(Vector3.ZERO, Vector3.UP, -5.0, 5.0)
	var result: Dictionary = Solver.intersect_bounded_lines(
		valid_line, vertical_only, Vector3.ZERO, 10.0)
	_expect(not bool(result.get("valid", true)), "vertical-only line is rejected due to zero XZ direction")
	_expect(str(result.get("reason", "")).contains("degenerate_horizontal_direction"), "degenerate direction reports a useful reason")


func _test_invalid_bounds() -> void:
	var reversed_bounds: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, 5.0, -5.0)
	var other: Dictionary = _line(Vector3.ZERO, Vector3.FORWARD, -5.0, 5.0)
	var result: Dictionary = Solver.intersect_bounded_lines(
		reversed_bounds, other, Vector3.ZERO, 10.0)
	_expect(not bool(result.get("valid", true)), "reversed station bounds are rejected")

	var no_radius: Dictionary = Solver.intersect_bounded_lines(
		other, other, Vector3.ZERO, 0.0)
	_expect(not bool(no_radius.get("valid", true)), "zero search radius is rejected")


func _line(
		origin: Vector3,
		direction: Vector3,
		minimum_station: float,
		maximum_station: float,
		identity: String = "") -> Dictionary:
	return {
		"origin": origin,
		"direction": direction,
		"min_station_m": minimum_station,
		"max_station_m": maximum_station,
		"id": identity,
	}


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
