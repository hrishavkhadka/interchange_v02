extends SceneTree

const Solver = preload("res://scripts/core/bounded_geometry_intersections.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_straight_offset_tangent_intersection()
	_test_curved_offset_uses_true_evaluator()
	_test_multiple_intersections_are_returned()
	_test_two_roots_inside_one_coarse_interval()
	_test_tangent_contact_without_sign_change()
	_test_tangent_contact_at_sampled_stationary_point()
	_test_near_miss_is_not_promoted_to_intersection()
	_test_near_miss_at_sampled_stationary_point()
	_test_parallel_submillimetre_near_miss_has_no_sampled_roots()
	_test_curve_parameter_bounds()
	_test_tangent_station_bounds()
	_test_search_radius()
	_test_endpoint_intersection()
	_test_elevation_diagnostic()
	_test_parallel_non_intersection()
	_test_coincident_interval()
	_test_coincident_but_finite_paths_disjoint()
	_test_invalid_inputs()

	if _failures == 0:
		print("[bounded_offset_curve_intersections] PASS: all tests passed")
		quit(0)
	else:
		push_error("[bounded_offset_curve_intersections] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_straight_offset_tangent_intersection() -> void:
	var curve := _make_cubic(
		Vector3(-10.0, 0.0, 0.0),
		Vector3(-10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0, 0.0, 0.0))
	var tangent: Dictionary = _line(Vector3(0.0, 0.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 2.0, tangent, Vector3.ZERO, 10.0)
	_expect(bool(result.get("valid", false)), "straight offset/tangent query is valid")
	_expect(bool(result.get("has_intersections", false)), "straight offset intersects finite tangent")
	if bool(result.get("has_intersections", false)):
		var intersections: Array = result["intersections"]
		_expect(intersections.size() == 1, "straight offset returns one intersection")
		var candidate: Dictionary = intersections[0]
		var position: Vector3 = candidate["curve_position"]
		_expect(position.distance_to(Vector3(0.0, 0.0, 2.0)) < 0.0001, "positive lateral offset follows Step 1 convention")
		_expect(absf(float(candidate["t"]) - 0.5) < 0.00001, "straight offset crossing parameter is correct")
		_expect(absf(float(candidate["tangent_station_m"]) - 7.0) < 0.0001, "finite tangent station is measured in horizontal metres")
		_expect(bool(candidate["is_actual_intersection"]), "offset/tangent result is marked as an actual intersection")


func _test_curved_offset_uses_true_evaluator() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 0.0, -2.0),
		Vector3(2.0, 0.0, -1.0),
		Vector3(8.0, 0.0, 4.0),
		Vector3(10.0, 0.0, 5.0))
	var tangent: Dictionary = _line(Vector3(0.0, 0.0, 1.5), Vector3.RIGHT, -2.0, 12.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 1.25, tangent, Vector3(5.0, 0.0, 1.5), 10.0)
	_expect(bool(result.get("valid", false)), "curved offset/tangent query is valid")
	# This curve is monotone in XZ and crosses the z = 1.5 tangent once after offset.
	_expect(bool(result.get("has_intersections", false)), "curved offset intersects its tangent path")
	if bool(result.get("has_intersections", false)):
		var candidates: Array = result["intersections"]
		var candidate: Dictionary = candidates[0]
		var curve_position: Vector3 = candidate["curve_position"]
		var tangent_position: Vector3 = candidate["tangent_position"]
		_expect(float(candidate["horizontal_residual_m"]) <= 0.001, "curved result is refined against the mathematical offset")
		_expect(Vector2(curve_position.x, curve_position.z).distance_to(
			Vector2(tangent_position.x, tangent_position.z)) <= 0.001,
			"curved offset and tangent positions coincide in XZ")


func _test_multiple_intersections_are_returned() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 0.0, -2.0),
		Vector3(3.0, 0.0, 4.0),
		Vector3(7.0, 0.0, -4.0),
		Vector3(10.0, 0.0, 2.0))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -1.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "multiple-root query is valid")
	_expect(bool(result.get("has_intersections", false)), "S-shaped offset intersects tangent")
	if bool(result.get("has_intersections", false)):
		var candidates: Array = result["intersections"]
		_expect(candidates.size() == 3, "all three distinct S-curve intersections are returned")
		if candidates.size() == 3:
			_expect(absf(float(candidates[0]["t"]) - 0.172673) < 0.0001, "first S-curve root is ordered by parameter")
			_expect(absf(float(candidates[1]["t"]) - 0.5) < 0.0001, "middle S-curve root is preserved")
			_expect(absf(float(candidates[2]["t"]) - 0.827327) < 0.0001, "last S-curve root is ordered by parameter")


func _test_two_roots_inside_one_coarse_interval() -> void:
	# z(t) = 10 * (t - 0.503) * (t - 0.506) * (t + 1).
	# The extremum between the roots is within the 1 mm residual tolerance,
	# but the two real crossings must still be resolved from the sign changes.
	# Both roots lie between the same two default 96-sample parameters. The
	# stationary-point split must discover both even though interval endpoints
	# have the same sign.
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 2.54518),
		Vector3(10.0 / 3.0, 0.0, 0.03024),
		Vector3(20.0 / 3.0, 0.0, -2.5147),
		Vector3(10.0, 0.0, 4.91036))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -1.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3(5.0, 0.0, 0.0), 2.0)
	_expect(bool(result.get("valid", false)), "close-root query is valid")
	_expect(bool(result.get("has_intersections", false)), "two close roots inside one coarse interval are detected")
	if bool(result.get("has_intersections", false)):
		var candidates: Array = result["intersections"]
		_expect(candidates.size() == 2, "both close roots are returned separately")
		if candidates.size() == 2:
			_expect(absf(float(candidates[0]["t"]) - 0.503) < 0.0001, "first close root is refined correctly")
			_expect(absf(float(candidates[1]["t"]) - 0.506) < 0.0001, "second close root is refined correctly")


func _test_tangent_contact_without_sign_change() -> void:
	# z(t) = (t - 0.463)^2. It touches the tangent at t=0.463 but does not cross it.
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.214369),
		Vector3(10.0 / 3.0, 0.0, -0.09429766666666667),
		Vector3(20.0 / 3.0, 0.0, -0.06963100000000005),
		Vector3(10.0, 0.0, 0.2883689999999999))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -1.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "tangent-contact query is valid")
	_expect(bool(result.get("has_intersections", false)), "even-multiplicity tangent contact is detected")
	if bool(result.get("has_intersections", false)):
		var candidates: Array = result["intersections"]
		_expect(candidates.size() == 1, "tangent contact is returned once")
		if not candidates.is_empty():
			_expect(absf(float(candidates[0]["t"]) - 0.463) < 0.0001, "stationary-point refinement locates the tangency")


func _test_tangent_contact_at_sampled_stationary_point() -> void:
	# z(t) = (t - 0.5)^2. The stationary contact coincides with a coarse sample;
	# adjacent sample intervals must not turn coordinate quantization into two roots.
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.25),
		Vector3(10.0 / 3.0, 0.0, -1.0 / 12.0),
		Vector3(20.0 / 3.0, 0.0, -1.0 / 12.0),
		Vector3(10.0, 0.0, 0.25))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -1.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "sampled tangent-contact query is valid")
	_expect(bool(result.get("has_intersections", false)), "sampled even-multiplicity contact is detected")
	if bool(result.get("has_intersections", false)):
		var candidates: Array = result["intersections"]
		_expect(candidates.size() == 1, "sampled tangent contact is returned once")
		if not candidates.is_empty():
			_expect(absf(float(candidates[0]["t"]) - 0.5) < 0.00001, "sampled tangent parameter is preserved")


func _test_near_miss_is_not_promoted_to_intersection() -> void:
	# Same stationary shape as the tangency test, but lifted by 0.5 mm.
	# It is within the final residual allowance, but is not a real root.
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.214869),
		Vector3(10.0 / 3.0, 0.0, -0.09379766666666667),
		Vector3(20.0 / 3.0, 0.0, -0.06913100000000005),
		Vector3(10.0, 0.0, 0.2888689999999999))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -1.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "near-miss query is valid")
	_expect(not bool(result.get("has_intersections", true)), "sub-millimetre near miss is not fabricated into an intersection")
	_expect(str(result.get("status", "")) == "no_intersection", "near miss remains a no-intersection result")


func _test_near_miss_at_sampled_stationary_point() -> void:
	# z(t) = (t - 0.5)^2 + 0.0005. The minimum is exactly at a coarse
	# sample (t = 0.5) and lies 0.5 mm from the tangent. It is not an intersection.
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.2505),
		Vector3(10.0 / 3.0, 0.0, -0.08283333333333333),
		Vector3(20.0 / 3.0, 0.0, -0.08283333333333333),
		Vector3(10.0, 0.0, 0.2505))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -1.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "sample-aligned near-miss query is valid")
	_expect(not bool(result.get("has_intersections", true)), "sample-aligned stationary near miss is not accepted as a tangent contact")
	_expect(str(result.get("status", "")) == "no_intersection", "sample-aligned near miss has explicit no-intersection status")


func _test_parallel_submillimetre_near_miss_has_no_sampled_roots() -> void:
	# A constant 0.5 mm separation makes every sample derivative zero and both
	# curve-domain endpoints close to the tangent. None of those samples is a root.
	var curve := _make_cubic(
		Vector3(-10.0, 0.0, 0.0005),
		Vector3(-10.0 / 3.0, 0.0, 0.0005),
		Vector3(10.0 / 3.0, 0.0, 0.0005),
		Vector3(10.0, 0.0, 0.0005))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -11.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "parallel near-miss query is valid")
	_expect(not bool(result.get("has_intersections", true)), "parallel sub-millimetre near miss does not produce sampled false intersections")
	_expect(int(result.get("raw_root_count", -1)) == 0, "parallel near miss produces no candidate roots")
	_expect(str(result.get("status", "")) == "no_intersection", "parallel near miss remains a no-intersection result")
	var loose_sample_options := {
		"sample_root_tolerance_m": 0.01,
		"root_value_tolerance_m": 0.000000001,
	}
	var loose_sample_result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3.ZERO, 15.0, 0.0, 1.0, loose_sample_options)
	_expect(not bool(loose_sample_result.get("has_intersections", true)), "sample-root option cannot exceed the strict root-value tolerance")


func _test_curve_parameter_bounds() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 0.0, -2.0),
		Vector3(3.0, 0.0, 4.0),
		Vector3(7.0, 0.0, -4.0),
		Vector3(10.0, 0.0, 2.0))
	var tangent: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -1.0, 11.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3(3.0, 0.0, 0.0), 10.0, 0.2, 0.4)
	_expect(bool(result.get("valid", false)), "bounded curve-domain query is valid")
	_expect(not bool(result.get("has_intersections", true)), "roots outside curve parameter interval are not returned")


func _test_tangent_station_bounds() -> void:
	var curve := _make_cubic(
		Vector3(-10.0, 0.0, 0.0),
		Vector3(-10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0, 0.0, 0.0))
	var tangent: Dictionary = _line(Vector3(0.0, 0.0, -5.0), Vector3.BACK, 0.0, 4.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 2.0, tangent, Vector3.ZERO, 10.0)
	_expect(bool(result.get("valid", false)), "finite tangent-bound query is valid")
	_expect(not bool(result.get("has_intersections", true)), "crossing outside finite tangent stations is rejected")
	_expect(str(result.get("status", "")) == "all_roots_rejected", "rejected tangent root has explicit result status")
	var rejected: Array = result.get("rejected_candidates", [])
	if not rejected.is_empty():
		_expect(str(rejected[0].get("rejection_reason", "")) == "outside_tangent_station_bounds", "rejection identifies tangent station bounds")


func _test_search_radius() -> void:
	var curve := _make_cubic(
		Vector3(-10.0, 0.0, 0.0),
		Vector3(-10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0, 0.0, 0.0))
	var tangent: Dictionary = _line(Vector3(0.0, 0.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 2.0, tangent, Vector3(20.0, 0.0, 0.0), 2.0)
	_expect(bool(result.get("valid", false)), "search-radius query is valid")
	_expect(not bool(result.get("has_intersections", true)), "crossing outside search radius is rejected")
	var rejected: Array = result.get("rejected_candidates", [])
	if not rejected.is_empty():
		_expect(str(rejected[0].get("rejection_reason", "")) == "outside_search_radius", "search-radius rejection is diagnostic")


func _test_endpoint_intersection() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.0),
		Vector3(10.0 / 3.0, 0.0, 0.0),
		Vector3(20.0 / 3.0, 0.0, 0.0),
		Vector3(10.0, 0.0, 0.0))
	var tangent: Dictionary = _line(Vector3(0.0, 0.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3.ZERO, 10.0)
	_expect(bool(result.get("has_intersections", false)), "curve endpoint crossing is detected")
	if bool(result.get("has_intersections", false)):
		_expect(absf(float(result["intersections"][0]["t"])) < 0.000001, "endpoint crossing retains t = 0")


func _test_elevation_diagnostic() -> void:
	var curve := _make_cubic(
		Vector3(-5.0, 0.0, 0.0),
		Vector3(-5.0 / 3.0, 4.0 / 3.0, 0.0),
		Vector3(5.0 / 3.0, 8.0 / 3.0, 0.0),
		Vector3(5.0, 4.0, 0.0))
	var tangent: Dictionary = _line(Vector3(0.0, 5.0, -5.0), Vector3.BACK, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3.ZERO, 10.0)
	_expect(bool(result.get("has_intersections", false)), "sloped offset curve has a projected intersection")
	if bool(result.get("has_intersections", false)):
		var candidate: Dictionary = result["intersections"][0]
		_expect(absf(float(candidate["vertical_separation_m"]) - 3.0) < 0.0001, "elevation difference is measured at the intersection")
		_expect(bool(candidate["elevation_compatible"]), "three-metre separation is within the default vertical tolerance")


func _test_parallel_non_intersection() -> void:
	var curve := _make_cubic(
		Vector3(-10.0, 0.0, 2.0),
		Vector3(-10.0 / 3.0, 0.0, 2.0),
		Vector3(10.0 / 3.0, 0.0, 2.0),
		Vector3(10.0, 0.0, 2.0))
	var tangent: Dictionary = _line(Vector3(-10.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 20.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "parallel offset/tangent query is valid")
	_expect(not bool(result.get("has_intersections", true)), "distinct parallel paths are not given a fake intersection")
	_expect(str(result.get("status", "")) == "no_intersection", "parallel no-intersection status is explicit")


func _test_coincident_interval() -> void:
	var curve := _make_cubic(
		Vector3(-10.0, 0.0, 0.0),
		Vector3(-10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0, 0.0, 0.0))
	var tangent: Dictionary = _line(Vector3(-10.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 20.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "coincident path query is valid")
	_expect(not bool(result.get("has_intersections", true)), "coincident interval does not create arbitrary sampled roots")
	_expect(str(result.get("status", "")) == "coincident_or_collinear_overlap", "coincident interval has explicit classification")
	_expect(bool(result.get("has_bounded_overlap", false)), "coincident interval is checked against finite tangent stations and search disk")


func _test_coincident_but_finite_paths_disjoint() -> void:
	var curve := _make_cubic(
		Vector3(-10.0, 0.0, 0.0),
		Vector3(-10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0 / 3.0, 0.0, 0.0),
		Vector3(10.0, 0.0, 0.0))
	var tangent: Dictionary = _line(Vector3(50.0, 0.0, 0.0), Vector3.RIGHT, 0.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, tangent, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "disjoint coincident-path query is valid")
	_expect(not bool(result.get("has_intersections", true)), "coincident but disjoint finite paths do not overlap")
	_expect(str(result.get("status", "")) == "coincident_but_disjoint", "finite coincident-path disjointness is explicit")


func _test_invalid_inputs() -> void:
	var curve := _make_cubic(
		Vector3.ZERO,
		Vector3(1.0, 0.0, 0.0),
		Vector3(2.0, 0.0, 0.0),
		Vector3(3.0, 0.0, 0.0))
	var valid_line: Dictionary = _line(Vector3.ZERO, Vector3.RIGHT, -5.0, 5.0)
	var vertical_only: Dictionary = _line(Vector3.ZERO, Vector3.UP, -5.0, 5.0)
	var invalid_direction: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, vertical_only, Vector3.ZERO, 10.0)
	_expect(not bool(invalid_direction.get("valid", true)), "vertical-only tangent path is rejected")
	var invalid_span: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 2, 0.0, valid_line, Vector3.ZERO, 10.0)
	_expect(not bool(invalid_span.get("valid", true)), "out-of-range Bezier span is rejected")
	var invalid_parameters: Dictionary = Solver.intersect_bounded_offset_curve_with_line(
		curve, 0, 0.0, valid_line, Vector3.ZERO, 10.0, 0.8, 0.2)
	_expect(not bool(invalid_parameters.get("valid", true)), "reversed curve parameter bounds are rejected")


func _make_cubic(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	curve.add_point(p0, Vector3.ZERO, p1 - p0)
	curve.add_point(p3, p2 - p3, Vector3.ZERO)
	return curve


func _line(
		origin: Vector3,
		direction: Vector3,
		minimum_station: float,
		maximum_station: float,
		identity: String = "test_tangent") -> Dictionary:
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
