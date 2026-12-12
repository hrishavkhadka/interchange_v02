extends SceneTree

const Solver = preload("res://scripts/core/bounded_geometry_intersections.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_straight_crossing()
	_test_positive_offset_is_used_for_intersection()
	_test_multiple_intersections()
	_test_tangent_contact_without_sign_change()
	_test_near_tangent_pair_preserves_two_roots()
	_test_near_miss_is_not_promoted()
	_test_near_parallel_offsets_do_not_create_intersections()
	_test_coincident_full_span()
	_test_partial_coincident_interval()
	_test_grade_separated_coincident_interval()
	_test_curve_parameter_bounds()
	_test_search_radius()
	_test_elevation_diagnostic()
	_test_invalid_inputs()

	if _failures == 0:
		print("[bounded_offset_curve_curve_intersections] PASS: all tests passed")
		quit(0)
	else:
		push_error("[bounded_offset_curve_curve_intersections] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_straight_crossing() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var curve_b := _make_vertical(0.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _intersect(curve_a, 0.0, curve_b, 0.0, Vector3.ZERO, 5.0)
	_expect(bool(result.get("valid", false)), "straight curve/curve query is valid")
	_expect(bool(result.get("has_intersections", false)), "two crossing offset spans intersect")
	if bool(result.get("has_intersections", false)):
		var intersections: Array = result["intersections"]
		_expect(intersections.size() == 1, "straight crossing returns exactly one result")
		if intersections.size() == 1:
			var candidate: Dictionary = intersections[0]
			var intersection_xz: Vector2 = candidate["point_xz"]
			_expect(intersection_xz.length() < 0.0001, "straight crossing is located at the origin")
			_expect(absf(float(candidate["t_a"]) - 0.5) < 0.0001, "curve A parameter is correct")
			_expect(absf(float(candidate["t_b"]) - 0.5) < 0.0001, "curve B parameter is correct")
			_expect(bool(candidate["is_actual_intersection"]), "result is explicitly an actual intersection")


func _test_positive_offset_is_used_for_intersection() -> void:
	var horizontal := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var vertical := _make_vertical(0.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _intersect(horizontal, 2.0, vertical, 0.0, Vector3(0.0, 0.0, 2.0), 5.0)
	_expect(bool(result.get("has_intersections", false)), "positive lateral offset is included in curve/curve calculation")
	if bool(result.get("has_intersections", false)):
		var candidate: Dictionary = result["intersections"][0]
		var position_a: Vector3 = candidate["curve_position_a"]
		_expect(absf(position_a.z - 2.0) < 0.0001, "offset curve position follows the Step 1 right-normal convention")


func _test_multiple_intersections() -> void:
	var s_curve := _make_cubic(
		Vector3(0.0, 0.0, -2.0),
		Vector3(3.0, 0.0, 4.0),
		Vector3(7.0, 0.0, -4.0),
		Vector3(10.0, 0.0, 2.0))
	var baseline := _make_horizontal(0.0, 0.0, -1.0, 11.0)
	var result: Dictionary = _intersect(
		s_curve, 0.0, baseline, 0.0, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "multiple-intersection query is valid")
	_expect(bool(result.get("has_intersections", false)), "S-shaped offset curve intersects baseline")
	if bool(result.get("has_intersections", false)):
		var intersections: Array = result["intersections"]
		_expect(intersections.size() == 3, "all three distinct curve/curve intersections are returned")
		if intersections.size() == 3:
			_expect(absf(float(intersections[0]["t_a"]) - 0.172673) < 0.0005, "first intersection is ordered by curve A parameter")
			_expect(absf(float(intersections[1]["t_a"]) - 0.5) < 0.0005, "middle intersection is preserved")
			_expect(absf(float(intersections[2]["t_a"]) - 0.827327) < 0.0005, "last intersection is preserved")


func _test_tangent_contact_without_sign_change() -> void:
	# z(t) = (t - 0.463)^2. The curve touches the baseline but does not cross it.
	var tangent_curve := _make_cubic(
		Vector3(0.0, 0.0, 0.214369),
		Vector3(10.0 / 3.0, 0.0, -0.09429766666666667),
		Vector3(20.0 / 3.0, 0.0, -0.06963100000000005),
		Vector3(10.0, 0.0, 0.2883689999999999))
	var baseline := _make_horizontal(0.0, 0.0, -1.0, 11.0)
	var result: Dictionary = _intersect(
		tangent_curve, 0.0, baseline, 0.0, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "tangent curve/curve query is valid")
	_expect(bool(result.get("has_intersections", false)), "even-multiplicity curve/curve contact is detected")
	_expect(int(result.get("chord_crossing_candidate_pair_count", -1)) == 0,
			"tangent contact is not misclassified as a chord crossing")
	if bool(result.get("has_intersections", false)):
		var intersections: Array = result["intersections"]
		_expect(intersections.size() == 1, "tangent curve contact is returned once")
		if not intersections.is_empty():
			_expect(absf(float(intersections[0]["t_a"]) - 0.463) < 0.0005, "curve/curve tangency parameter is accurate")
			_expect(bool(intersections[0].get("is_tangent_contact", false)),
					"isolated non-crossing contact is classified as a tangency")
			_expect(not bool(intersections[0].get("chord_crossing_seed", true)),
					"tangent result retains non-crossing chord seed provenance")
	_expect(int(result.get("tangent_contact_merge_count", 0)) > 0,
			"duplicate tangent candidates from adjacent chord cells are merged")


func _test_near_tangent_pair_preserves_two_roots() -> void:
	# z(t) = (t - 0.45)(t - 0.475). The close roots are both genuine
	# crossings, not one tangent contact after numerical coalescing.
	var close_root_curve := _make_cubic(
		Vector3(0.0, 0.0, 0.21375),
		Vector3(10.0 / 3.0, 0.0, -0.09458333333333333),
		Vector3(20.0 / 3.0, 0.0, -0.06958333333333333),
		Vector3(10.0, 0.0, 0.28875))
	var baseline := _make_horizontal(0.0, 0.0, -1.0, 11.0)
	var result: Dictionary = _intersect(
		close_root_curve, 0.0, baseline, 0.0, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "near-tangent two-root query is valid")
	_expect(bool(result.get("has_intersections", false)), "near-tangent curve crosses baseline twice")
	_expect(int(result.get("chord_crossing_candidate_pair_count", 0)) >= 2,
			"both close crossings retain separate finite-chord root seeds")
	if bool(result.get("has_intersections", false)):
		var intersections: Array = result["intersections"]
		_expect(intersections.size() == 2, "two close genuine intersections are not collapsed into one tangency")
		if intersections.size() == 2:
			_expect(absf(float(intersections[0]["t_a"]) - 0.45) < 0.0005, "first close root parameter is retained")
			_expect(absf(float(intersections[1]["t_a"]) - 0.475) < 0.0005, "second close root parameter is retained")
			_expect(not bool(intersections[0].get("is_tangent_contact", true)) \
					and not bool(intersections[1].get("is_tangent_contact", true)),
					"genuine chord-crossing roots are not classified as tangencies")
			_expect(bool(intersections[0].get("chord_crossing_seed", false)) \
					and bool(intersections[1].get("chord_crossing_seed", false)),
					"genuine roots retain their independent chord-crossing evidence")
			_expect(int(intersections[0].get("nearby_chord_crossing_seed_count", 0)) > 0 \
					and int(intersections[1].get("nearby_chord_crossing_seed_count", 0)) > 0,
					"each close root is associated only with its nearby crossing-chord seed")
			var classification_threshold: float = float(result.get(
				"tangent_classification_sine_threshold", INF))
			_expect(float(intersections[0].get("tangent_sine", 0.0)) > classification_threshold \
					and float(intersections[1].get("tangent_sine", 0.0)) > classification_threshold,
					"shallow crossing angles remain above the strict tangency classification threshold")


func _test_near_miss_is_not_promoted() -> void:
	var near_miss := _make_cubic(
		Vector3(0.0, 0.0, 0.214869),
		Vector3(10.0 / 3.0, 0.0, -0.09379766666666667),
		Vector3(20.0 / 3.0, 0.0, -0.06913100000000005),
		Vector3(10.0, 0.0, 0.2888689999999999))
	var baseline := _make_horizontal(0.0, 0.0, -1.0, 11.0)
	var result: Dictionary = _intersect(
		near_miss, 0.0, baseline, 0.0, Vector3(5.0, 0.0, 0.0), 10.0)
	_expect(bool(result.get("valid", false)), "near-miss curve/curve query is valid")
	_expect(not bool(result.get("has_intersections", true)), "0.5 mm curve/curve near miss is rejected")
	_expect(str(result.get("status", "")) != "coincident_or_overlapping_interval", "near miss is not classified as coincident")


func _test_near_parallel_offsets_do_not_create_intersections() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var curve_b := _make_horizontal(0.02, 0.0, -10.0, 10.0)
	var result: Dictionary = _intersect(
		curve_a, 0.0, curve_b, 0.0, Vector3.ZERO, 15.0,
		{"candidate_proximity_m": 0.05})
	_expect(bool(result.get("valid", false)), "near-parallel curve query is valid")
	_expect(not bool(result.get("has_intersections", true)), "parallel offset curves do not receive a fabricated intersection")
	_expect(str(result.get("status", "")) != "coincident_or_overlapping_interval", "separated parallel curves are not called coincident")


func _test_coincident_full_span() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var curve_b := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _intersect(curve_a, 0.0, curve_b, 0.0, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "coincident full-span query is valid")
	_expect(not bool(result.get("has_intersections", true)), "coincident intervals do not emit arbitrary isolated intersections")
	_expect(str(result.get("status", "")) == "coincident_or_overlapping_interval", "coincident interval has an explicit status")
	_expect(bool(result.get("has_bounded_overlap", false)), "coincident interval is checked against the bounded search region")


func _test_partial_coincident_interval() -> void:
	var curve_a := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var curve_b := _make_horizontal(0.0, 0.0, -5.0, 15.0)
	var result: Dictionary = _intersect(curve_a, 0.0, curve_b, 0.0, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "partial coincident interval query is valid")
	_expect(str(result.get("status", "")) == "coincident_or_overlapping_interval", "partial shared curve interval is classified as coincident")
	if result.has("coincident_interval"):
		_expect(int(result["coincident_interval"].get("sample_run_count", 0)) >= 3, "partial coincident interval retains its source range")


func _test_grade_separated_coincident_interval() -> void:
	var lower := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var upper := _make_horizontal(0.0, 6.0, -10.0, 10.0)
	var result: Dictionary = _intersect(lower, 0.0, upper, 0.0, Vector3.ZERO, 15.0)
	_expect(bool(result.get("valid", false)), "grade-separated coincident projection query is valid")
	_expect(str(result.get("status", "")) == "coincident_or_overlapping_interval", "grade-separated projected span retains coincident classification")
	_expect(bool(result.get("is_grade_separated", false)), "coincident interval reports grade separation")
	_expect(absf(float(result.get("minimum_vertical_separation_m", 0.0)) - 6.0) < 0.0001, "coincident interval retains vertical separation")


func _test_curve_parameter_bounds() -> void:
	var horizontal := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var vertical := _make_vertical(0.0, 0.0, -10.0, 10.0)
	var result: Dictionary = Solver.intersect_bounded_offset_curves(
		horizontal, 0, 0.0, vertical, 0, 0.0,
		Vector3.ZERO, 5.0, 0.75, 1.0, 0.0, 1.0)
	_expect(bool(result.get("valid", false)), "bounded parameter query is valid")
	_expect(not bool(result.get("has_intersections", true)), "intersection outside either parameter range is rejected")


func _test_search_radius() -> void:
	var horizontal := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var vertical := _make_vertical(0.0, 0.0, -10.0, 10.0)
	var result: Dictionary = _intersect(
		horizontal, 0.0, vertical, 0.0, Vector3(20.0, 0.0, 0.0), 2.0)
	_expect(bool(result.get("valid", false)), "search-radius query is valid")
	_expect(not bool(result.get("has_intersections", true)), "intersection outside maximum radius is rejected")
	_expect(str(result.get("status", "")) == "all_candidates_rejected", "out-of-radius root is reported diagnostically")


func _test_elevation_diagnostic() -> void:
	var horizontal := _make_horizontal(0.0, 0.0, -10.0, 10.0)
	var elevated_vertical := _make_vertical(0.0, 3.0, -10.0, 10.0)
	var result: Dictionary = _intersect(
		horizontal, 0.0, elevated_vertical, 0.0, Vector3.ZERO, 5.0)
	_expect(bool(result.get("has_intersections", false)), "projected crossing is still reported at different elevations")
	if bool(result.get("has_intersections", false)):
		var candidate: Dictionary = result["intersections"][0]
		_expect(absf(float(candidate["vertical_separation_m"]) - 3.0) < 0.0001, "vertical separation is measured at the crossing")
		_expect(bool(candidate["elevation_compatible"]), "three-metre separation is within default tolerance")


func _test_invalid_inputs() -> void:
	var valid := _make_horizontal(0.0, 0.0, -5.0, 5.0)
	var vertical := _make_vertical(0.0, 0.0, -5.0, 5.0)
	var null_curve: Dictionary = Solver.intersect_bounded_offset_curves(
		null, 0, 0.0, vertical, 0, 0.0, Vector3.ZERO, 5.0)
	_expect(not bool(null_curve.get("valid", true)), "null source curve is rejected")
	var invalid_span: Dictionary = Solver.intersect_bounded_offset_curves(
		valid, 2, 0.0, vertical, 0, 0.0, Vector3.ZERO, 5.0)
	_expect(not bool(invalid_span.get("valid", true)), "invalid Bezier span index is rejected")
	var reversed_bounds: Dictionary = Solver.intersect_bounded_offset_curves(
		valid, 0, 0.0, vertical, 0, 0.0, Vector3.ZERO, 5.0,
		0.8, 0.2, 0.0, 1.0)
	_expect(not bool(reversed_bounds.get("valid", true)), "reversed curve parameter bounds are rejected")


func _intersect(
		curve_a: Curve3D,
		offset_a: float,
		curve_b: Curve3D,
		offset_b: float,
		search_center: Vector3,
		radius: float,
		options: Dictionary = {}) -> Dictionary:
	return Solver.intersect_bounded_offset_curves(
		curve_a, 0, offset_a, curve_b, 0, offset_b,
		search_center, radius, 0.0, 1.0, 0.0, 1.0, options)


func _make_horizontal(z: float, y: float, x_min: float, x_max: float) -> Curve3D:
	var length: float = x_max - x_min
	return _make_cubic(
		Vector3(x_min, y, z),
		Vector3(x_min + length / 3.0, y, z),
		Vector3(x_min + 2.0 * length / 3.0, y, z),
		Vector3(x_max, y, z))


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
