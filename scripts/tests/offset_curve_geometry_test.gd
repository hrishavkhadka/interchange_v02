extends SceneTree

const OffsetGeometry = preload("res://scripts/core/offset_curve_geometry.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_straight_offset_position_and_sign()
	_test_zero_offset_matches_centerline()
	_test_span_endpoints()
	_test_curved_offset_derivative()
	_test_invalid_horizontal_tangent()

	if _failures == 0:
		print("[offset_curve_geometry] PASS: all tests passed")
		quit(0)
	else:
		push_error("[offset_curve_geometry] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_straight_offset_position_and_sign() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.0),
		Vector3(0.0, 0.0, -10.0 / 3.0),
		Vector3(0.0, 0.0, -20.0 / 3.0),
		Vector3(0.0, 0.0, -10.0))
	var positive: Dictionary = OffsetGeometry.evaluate(curve, 0, 0.4, 2.5)
	var negative: Dictionary = OffsetGeometry.evaluate(curve, 0, 0.4, -2.5)

	_expect(bool(positive.get("valid", false)), "positive straight offset is valid")
	_expect(bool(negative.get("valid", false)), "negative straight offset is valid")
	if bool(positive.get("valid", false)):
		var expected_positive := Vector3(2.5, 0.0, -4.0)
		var positive_position: Vector3 = positive["position"]
		var positive_tangent: Vector3 = positive["tangent"]
		_expect(
			positive_position.distance_to(expected_positive) < 0.0001,
			"positive offset follows LaneBuilder right-side convention")
		_expect(
			positive_tangent.distance_to(Vector3(0.0, 0.0, -1.0)) < 0.0001,
			"straight offset tangent matches forward road direction")
	if bool(negative.get("valid", false)):
		var expected_negative := Vector3(-2.5, 0.0, -4.0)
		var negative_position: Vector3 = negative["position"]
		_expect(
			negative_position.distance_to(expected_negative) < 0.0001,
			"negative offset is on the opposite side")


func _test_zero_offset_matches_centerline() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 1.0, 0.0),
		Vector3(3.0, 2.0, -1.0),
		Vector3(7.0, 3.0, -8.0),
		Vector3(10.0, 4.0, -6.0))
	var result: Dictionary = OffsetGeometry.evaluate(curve, 0, 0.37, 0.0)
	_expect(bool(result.get("valid", false)), "zero-offset curved evaluation is valid")
	if bool(result.get("valid", false)):
		var center: Vector3 = result["center_position"]
		var offset_position: Vector3 = result["position"]
		_expect(center.distance_to(offset_position) < 0.00001, "zero offset equals centreline position")


func _test_span_endpoints() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.0),
		Vector3(0.0, 0.0, -10.0 / 3.0),
		Vector3(0.0, 0.0, -20.0 / 3.0),
		Vector3(0.0, 0.0, -10.0))
	var at_start: Dictionary = OffsetGeometry.evaluate(curve, 0, 0.0, 1.0)
	var at_end: Dictionary = OffsetGeometry.evaluate(curve, 0, 1.0, 1.0)
	_expect(bool(at_start.get("valid", false)), "offset evaluation at t = 0 is valid")
	_expect(bool(at_end.get("valid", false)), "offset evaluation at t = 1 is valid")
	if bool(at_start.get("valid", false)):
		var start_position: Vector3 = at_start["position"]
		_expect(start_position.distance_to(Vector3(1.0, 0.0, 0.0)) < 0.0001, "start endpoint offset is correct")
	if bool(at_end.get("valid", false)):
		var end_position: Vector3 = at_end["position"]
		_expect(end_position.distance_to(Vector3(1.0, 0.0, -10.0)) < 0.0001, "end endpoint offset is correct")


func _test_curved_offset_derivative() -> void:
	var curve := _make_cubic(
		Vector3(0.0, 0.0, 0.0),
		Vector3(3.0, 0.0, -1.0),
		Vector3(7.0, 0.0, -8.0),
		Vector3(10.0, 0.0, -6.0))
	var t: float = 0.41
	var offset: float = 2.0
	var result: Dictionary = OffsetGeometry.evaluate(curve, 0, t, offset)
	_expect(bool(result.get("valid", false)), "curved offset evaluation is valid")
	if not bool(result.get("valid", false)):
		return

	var h: float = 0.0001
	var before: Dictionary = OffsetGeometry.evaluate(curve, 0, t - h, offset)
	var after: Dictionary = OffsetGeometry.evaluate(curve, 0, t + h, offset)
	if not bool(before.get("valid", false)) or not bool(after.get("valid", false)):
		_expect(false, "finite-difference samples are valid")
		return
	var before_position: Vector3 = before["position"]
	var after_position: Vector3 = after["position"]
	var numerical_derivative: Vector3 = (after_position - before_position) / (2.0 * h)
	var analytic_derivative: Vector3 = result["derivative"]
	var relative_error: float = (
		(numerical_derivative - analytic_derivative).length()
		/ maxf(1.0, analytic_derivative.length()))
	_expect(relative_error < 0.0005, "analytic offset derivative matches finite differences")


func _test_invalid_horizontal_tangent() -> void:
	var curve := _make_cubic(
		Vector3(2.0, 0.0, 3.0),
		Vector3(2.0, 2.0, 3.0),
		Vector3(2.0, 4.0, 3.0),
		Vector3(2.0, 6.0, 3.0))
	var result: Dictionary = OffsetGeometry.evaluate(curve, 0, 0.5, 3.0)
	_expect(not bool(result.get("valid", false)), "vertical-only span reports a degenerate horizontal tangent")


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
