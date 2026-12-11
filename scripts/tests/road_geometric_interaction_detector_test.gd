extends SceneTree

const Detector = preload("res://scripts/core/road_geometric_interaction_detector.gd")

var _failures: int = 0
var _segments: Array[RoadSegment] = []


func _initialize() -> void:
	_test_same_level_crossing()
	_test_grade_separated_crossing()
	_test_clearance_threshold()
	_test_near_miss_is_not_a_centerline_crossing()
	_test_curved_intersection_refinement()
	_test_multiple_intersections_on_one_segment()
	_test_multiple_existing_segments_and_deduplication()
	_test_zero_length_existing_segment_is_ignored()
	_test_invalid_candidate()
	_cleanup_segments()

	if _failures == 0:
		print("[road_geometric_interaction_detector] PASS: all tests passed")
		quit(0)
	else:
		push_error("[road_geometric_interaction_detector] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_same_level_crossing() -> void:
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 0.0, -10.0), Vector3(0.0, 0.0, 10.0)), 101)
	var result: Dictionary = Detector.detect_centerline_interactions(candidate, [existing])
	_expect(bool(result.get("valid", false)), "same-level crossing query is valid")
	_expect(int(result.get("candidate_count", -1)) == 1, "one crossing candidate is returned")
	if int(result.get("candidate_count", 0)) != 1:
		return
	var interaction: Dictionary = result["candidates"][0]
	_expect(str(interaction.get("classification", "")) == "same_level_crossing", "same-height crossing is classified as same level")
	_expect(bool(interaction.get("is_junction_candidate", false)), "same-level crossing is a junction candidate")
	var point: Vector3 = interaction["point"]
	_expect(point.distance_to(Vector3.ZERO) < 0.001, "straight crossing is located at the true centre")
	_expect(float(interaction.get("horizontal_residual_m", INF)) < 0.001, "straight crossing refinement residual is negligible")
	_expect(int(interaction.get("existing_segment_uid", -1)) == 101, "crossing retains existing segment identity")


func _test_grade_separated_crossing() -> void:
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 6.0, -10.0), Vector3(0.0, 6.0, 10.0)), 102)
	var result: Dictionary = Detector.detect_centerline_interactions(candidate, [existing])
	_expect(int(result.get("candidate_count", 0)) == 1, "grade-separated projected crossing is retained for diagnostics")
	if int(result.get("candidate_count", 0)) == 1:
		var interaction: Dictionary = result["candidates"][0]
		_expect(str(interaction.get("classification", "")) == "grade_separated_crossing", "six-metre vertical difference is grade separated")
		_expect(not bool(interaction.get("is_junction_candidate", true)), "grade-separated crossing does not form a junction candidate")
		_expect(absf(float(interaction.get("vertical_separation_m", 0.0)) - 6.0) < 0.001, "vertical difference is evaluated at the crossing")


func _test_clearance_threshold() -> void:
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 5.0, -10.0), Vector3(0.0, 5.0, 10.0)), 103)
	var result: Dictionary = Detector.detect_centerline_interactions(candidate, [existing])
	_expect(int(result.get("candidate_count", 0)) == 1, "threshold crossing is detected")
	if int(result.get("candidate_count", 0)) == 1:
		var interaction: Dictionary = result["candidates"][0]
		_expect(bool(interaction.get("is_grade_separated", false)), "exact five-metre clearance is grade separated")

	var below: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 4.99, -10.0), Vector3(0.0, 4.99, 10.0)), 104)
	var below_result: Dictionary = Detector.detect_centerline_interactions(candidate, [below])
	_expect(int(below_result.get("candidate_count", 0)) == 1, "just-below-threshold crossing is detected")
	if int(below_result.get("candidate_count", 0)) == 1:
		_expect(bool(below_result["candidates"][0].get("is_junction_candidate", false)), "4.99-metre clearance remains a same-level junction candidate")


func _test_near_miss_is_not_a_centerline_crossing() -> void:
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 4.0), Vector3(10.0, 0.0, 4.0)), 105)
	var result: Dictionary = Detector.detect_centerline_interactions(candidate, [existing])
	_expect(bool(result.get("valid", false)), "parallel near-miss query is valid")
	_expect(int(result.get("candidate_count", -1)) == 0, "parallel near miss is not misreported as a centreline intersection")


func _test_curved_intersection_refinement() -> void:
	var candidate: Curve3D = _make_cubic(
		Vector3(-8.0, 0.0, -5.0),
		Vector3(-4.0, 0.0, 5.0),
		Vector3(4.0, 0.0, -5.0),
		Vector3(8.0, 0.0, 5.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 0.0, -10.0), Vector3(0.0, 0.0, 10.0)), 106)
	var result: Dictionary = Detector.detect_centerline_interactions(candidate, [existing])
	_expect(int(result.get("candidate_count", 0)) >= 1, "curved Bezier crossing is found")
	if int(result.get("candidate_count", 0)) > 0:
		var closest: Dictionary = result["candidates"][0]
		var point: Vector3 = closest["point"]
		_expect(point.length() < 0.05, "curved crossing is refined from the coarse polyline estimate")
		_expect(float(closest.get("horizontal_residual_m", INF)) <= 0.05, "curved crossing meets the residual tolerance")
		_expect(int(closest.get("candidate_span_index", -1)) == 0, "crossing reports its source Bezier span")


func _test_multiple_intersections_on_one_segment() -> void:
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing_curve := Curve3D.new()
	existing_curve.add_point(Vector3(-8.0, 0.0, -5.0))
	existing_curve.add_point(Vector3(-3.0, 0.0, 5.0))
	existing_curve.add_point(Vector3(3.0, 0.0, -5.0))
	existing_curve.add_point(Vector3(8.0, 0.0, 5.0))
	var existing: RoadSegment = _make_segment(existing_curve, 110)
	var result: Dictionary = Detector.detect_centerline_interactions(candidate, [existing])
	_expect(int(result.get("candidate_count", 0)) == 3, "all three distinct crossings on one multi-span segment are retained")
	if int(result.get("candidate_count", 0)) == 3:
		var crossings: Array = result["candidates"]
		var first_point: Vector3 = crossings[0]["point"]
		var middle_point: Vector3 = crossings[1]["point"]
		var last_point: Vector3 = crossings[2]["point"]
		_expect(first_point.x < middle_point.x and middle_point.x < last_point.x, "multiple crossings preserve order along the candidate path")


func _test_multiple_existing_segments_and_deduplication() -> void:
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var first: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-3.0, 0.0, -10.0), Vector3(-3.0, 0.0, 10.0)), 107)
	var second: RoadSegment = _make_segment(_make_line_curve(
		Vector3(4.0, 0.0, -10.0), Vector3(4.0, 0.0, 10.0)), 108)
	var result: Dictionary = Detector.detect_centerline_interactions(
		candidate, [first, second, first])
	_expect(int(result.get("candidate_count", -1)) == 2, "multiple road crossings are retained and duplicate segment inputs are ignored")
	if int(result.get("candidate_count", 0)) == 2:
		var candidates: Array = result["candidates"]
		var first_distance: float = float(candidates[0]["candidate_distance_m"])
		var second_distance: float = float(candidates[1]["candidate_distance_m"])
		_expect(first_distance < second_distance, "crossing candidates are sorted along the proposed road")


func _test_zero_length_existing_segment_is_ignored() -> void:
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var degenerate_curve := Curve3D.new()
	degenerate_curve.add_point(Vector3(0.0, 0.0, 0.0))
	degenerate_curve.add_point(Vector3(0.0, 0.0, 0.0))
	var degenerate_segment: RoadSegment = _make_segment(degenerate_curve, 109)
	var result: Dictionary = Detector.detect_centerline_interactions(candidate, [degenerate_segment])
	_expect(bool(result.get("valid", false)), "query remains valid with a degenerate existing segment")
	_expect(int(result.get("candidate_count", -1)) == 0, "zero-length existing segment is not a crossing candidate")
	_expect(int(result.get("invalid_segments", 0)) == 1, "zero-length existing segment is reported as invalid")


func _test_invalid_candidate() -> void:
	var invalid_curve := Curve3D.new()
	var result: Dictionary = Detector.detect_centerline_interactions(invalid_curve, [])
	_expect(not bool(result.get("valid", true)), "curve with fewer than two points is rejected")
	_expect(str(result.get("reason", "")) == "candidate_curve_is_invalid", "invalid candidate reports a stable reason")


func _make_segment(curve: Curve3D, uid: int) -> RoadSegment:
	var segment := RoadSegment.new()
	segment.uid = uid
	segment.curve = curve
	_segments.append(segment)
	return segment


func _make_line_curve(start: Vector3, finish: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	var delta: Vector3 = finish - start
	curve.add_point(start, Vector3.ZERO, delta / 3.0)
	curve.add_point(finish, -delta / 3.0, Vector3.ZERO)
	return curve


func _make_cubic(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	curve.add_point(p0, Vector3.ZERO, p1 - p0)
	curve.add_point(p3, p2 - p3, Vector3.ZERO)
	return curve


func _cleanup_segments() -> void:
	for segment in _segments:
		if is_instance_valid(segment):
			segment.curve = null
			segment.free()
	_segments.clear()


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
