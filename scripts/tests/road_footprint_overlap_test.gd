extends SceneTree

const Detector = preload("res://scripts/core/road_geometric_interaction_detector.gd")

var _failures: int = 0
var _segments: Array[RoadSegment] = []


func _initialize() -> void:
	_test_parallel_offset_overlap_without_centerline_crossing()
	_test_perpendicular_same_level_overlap()
	_test_grade_separated_overlap()
	_test_exact_grade_clearance_threshold()
	_test_mixed_elevation_overlap()
	_test_close_parallel_near_miss()
	_test_boundary_touch_and_sliver_filter()
	_test_duplicate_and_invalid_segments()
	_test_invalid_candidate_inputs()
	_test_detection_is_read_only()
	_cleanup_segments()

	if _failures == 0:
		print("[road_footprint_overlap] PASS: all tests passed")
		quit(0)
	else:
		push_error("[road_footprint_overlap] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_parallel_offset_overlap_without_centerline_crossing() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 4.0), Vector3(10.0, 0.0, 4.0)), 201, road_type)
	var centerline_result: Dictionary = Detector.detect_centerline_interactions(candidate, [existing])
	_expect(int(centerline_result.get("candidate_count", -1)) == 0,
		"parallel offset roads do not create a centreline crossing")

	var result: Dictionary = Detector.detect_footprint_overlaps(candidate, road_type, [existing])
	_expect(bool(result.get("valid", false)), "parallel offset footprint query is valid")
	_expect(int(result.get("candidate_count", -1)) == 1,
		"overlapping parallel road footprints produce one candidate")
	if int(result.get("candidate_count", 0)) == 1:
		var overlap: Dictionary = result["candidates"][0]
		_expect(str(overlap.get("classification", "")) == "same_level_footprint_overlap",
			"parallel offset overlap is classified as same level")
		_expect(bool(overlap.get("is_junction_candidate", false)),
			"same-level parallel overlap is a junction candidate")
		_expect(float(overlap.get("overlap_area_m2", 0.0)) > 35.0,
			"parallel overlap retains its physical intersection area")
		_expect(int(overlap.get("height_sample_count", 0)) > 0,
			"parallel overlap elevation is evaluated at interior samples")


func _test_perpendicular_same_level_overlap() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 0.0, -10.0), Vector3(0.0, 0.0, 10.0)), 202, road_type)
	var result: Dictionary = Detector.detect_footprint_overlaps(candidate, road_type, [existing])
	_expect(int(result.get("candidate_count", -1)) == 1,
		"perpendicular roads produce one physical overlap region")
	if int(result.get("candidate_count", 0)) == 1:
		var overlap: Dictionary = result["candidates"][0]
		_expect(bool(overlap.get("is_junction_candidate", false)),
			"perpendicular same-level overlap is a junction candidate")
		_expect(float(overlap.get("overlap_area_m2", 0.0)) > 30.0,
			"perpendicular overlap area represents the road-width intersection")


func _test_grade_separated_overlap() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 6.0, -10.0), Vector3(0.0, 6.0, 10.0)), 203, road_type)
	var result: Dictionary = Detector.detect_footprint_overlaps(candidate, road_type, [existing])
	_expect(int(result.get("candidate_count", 0)) == 1,
		"top-down overlap is retained even when roads are grade separated")
	if int(result.get("candidate_count", 0)) == 1:
		var overlap: Dictionary = result["candidates"][0]
		_expect(str(overlap.get("classification", "")) == "grade_separated_footprint_overlap",
			"six-metre overlap is classified as grade separated")
		_expect(not bool(overlap.get("is_junction_candidate", true)),
			"grade-separated footprint overlap is not a junction candidate")
		_expect(absf(float(overlap.get("minimum_vertical_separation_m", 0.0)) - 6.0) < 0.01,
			"vertical separation is measured within the overlap region")


func _test_exact_grade_clearance_threshold() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(0.0, 5.0, -10.0), Vector3(0.0, 5.0, 10.0)), 204, road_type)
	var result: Dictionary = Detector.detect_footprint_overlaps(candidate, road_type, [existing])
	_expect(int(result.get("candidate_count", 0)) == 1,
		"five-metre grade-threshold overlap is retained")
	if int(result.get("candidate_count", 0)) == 1:
		_expect(bool(result["candidates"][0].get("is_grade_separated", false)),
			"exact five-metre separation is grade separated")


func _test_mixed_elevation_overlap() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 10.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 4.0), Vector3(10.0, 0.0, 4.0)), 205, road_type)
	var result: Dictionary = Detector.detect_footprint_overlaps(candidate, road_type, [existing])
	_expect(int(result.get("candidate_count", 0)) == 1,
		"overlap along a sloped approach is retained")
	if int(result.get("candidate_count", 0)) == 1:
		var overlap: Dictionary = result["candidates"][0]
		_expect(str(overlap.get("classification", "")) == "mixed_elevation_footprint_overlap",
			"overlap containing both clearance classes is identified as mixed")
		_expect(bool(overlap.get("is_junction_candidate", false)),
			"mixed overlap remains a candidate where some area is below clearance")
		_expect(int(overlap.get("same_level_sample_count", 0)) > 0,
			"mixed overlap records same-level interior samples")
		_expect(int(overlap.get("grade_separated_sample_count", 0)) > 0,
			"mixed overlap records grade-separated interior samples")


func _test_close_parallel_near_miss() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 6.2), Vector3(10.0, 0.0, 6.2)), 206, road_type)
	var result: Dictionary = Detector.detect_footprint_overlaps(candidate, road_type, [existing])
	_expect(bool(result.get("valid", false)), "parallel near-miss query is valid")
	_expect(int(result.get("candidate_count", -1)) == 0,
		"parallel roads with a positive footprint gap do not overlap")


func _test_boundary_touch_and_sliver_filter() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var touching: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 6.0), Vector3(10.0, 0.0, 6.0)), 207, road_type)
	var touching_result: Dictionary = Detector.detect_footprint_overlaps(
		candidate, road_type, [touching])
	_expect(int(touching_result.get("candidate_count", -1)) == 0,
		"boundary-only contact does not form a footprint-overlap candidate")

	var sliver: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 5.99), Vector3(10.0, 0.0, 5.99)), 208, road_type)
	var sliver_result: Dictionary = Detector.detect_footprint_overlaps(
		candidate, road_type, [sliver])
	_expect(int(sliver_result.get("candidate_count", -1)) == 0,
		"sub-threshold numerical overlap sliver is ignored")
	_expect(int(sliver_result.get("ignored_slivers", 0)) > 0,
		"ignored overlap slivers are counted for diagnostics")

	var meaningful: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 5.9), Vector3(10.0, 0.0, 5.9)), 209, road_type)
	var meaningful_result: Dictionary = Detector.detect_footprint_overlaps(
		candidate, road_type, [meaningful])
	_expect(int(meaningful_result.get("candidate_count", 0)) == 1,
		"overlap larger than the configured area threshold is retained")

	var long_sliver: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-250.0, 0.0, 5.99), Vector3(250.0, 0.0, 5.99)), 212, road_type)
	var long_candidate: Curve3D = _make_line_curve(
		Vector3(-250.0, 0.0, 0.0), Vector3(250.0, 0.0, 0.0))
	var long_sliver_result: Dictionary = Detector.detect_footprint_overlaps(
		long_candidate, road_type, [long_sliver])
	_expect(int(long_sliver_result.get("candidate_count", -1)) == 0,
		"long near-boundary overlap is rejected by effective-thickness filtering")
	_expect(int(long_sliver_result.get("ignored_slivers", 0)) > 0,
		"effective-thickness rejection is reported as an ignored sliver")


func _test_duplicate_and_invalid_segments() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing: RoadSegment = _make_segment(_make_line_curve(
		Vector3(-10.0, 0.0, 4.0), Vector3(10.0, 0.0, 4.0)), 210, road_type)
	var invalid := RoadSegment.new()
	_segments.append(invalid)
	var result: Dictionary = Detector.detect_footprint_overlaps(
		candidate, road_type, [existing, existing, invalid])
	_expect(int(result.get("candidate_count", 0)) == 1,
		"duplicate segment inputs do not duplicate overlap candidates")
	_expect(int(result.get("duplicate_segments", 0)) == 1,
		"duplicate segment input is reported")
	_expect(int(result.get("invalid_segments", 0)) == 1,
		"existing segment without a road profile is reported as invalid")


func _test_invalid_candidate_inputs() -> void:
	var invalid_curve := Curve3D.new()
	var road_type: RoadType = _make_road_type(6.0)
	var invalid_curve_result: Dictionary = Detector.detect_footprint_overlaps(
		invalid_curve, road_type, [])
	_expect(not bool(invalid_curve_result.get("valid", true)),
		"curve with fewer than two points is rejected")
	_expect(str(invalid_curve_result.get("reason", "")) == "candidate_curve_is_invalid",
		"invalid curve reports a stable reason")

	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var invalid_type: RoadType = _make_road_type(0.0)
	var invalid_type_result: Dictionary = Detector.detect_footprint_overlaps(
		candidate, invalid_type, [])
	_expect(not bool(invalid_type_result.get("valid", true)),
		"zero-width road profile is rejected")
	_expect(str(invalid_type_result.get("reason", "")) == "candidate_road_type_is_invalid",
		"invalid road profile reports a stable reason")


func _test_detection_is_read_only() -> void:
	var road_type: RoadType = _make_road_type(6.0)
	var candidate: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 0.0), Vector3(10.0, 0.0, 0.0))
	var existing_curve: Curve3D = _make_line_curve(
		Vector3(-10.0, 0.0, 4.0), Vector3(10.0, 0.0, 4.0))
	var existing: RoadSegment = _make_segment(existing_curve, 211, road_type)
	var candidate_point_count: int = candidate.point_count
	var existing_point_count: int = existing_curve.point_count
	var original_start: Vector3 = existing_curve.get_point_position(0)
	var original_uid: int = existing.uid
	var result: Dictionary = Detector.detect_footprint_overlaps(candidate, road_type, [existing])
	_expect(bool(result.get("read_only", false)), "footprint detector declares read-only behavior")
	_expect(candidate.point_count == candidate_point_count,
		"candidate curve control points are unchanged")
	_expect(existing_curve.point_count == existing_point_count,
		"existing curve control points are unchanged")
	_expect(existing_curve.get_point_position(0).is_equal_approx(original_start),
		"existing curve positions are unchanged")
	_expect(existing.uid == original_uid,
		"existing segment identity is unchanged")
	var cached_footprint: PackedVector2Array = existing.get_cached_footprint_xz()
	var shared_footprint: PackedVector2Array = RoadSegment.build_footprint_xz(
		existing_curve, road_type.total_width(), 2.0)
	_expect(cached_footprint.size() == shared_footprint.size(),
		"cached and proposed-road footprint builders use the same cross-sections")
	if cached_footprint.size() == shared_footprint.size():
		var footprints_match: bool = true
		for point_index in range(cached_footprint.size()):
			if not cached_footprint[point_index].is_equal_approx(shared_footprint[point_index]):
				footprints_match = false
				break
		_expect(footprints_match,
			"cached and proposed-road footprint coordinates match exactly")


func _make_road_type(width: float) -> RoadType:
	var road_type := RoadType.new()
	road_type.id = "test_%0.2f" % width
	road_type.lane_layout_string = "FB"
	road_type.lane_width = width * 0.5
	return road_type


func _make_segment(curve: Curve3D, uid: int, road_type: RoadType) -> RoadSegment:
	var segment := RoadSegment.new()
	segment.uid = uid
	segment.road_type = road_type
	segment.curve = curve
	_segments.append(segment)
	return segment


func _make_line_curve(start: Vector3, finish: Vector3) -> Curve3D:
	var curve := Curve3D.new()
	var delta: Vector3 = finish - start
	curve.add_point(start, Vector3.ZERO, delta / 3.0)
	curve.add_point(finish, -delta / 3.0, Vector3.ZERO)
	return curve


func _cleanup_segments() -> void:
	for segment in _segments:
		if is_instance_valid(segment):
			segment.curve = null
			segment.road_type = null
			segment.free()
	_segments.clear()


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)
