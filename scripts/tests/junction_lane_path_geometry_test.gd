extends SceneTree

const LanePathGeometry = preload("res://scripts/core/junction_lane_path_geometry.gd")
const OffsetGeometry = preload("res://scripts/core/offset_curve_geometry.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")
const CurveMathScript = preload("res://scripts/core/curve_math.gd")

var _failures: int = 0
var _segments: Array[RoadSegment] = []
var _curves: Array[Curve3D] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_forward_path_preserves_native_span_order_and_offsets()
	_test_reversed_path_reverses_span_order_and_port_tangent()
	_test_multi_segment_chain_preserves_cumulative_span_stations()
	_test_pair_builder_preserves_both_lane_identities()
	_test_pair_builder_rejects_same_approach_and_wrong_roles()
	_test_invalid_tangent_extension_is_rejected()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_lane_path_geometry] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_lane_path_geometry] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_forward_path_preserves_native_span_order_and_offsets() -> void:
	var segment: RoadSegment = _make_segment(100, "FB")
	var native_offset: float = segment.road_type.lane_right_offset(1)
	var path_offset: float = native_offset
	var lane: Dictionary = _make_lane_descriptor(
		"incoming_forward", "approach_a", "incoming", segment, true,
		1, native_offset, path_offset)
	var result: Dictionary = LanePathGeometry.build_lane_path_geometry(lane, 12.0)
	_expect(bool(result.get("valid", false)), "forward lane path geometry builds")
	if not bool(result.get("valid", false)):
		return

	var spans: Array = result["spans"]
	_expect(spans.size() == 2, "all source cubic spans are represented")
	if spans.size() == 2:
		var first_span: Dictionary = spans[0]
		var second_span: Dictionary = spans[1]
		_expect(int(first_span["span_index"]) == 0, "forward path starts with native span zero")
		_expect(int(second_span["span_index"]) == 1, "forward path continues in native span order")
		_expect(float(first_span["path_start_distance_m"]) <= float(first_span["path_end_distance_m"]),
			"first forward span has increasing path stations")
		_expect(
			absf(float(second_span["path_start_distance_m"]) - float(first_span["path_end_distance_m"])) < 0.001,
			"span stations are continuous")
		_expect(absf(float(first_span["lateral_offset_m"]) - native_offset) < 0.0001,
			"solver lateral offset uses the source curve's native sign")
		_expect(absf(float(first_span["path_lateral_offset_m"]) - path_offset) < 0.0001,
			"path-oriented lateral offset is retained separately")

	var expected_port: Dictionary = OffsetGeometry.evaluate(segment.curve, 0, 0.0, native_offset)
	var tangent: Dictionary = result["junction_port_tangent"]
	var tangent_origin: Vector3 = tangent["origin"]
	var expected_position: Vector3 = expected_port["position"]
	_expect(tangent_origin.distance_to(expected_position) < 0.0001,
		"forward junction tangent originates at the mathematical lane offset")
	_expect(float(tangent["min_station_m"]) == 0.0, "junction tangent begins at the lane port")
	_expect(absf(float(tangent["max_station_m"]) - 12.0) < 0.0001,
		"junction tangent has the requested finite extension")
	var tangent_direction: Vector3 = tangent["direction"]
	var expected_derivative: Vector3 = expected_port["derivative"]
	var expected_direction: Vector3 = -expected_derivative
	_expect(Vector2(tangent_direction.x, tangent_direction.z).normalized().dot(
		Vector2(expected_direction.x, expected_direction.z).normalized()) > 0.9999,
		"forward junction tangent points inward, opposite the outward path direction")


func _test_reversed_path_reverses_span_order_and_port_tangent() -> void:
	var segment: RoadSegment = _make_segment(101, "FB")
	var native_offset: float = segment.road_type.lane_right_offset(0)
	var path_offset: float = -native_offset
	var lane: Dictionary = _make_lane_descriptor(
		"reversed_incoming", "approach_reversed", "incoming", segment, false,
		0, native_offset, path_offset)
	var result: Dictionary = LanePathGeometry.build_lane_path_geometry(lane, 9.0)
	_expect(bool(result.get("valid", false)), "reversed lane path geometry builds")
	if not bool(result.get("valid", false)):
		return

	var spans: Array = result["spans"]
	_expect(spans.size() == 2, "reversed path retains all source spans")
	if spans.size() == 2:
		_expect(int(spans[0]["span_index"]) == 1, "reversed path begins with the last native span")
		_expect(int(spans[1]["span_index"]) == 0, "reversed path ends with native span zero")
		_expect(float(spans[0]["path_start_distance_m"]) < float(spans[0]["path_end_distance_m"]),
			"reversed native span still has increasing virtual-path stations")
		_expect(absf(float(spans[0]["lateral_offset_m"]) - native_offset) < 0.0001,
			"reversed path keeps the source segment's native offset for solver calls")
		_expect(absf(float(spans[0]["path_lateral_offset_m"]) - path_offset) < 0.0001,
			"reversed path separately retains its path-oriented offset")

	var expected_port: Dictionary = OffsetGeometry.evaluate(segment.curve, 1, 1.0, native_offset)
	var tangent: Dictionary = result["junction_port_tangent"]
	_expect(int(result["junction_port"]["span_index"]) == 1,
		"reversed junction port selects the last native span")
	_expect(absf(float(result["junction_port"]["t"]) - 1.0) < 0.0001,
		"reversed junction port selects native parameter one")
	var tangent_origin: Vector3 = tangent["origin"]
	var expected_position: Vector3 = expected_port["position"]
	var tangent_direction: Vector3 = tangent["direction"]
	var expected_derivative: Vector3 = expected_port["derivative"]
	_expect(tangent_origin.distance_to(expected_position) < 0.0001,
		"reversed junction tangent originates at the correct physical lane port")
	_expect(Vector2(tangent_direction.x, tangent_direction.z).normalized().dot(
		Vector2(expected_derivative.x, expected_derivative.z).normalized()) > 0.9999,
		"reversed junction tangent points inward along native direction")


func _test_multi_segment_chain_preserves_cumulative_span_stations() -> void:
	var first_segment: RoadSegment = _make_segment(107, "FB")
	var second_segment: RoadSegment = _make_segment(108, "FB")
	var first_length: float = CurveMathScript.get_arc_length(first_segment.curve)
	var second_length: float = CurveMathScript.get_arc_length(second_segment.curve)
	var first_offset: float = first_segment.road_type.lane_right_offset(1)
	var second_offset: float = second_segment.road_type.lane_right_offset(0)
	var lane: Dictionary = {
		"lane_id": "two_segment_lane",
		"approach_id": "two_segment_approach",
		"movement_role": "incoming",
		"path_total_length_m": first_length + second_length,
		"path_segments": [
			_make_path_segment_record(first_segment, true, 1, first_offset, first_offset, 0.0, first_length),
			_make_path_segment_record(second_segment, false, 0, second_offset, -second_offset,
				first_length, first_length + second_length),
		],
	}
	var result: Dictionary = LanePathGeometry.build_lane_path_geometry(lane, 11.0)
	_expect(bool(result.get("valid", false)), "multi-segment lane geometry builds")
	if not bool(result.get("valid", false)):
		return
	var spans: Array = result["spans"]
	_expect(spans.size() == 4, "all spans across both virtual-chain segments are retained")
	if spans.size() == 4:
		_expect(int(spans[0]["path_span_index"]) == 0 and int(spans[3]["path_span_index"]) == 3,
			"virtual span indices are continuous across segments")
		_expect(int(spans[2]["span_index"]) == 1 and int(spans[3]["span_index"]) == 0,
			"reversed continuation spans are ordered in path travel direction")
		_expect(
			absf(float(spans[2]["path_start_distance_m"]) - float(spans[1]["path_end_distance_m"])) < 0.001,
			"cumulative path station is continuous across the waypoint")
		_expect(
			absf(float(spans[3]["path_end_distance_m"]) - (first_length + second_length)) < 0.001,
			"final span station reaches the virtual-chain total length")


func _test_pair_builder_preserves_both_lane_identities() -> void:
	var incoming_segment: RoadSegment = _make_segment(102, "FB")
	var outgoing_segment: RoadSegment = _make_segment(103, "FB")
	var incoming_offset: float = incoming_segment.road_type.lane_right_offset(1)
	var outgoing_offset: float = outgoing_segment.road_type.lane_right_offset(1)
	var incoming_lane: Dictionary = _make_lane_descriptor(
		"in_lane", "approach_in", "incoming", incoming_segment, true,
		1, incoming_offset, incoming_offset)
	var outgoing_lane: Dictionary = _make_lane_descriptor(
		"out_lane", "approach_out", "outgoing", outgoing_segment, false,
		1, outgoing_offset, -outgoing_offset)
	var pair: Dictionary = {
		"pair_id": "pair_test_0",
		"incoming_lane": incoming_lane,
		"outgoing_lane": outgoing_lane,
	}
	var result: Dictionary = LanePathGeometry.build_lane_pair_geometry(pair, 15.0)
	_expect(bool(result.get("valid", false)), "cross-approach lane pair geometry builds")
	if not bool(result.get("valid", false)):
		return
	_expect(str(result["pair_id"]) == "pair_test_0", "pair identity is retained")
	_expect(str(result["incoming_lane_id"]) == "in_lane", "incoming lane identity is retained")
	_expect(str(result["outgoing_lane_id"]) == "out_lane", "outgoing lane identity is retained")
	_expect(str(result["incoming_geometry"]["movement_role"]) == "incoming",
		"incoming geometry keeps its movement role")
	_expect(str(result["outgoing_geometry"]["movement_role"]) == "outgoing",
		"outgoing geometry keeps its movement role")


func _test_pair_builder_rejects_same_approach_and_wrong_roles() -> void:
	var incoming_segment: RoadSegment = _make_segment(104, "FB")
	var outgoing_segment: RoadSegment = _make_segment(105, "FB")
	var incoming_offset: float = incoming_segment.road_type.lane_right_offset(1)
	var outgoing_offset: float = outgoing_segment.road_type.lane_right_offset(0)
	var incoming_lane: Dictionary = _make_lane_descriptor(
		"in_same", "same_approach", "incoming", incoming_segment, true,
		1, incoming_offset, incoming_offset)
	var outgoing_lane: Dictionary = _make_lane_descriptor(
		"out_same", "same_approach", "outgoing", outgoing_segment, true,
		0, outgoing_offset, outgoing_offset)
	var same_approach: Dictionary = LanePathGeometry.build_lane_pair_geometry({
		"incoming_lane": incoming_lane,
		"outgoing_lane": outgoing_lane,
	}, 10.0)
	_expect(not bool(same_approach.get("valid", false)), "same-approach pair is rejected")
	_expect(str(same_approach.get("reason", "")) == "lane_pair_uses_the_same_approach",
		"same-approach rejection has a specific reason")

	var wrong_source: Dictionary = outgoing_lane.duplicate(true)
	var wrong_role: Dictionary = LanePathGeometry.build_lane_pair_geometry({
		"incoming_lane": wrong_source,
		"outgoing_lane": outgoing_lane,
	}, 10.0)
	_expect(not bool(wrong_role.get("valid", false)), "pair with a non-incoming source is rejected")


func _test_invalid_tangent_extension_is_rejected() -> void:
	var segment: RoadSegment = _make_segment(106, "FB")
	var offset: float = segment.road_type.lane_right_offset(1)
	var lane: Dictionary = _make_lane_descriptor(
		"invalid_extension", "approach_invalid", "incoming", segment, true,
		1, offset, offset)
	var result: Dictionary = LanePathGeometry.build_lane_path_geometry(lane, 0.0)
	_expect(not bool(result.get("valid", false)), "zero tangent extension is rejected")


func _make_lane_descriptor(
		lane_id: String,
		approach_id: String,
		movement_role: String,
		segment: RoadSegment,
		follows_native: bool,
		source_lane_index: int,
		native_offset: float,
		path_offset: float) -> Dictionary:
	var segment_length: float = CurveMathScript.get_arc_length(segment.curve)
	return {
		"lane_id": lane_id,
		"approach_id": approach_id,
		"movement_role": movement_role,
		"path_total_length_m": segment_length,
		"path_segments": [{
			"segment": segment,
			"segment_uid": segment.uid,
			"curve": segment.curve,
			"segment_from_is_start": follows_native,
			"source_lane_index": source_lane_index,
			"source_lane_direction": "B" if source_lane_index == 1 else "F",
			"path_lane_direction": "B" if movement_role == "incoming" else "F",
			"native_lateral_offset_m": native_offset,
			"path_lateral_offset_m": path_offset,
			"path_start_distance_m": 0.0,
			"path_end_distance_m": segment_length,
			"segment_length_m": segment_length,
			"span_count": segment.curve.point_count - 1,
		}],
	}


func _make_path_segment_record(
		segment: RoadSegment,
		follows_native: bool,
		source_lane_index: int,
		native_offset: float,
		path_offset: float,
		path_start: float,
		path_end: float) -> Dictionary:
	return {
		"segment": segment,
		"segment_uid": segment.uid,
		"curve": segment.curve,
		"segment_from_is_start": follows_native,
		"source_lane_index": source_lane_index,
		"source_lane_direction": "B" if source_lane_index == 1 else "F",
		"path_lane_direction": "B",
		"native_lateral_offset_m": native_offset,
		"path_lateral_offset_m": path_offset,
		"path_start_distance_m": path_start,
		"path_end_distance_m": path_end,
		"segment_length_m": path_end - path_start,
		"span_count": segment.curve.point_count - 1,
	}


func _make_segment(uid: int, lane_layout: String) -> RoadSegment:
	var curve := Curve3D.new()
	curve.add_point(Vector3(0.0, 0.0, 0.0), Vector3.ZERO, Vector3(3.0, 0.0, 0.0))
	curve.add_point(Vector3(10.0, 0.0, 0.0), Vector3(-3.0, 0.0, 0.0), Vector3(3.0, 0.0, 0.0))
	curve.add_point(Vector3(20.0, 0.0, 0.0), Vector3(-3.0, 0.0, 0.0), Vector3.ZERO)
	_curves.append(curve)
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = "test_profile_%d" % uid
	road_type.display_name = road_type.id
	road_type.lane_layout_string = lane_layout
	road_type.lane_width = 3.2
	_road_types.append(road_type)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.uid = uid
	segment.curve = curve
	segment.road_type = road_type
	_segments.append(segment)
	return segment


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		_failures += 1
		push_error("[FAIL] %s" % description)


func _cleanup_test_objects() -> void:
	for segment in _segments:
		if is_instance_valid(segment):
			segment.curve = null
			segment.road_type = null
			segment.free()
	_segments.clear()
	_curves.clear()
	_road_types.clear()
