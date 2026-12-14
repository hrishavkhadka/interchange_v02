class_name JunctionLanePathGeometry
extends RefCounted

## Converts one Step 6A lane descriptor into source-preserving bounded geometry
## primitives. Each source cubic span remains tied to its original Curve3D and
## native lateral offset; no refitting, curve mutation, or graph mutation occurs.
## The junction-port tangent is a finite inward continuation from the lane's
## physical port, bounded by the caller-provided tangent extension distance.

const DISTANCE_EPSILON: float = 0.000001
const OffsetGeometry = preload("res://scripts/core/offset_curve_geometry.gd")


## Builds the per-span geometry and the finite tangent extension at the junction
## port for one lane descriptor returned by JunctionLanePairEnumerator.
## `tangent_extension_m` is a horizontal station limit, not an infinite ray.
static func build_lane_path_geometry(
		lane_descriptor: Dictionary,
		tangent_extension_m: float) -> Dictionary:
	if lane_descriptor.is_empty():
		return _invalid_result("lane_descriptor_is_empty")
	if not _is_finite_float(tangent_extension_m) or tangent_extension_m <= DISTANCE_EPSILON:
		return _invalid_result("tangent_extension_must_be_positive_and_finite")

	var path_segments_value: Variant = lane_descriptor.get("path_segments")
	if typeof(path_segments_value) != TYPE_ARRAY:
		return _invalid_result("lane_descriptor_has_no_path_segments")
	var path_segments: Array = path_segments_value
	if path_segments.is_empty():
		return _invalid_result("lane_descriptor_has_no_path_segments")

	var span_records: Array[Dictionary] = []
	var path_span_index: int = 0
	var expected_path_start: float = 0.0
	var port_segment: RoadSegment = null
	var port_curve: Curve3D = null
	var port_span_index: int = -1
	var port_t: float = 0.0
	var port_native_offset: float = 0.0
	var port_path_offset: float = 0.0
	var port_source_lane_index: int = -1
	var port_follows_native: bool = true
	var port_segment_uid: int = 0

	for segment_path_index in range(path_segments.size()):
		var segment_record_value: Variant = path_segments[segment_path_index]
		if not (segment_record_value is Dictionary):
			return _invalid_result("path_segment_record_is_not_a_dictionary")
		var segment_record: Dictionary = segment_record_value
		var segment_value: Variant = segment_record.get("segment")
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			return _invalid_result("path_segment_record_has_invalid_segment")
		var segment: RoadSegment = segment_value
		var curve: Curve3D = segment.curve
		if curve == null or curve.point_count < 2:
			return _invalid_result("path_segment_curve_is_invalid")
		var recorded_curve_value: Variant = segment_record.get("curve")
		if not (recorded_curve_value is Curve3D) or recorded_curve_value != curve:
			return _invalid_result("lane_descriptor_curve_snapshot_is_stale")
		if segment.road_type == null:
			return _invalid_result("path_segment_road_type_is_invalid")

		var segment_span_count: int = curve.point_count - 1
		var recorded_span_count: int = int(segment_record.get("span_count", segment_span_count))
		if recorded_span_count != segment_span_count:
			return _invalid_result("path_segment_span_count_does_not_match_source_curve")
		var follows_native: bool = bool(segment_record.get("segment_from_is_start", true))
		var source_lane_index: int = int(segment_record.get("source_lane_index", -1))
		var source_layout: LaneLayout = segment.road_type.layout()
		if source_lane_index < 0 or source_lane_index >= source_layout.size():
			return _invalid_result("path_segment_source_lane_index_is_out_of_range")
		var source_lane_direction: String = source_layout.lanes[source_lane_index]
		var expected_path_lane_direction: String = source_lane_direction if follows_native \
			else ("B" if source_lane_direction == "F" else "F")
		if str(segment_record.get("source_lane_direction", "")) != source_lane_direction \
				or str(segment_record.get("path_lane_direction", "")) != expected_path_lane_direction:
			return _invalid_result("path_segment_lane_direction_snapshot_is_stale")
		var native_offset: float = float(segment_record.get("native_lateral_offset_m", NAN))
		var path_offset: float = float(segment_record.get("path_lateral_offset_m", NAN))
		if not _is_finite_float(native_offset) or not _is_finite_float(path_offset):
			return _invalid_result("path_segment_lateral_offset_is_not_finite")
		var expected_native_offset: float = segment.road_type.lane_right_offset(source_lane_index)
		var expected_path_offset: float = expected_native_offset * (1.0 if follows_native else -1.0)
		if absf(native_offset - expected_native_offset) > 0.001 \
				or absf(path_offset - expected_path_offset) > 0.001:
			return _invalid_result("path_segment_lateral_offset_snapshot_is_stale")

		var segment_path_start: float = float(segment_record.get("path_start_distance_m", NAN))
		var segment_path_end: float = float(segment_record.get("path_end_distance_m", NAN))
		var segment_length: float = float(segment_record.get("segment_length_m", NAN))
		if not _is_finite_float(segment_path_start) \
				or not _is_finite_float(segment_path_end) \
				or not _is_finite_float(segment_length) \
				or segment_length <= DISTANCE_EPSILON \
				or segment_path_end < segment_path_start:
			return _invalid_result("path_segment_station_interval_is_invalid")
		if absf(segment_path_start - expected_path_start) > 0.01:
			return _invalid_result("path_segment_station_intervals_are_not_contiguous")
		if absf((segment_path_end - segment_path_start) - segment_length) > 0.01:
			return _invalid_result("path_segment_station_interval_does_not_match_segment_length")

		for path_local_span_index in range(segment_span_count):
			var source_span_index: int = path_local_span_index if follows_native \
				else segment_span_count - 1 - path_local_span_index
			var native_distance_start: float = CurveMath.parameter_to_distance(
				curve, source_span_index, 0.0)
			var native_distance_end: float = CurveMath.parameter_to_distance(
				curve, source_span_index, 1.0)
			if native_distance_start < 0.0 or native_distance_end <= native_distance_start:
				return _invalid_result("source_curve_span_has_invalid_arc_length")

			var span_path_start: float
			var span_path_end: float
			if follows_native:
				span_path_start = segment_path_start + native_distance_start
				span_path_end = segment_path_start + native_distance_end
			else:
				span_path_start = segment_path_start + segment_length - native_distance_end
				span_path_end = segment_path_start + segment_length - native_distance_start

			var segment_identity: int = int(segment_record.get("segment_uid", segment.uid))
			if segment_identity == 0:
				segment_identity = segment.get_instance_id()
			span_records.append({
				"span_id": "%s:segment:%d:span:%d" % [
					str(lane_descriptor.get("lane_id", "lane")),
					segment_identity,
					source_span_index],
				"lane_id": str(lane_descriptor.get("lane_id", "")),
				"approach_id": str(lane_descriptor.get("approach_id", "")),
				"movement_role": str(lane_descriptor.get("movement_role", "")),
				"segment": segment,
				"segment_uid": int(segment_record.get("segment_uid", segment.uid)),
				"segment_instance_id": segment.get_instance_id(),
				"curve": curve,
				"segment_path_index": segment_path_index,
				"path_span_index": path_span_index,
				"path_local_span_index": path_local_span_index,
				"span_index": source_span_index,
				"curve_t_min": 0.0,
				"curve_t_max": 1.0,
				"native_lateral_offset_m": native_offset,
				"lateral_offset_m": native_offset,
				"path_lateral_offset_m": path_offset,
				"segment_from_is_start": follows_native,
				"source_lane_index": source_lane_index,
				"source_lane_direction": source_lane_direction,
				"path_lane_direction": str(segment_record.get("path_lane_direction", "")),
				"path_start_distance_m": span_path_start,
				"path_end_distance_m": span_path_end,
				"span_length_m": span_path_end - span_path_start,
			})
			path_span_index += 1

		if segment_path_index == 0:
			port_segment = segment
			port_curve = curve
			port_follows_native = follows_native
			port_native_offset = native_offset
			port_path_offset = path_offset
			port_source_lane_index = source_lane_index
			port_segment_uid = int(segment_record.get("segment_uid", segment.uid))
			port_span_index = 0 if follows_native else segment_span_count - 1
			port_t = 0.0 if follows_native else 1.0

		expected_path_start = segment_path_end

	if span_records.is_empty() or port_segment == null or port_curve == null or port_span_index < 0:
		return _invalid_result("lane_path_produced_no_source_spans")
	var declared_path_length: float = float(lane_descriptor.get("path_total_length_m", expected_path_start))
	if not _is_finite_float(declared_path_length) \
			or absf(declared_path_length - expected_path_start) > 0.01:
		return _invalid_result("lane_path_total_length_does_not_match_segment_chain")

	var port_evaluation: Dictionary = OffsetGeometry.evaluate(
		port_curve, port_span_index, port_t, port_native_offset)
	if not bool(port_evaluation.get("valid", false)):
		return _invalid_result(
			"junction_port_offset_evaluation_failed:%s" % str(port_evaluation.get("reason", "unknown")))

	var native_derivative: Vector3 = port_evaluation["derivative"]
	var path_derivative: Vector3 = native_derivative if port_follows_native else -native_derivative
	if Vector2(path_derivative.x, path_derivative.z).length() <= DISTANCE_EPSILON:
		return _invalid_result("junction_port_offset_tangent_is_degenerate")
	var inward_direction: Vector3 = -path_derivative
	var tangent_id: String = "%s:junction_port_tangent" % str(lane_descriptor.get("lane_id", "lane"))
	var tangent_path: Dictionary = {
		"origin": port_evaluation["position"],
		"direction": inward_direction,
		"min_station_m": 0.0,
		"max_station_m": tangent_extension_m,
		"id": tangent_id,
	}

	return {
		"valid": true,
		"lane_id": str(lane_descriptor.get("lane_id", "")),
		"approach_id": str(lane_descriptor.get("approach_id", "")),
		"movement_role": str(lane_descriptor.get("movement_role", "")),
		"source_lane_index": port_source_lane_index,
		"native_lateral_offset_m": port_native_offset,
		"path_lateral_offset_m": port_path_offset,
		"path_total_length_m": float(lane_descriptor.get("path_total_length_m", expected_path_start)),
		"path_span_count": span_records.size(),
		"spans": span_records,
		"junction_port": {
			"segment": port_segment,
			"segment_uid": port_segment_uid,
			"segment_instance_id": port_segment.get_instance_id(),
			"source_lane_index": port_source_lane_index,
			"native_lateral_offset_m": port_native_offset,
			"path_lateral_offset_m": port_path_offset,
			"span_index": port_span_index,
			"t": port_t,
			"position": port_evaluation["position"],
			"native_derivative": native_derivative,
			"path_outward_derivative": path_derivative,
		},
		"junction_port_tangent": tangent_path,
		"tangent_extension_m": tangent_extension_m,
		"is_read_only": true,
	}


## Builds both lane-path geometries for one Step 6A cross-approach pair.
## This function validates movement roles and approach ownership, but does not
## run intersections or select a closest candidate yet.
static func build_lane_pair_geometry(
		lane_pair: Dictionary,
		tangent_extension_m: float) -> Dictionary:
	var incoming_value: Variant = lane_pair.get("incoming_lane")
	var outgoing_value: Variant = lane_pair.get("outgoing_lane")
	if not (incoming_value is Dictionary) or not (outgoing_value is Dictionary):
		return _invalid_result("lane_pair_is_missing_incoming_or_outgoing_lane")
	var incoming_lane: Dictionary = incoming_value
	var outgoing_lane: Dictionary = outgoing_value
	if str(incoming_lane.get("movement_role", "")) != "incoming":
		return _invalid_result("lane_pair_source_is_not_incoming")
	if str(outgoing_lane.get("movement_role", "")) != "outgoing":
		return _invalid_result("lane_pair_destination_is_not_outgoing")
	var incoming_approach_id: String = str(incoming_lane.get("approach_id", ""))
	var outgoing_approach_id: String = str(outgoing_lane.get("approach_id", ""))
	if incoming_approach_id.is_empty() or outgoing_approach_id.is_empty():
		return _invalid_result("lane_pair_approach_identity_is_missing")
	if incoming_approach_id == outgoing_approach_id:
		return _invalid_result("lane_pair_uses_the_same_approach")

	var incoming_geometry: Dictionary = build_lane_path_geometry(
		incoming_lane, tangent_extension_m)
	if not bool(incoming_geometry.get("valid", false)):
		return _invalid_result(
			"incoming_lane_geometry_invalid:%s" % str(incoming_geometry.get("reason", "unknown")))
	var outgoing_geometry: Dictionary = build_lane_path_geometry(
		outgoing_lane, tangent_extension_m)
	if not bool(outgoing_geometry.get("valid", false)):
		return _invalid_result(
			"outgoing_lane_geometry_invalid:%s" % str(outgoing_geometry.get("reason", "unknown")))

	return {
		"valid": true,
		"pair_id": str(lane_pair.get("pair_id", "")),
		"incoming_lane_id": str(incoming_lane.get("lane_id", "")),
		"outgoing_lane_id": str(outgoing_lane.get("lane_id", "")),
		"incoming_approach_id": incoming_approach_id,
		"outgoing_approach_id": outgoing_approach_id,
		"incoming_geometry": incoming_geometry,
		"outgoing_geometry": outgoing_geometry,
		"is_read_only": true,
	}


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"is_read_only": true,
	}


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)
