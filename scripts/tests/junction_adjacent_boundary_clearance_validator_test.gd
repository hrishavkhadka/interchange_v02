extends SceneTree

const Validator = preload("res://scripts/core/junction_adjacent_boundary_clearance_validator.gd")
const VirtualPath = preload("res://scripts/core/virtual_road_path.gd")
const RoadNodeScript = preload("res://scripts/core/road_node.gd")
const RoadSegmentScript = preload("res://scripts/core/road_segment.gd")
const RoadTypeScript = preload("res://scripts/core/road_type.gd")

var _failures: int = 0
var _next_node_id: int = 12000
var _next_segment_uid: int = 45000
var _nodes: Array[RoadNode] = []
var _segments: Array[RoadSegment] = []
var _curves: Array[Curve3D] = []
var _road_types: Array[RoadType] = []


func _initialize() -> void:
	_test_reverse_paths_compute_boundary_to_boundary_clearance()
	_test_minimum_clearance_equality_is_accepted()
	_test_short_usable_section_is_rejected()
	_test_overlapping_boundaries_report_overlap_distance()
	_test_exact_touch_is_accepted_but_sub_tolerance_overlap_is_rejected()
	_test_negative_boundary_stations_do_not_consume_physical_chain()
	_test_negative_and_positive_stations_consume_only_positive_side()
	_test_multi_segment_waypoint_chain_uses_total_chain_length()
	_test_parallel_shared_chains_are_evaluated_independently()
	_test_unrelated_paths_are_reported_as_non_adjacent()
	_test_opposite_paths_must_use_the_same_segments_in_reverse()
	_test_one_boundary_missing_is_not_evaluated()
	_test_minimum_clearance_option_is_required()
	_test_negative_minimum_clearance_is_rejected()
	_test_identical_junction_nodes_are_rejected()
	_test_placement_and_enumeration_node_ids_must_match()
	_test_boundary_beyond_chain_length_is_rejected()
	_test_stale_remaining_path_metric_is_rejected()
	_test_duplicate_approach_identity_is_rejected()
	_test_results_are_read_only_and_sources_are_not_mutated()
	_cleanup_test_objects()

	if _failures == 0:
		print("[junction_adjacent_boundary_clearance_validator] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_adjacent_boundary_clearance_validator] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_reverse_paths_compute_boundary_to_boundary_clearance() -> void:
	var fixture: Dictionary = _make_fixture([100.0])
	var result: Dictionary = _validate(fixture, 12.0, 18.0, 10.0)
	var pair: Dictionary = _first_pair(result)
	_expect(bool(result.get("valid", false)), "valid paired-junction snapshot is accepted")
	_expect(int(result.get("matched_chain_count", 0)) == 1,
		"opposite virtual paths match as one continuous chain")
	_expect(str(pair.get("evaluation_status", "")) == "accepted",
		"sufficient boundary-to-boundary clearance is accepted")
	_expect(is_equal_approx(float(pair.get("chain_length_m", NAN)), 100.0),
		"shared chain length is measured from its complete virtual path")
	_expect(is_equal_approx(float(pair.get("usable_road_length_m", NAN)), 70.0),
		"both boundary stations are subtracted from the shared chain")
	_expect(int(pair.get("chain_segment_count", 0)) == 1,
		"source chain identity is retained in the pair result")


func _test_minimum_clearance_equality_is_accepted() -> void:
	var fixture: Dictionary = _make_fixture([30.0])
	var result: Dictionary = _validate(fixture, 10.0, 10.0, 10.0)
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "accepted",
		"usable length equal to the required minimum is accepted")
	_expect(is_equal_approx(float(pair.get("remaining_clearance_m", NAN)), 0.0),
		"equality reports zero remaining clearance margin")


func _test_short_usable_section_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture([30.0])
	var result: Dictionary = _validate(fixture, 14.0, 12.0, 5.0)
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "rejected",
		"usable road section below the required minimum is rejected")
	_expect(is_equal_approx(float(pair.get("usable_road_length_m", NAN)), 4.0),
		"short remaining section is reported accurately")
	_expect(str(result.get("status", "")) == "insufficient_clearance_or_pair_validation_failed",
		"top-level status reports insufficient adjacent-junction clearance")


func _test_overlapping_boundaries_report_overlap_distance() -> void:
	var fixture: Dictionary = _make_fixture([30.0])
	var result: Dictionary = _validate(fixture, 20.0, 18.0, 0.0)
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "rejected",
		"overlapping boundary stations are rejected even with zero minimum clearance")
	_expect(is_equal_approx(float(pair.get("raw_usable_road_length_m", NAN)), -8.0),
		"overlap is retained as a signed negative raw gap")
	_expect(is_equal_approx(float(pair.get("boundary_overlap_m", NAN)), 8.0),
		"overlap distance is reported independently")
	_expect(is_equal_approx(float(pair.get("usable_road_length_m", NAN)), 0.0),
		"clamped usable length is zero for overlapping boundaries")


func _test_exact_touch_is_accepted_but_sub_tolerance_overlap_is_rejected() -> void:
	var touching_fixture: Dictionary = _make_fixture([30.0])
	var touching_result: Dictionary = _validate(touching_fixture, 15.0, 15.0, 0.0)
	var touching_pair: Dictionary = _first_pair(touching_result)
	_expect(str(touching_pair.get("evaluation_status", "")) == "accepted",
		"exactly touching boundaries are accepted when zero clearance is requested")
	_expect(is_equal_approx(float(touching_pair.get("boundary_overlap_m", NAN)), 0.0),
		"exact touch has no reported overlap")

	var overlap_fixture: Dictionary = _make_fixture([30.0])
	var overlap_result: Dictionary = _validate(overlap_fixture, 15.004, 15.0, 0.0)
	var overlap_pair: Dictionary = _first_pair(overlap_result)
	_expect(str(overlap_pair.get("evaluation_status", "")) == "rejected",
		"even a 4 mm overlap is rejected despite the 1 cm minimum comparison tolerance")
	_expect(abs(float(overlap_pair.get("boundary_overlap_m", NAN)) - 0.004) <= 0.0001,
		"sub-tolerance overlap is retained in the diagnostic distance")


func _test_negative_boundary_stations_do_not_consume_physical_chain() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var result: Dictionary = _validate(fixture, -4.0, -2.0, 40.0)
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "accepted",
		"negative inward-tangent stations leave the full physical chain available")
	_expect(is_equal_approx(float(pair.get("usable_road_length_m", NAN)), 40.0),
		"two negative stations consume zero physical road-chain length")
	_expect(is_equal_approx(float(pair.get("road_length_consumed_from_a_m", NAN)), 0.0),
		"negative station A has zero chain consumption")
	_expect(is_equal_approx(float(pair.get("road_length_consumed_from_b_m", NAN)), 0.0),
		"negative station B has zero chain consumption")


func _test_negative_and_positive_stations_consume_only_positive_side() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var result: Dictionary = _validate(fixture, -3.0, 12.0, 28.0)
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "accepted",
		"mixed tangent/physical boundary stations are evaluated")
	_expect(is_equal_approx(float(pair.get("usable_road_length_m", NAN)), 28.0),
		"only the positive boundary station consumes chain length")


func _test_multi_segment_waypoint_chain_uses_total_chain_length() -> void:
	var fixture: Dictionary = _make_fixture([40.0, 60.0])
	var result: Dictionary = _validate(fixture, 20.0, 30.0, 50.0)
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "accepted",
		"opposite paths across a waypoint chain are matched")
	_expect(is_equal_approx(float(pair.get("chain_length_m", NAN)), 100.0),
		"total includes every compatible segment between the junctions")
	_expect(is_equal_approx(float(pair.get("usable_road_length_m", NAN)), 50.0),
		"clearance uses stations measured across the complete virtual chain")
	_expect(int(pair.get("chain_segment_count", 0)) == 2,
		"both source segments are retained in chain identity")


func _test_parallel_shared_chains_are_evaluated_independently() -> void:
	var fixture: Dictionary = _make_parallel_fixture([100.0, 100.0])
	var result: Dictionary = _validate(fixture, 10.0, 10.0, 5.0)
	var pairs: Array = result.get("pair_results", [])
	_expect(int(result.get("matched_chain_count", 0)) == 2,
		"two distinct parallel road chains produce two matches")
	_expect(pairs.size() == 2, "parallel chains are retained as separate pair results")
	if pairs.size() == 2:
		var first_uids: Array = pairs[0].get("chain_segment_uids", [])
		var second_uids: Array = pairs[1].get("chain_segment_uids", [])
		var first_length: float = float(pairs[0].get("chain_length_m", NAN))
		var second_length: float = float(pairs[1].get("chain_length_m", NAN))
		_expect(is_equal_approx(first_length, 100.0) and second_length > first_length,
			"separated parallel chains retain their independently measured lengths")
		_expect(first_uids.size() == 2 and second_uids.size() == 2
			and first_uids[0] != second_uids[0] and first_uids[1] != second_uids[1],
			"parallel chains retain distinct ordered source segment identities")


func _test_unrelated_paths_are_reported_as_non_adjacent() -> void:
	var fixture: Dictionary = _make_unrelated_fixture()
	var result: Dictionary = _validate(fixture, 4.0, 4.0, 0.0)
	_expect(bool(result.get("valid", false)), "unrelated junction pair is a valid query")
	_expect(str(result.get("status", "")) == "no_shared_approach_chains",
		"paths that do not reach the other junction are not treated as adjacent")
	_expect(int(result.get("matched_chain_count", -1)) == 0,
		"no unrelated chain is invented")
	_expect(not bool(result.get("adjacent_junction_separation_evaluated", true)),
		"no-adjacency result explicitly says clearance was not evaluated")


func _test_opposite_paths_must_use_the_same_segments_in_reverse() -> void:
	var node_a: RoadNode = _make_node(Vector3.ZERO)
	var node_b: RoadNode = _make_node(Vector3(30.0, 0.0, 0.0))
	var road_type: RoadType = _make_road_type()
	var segment_a: RoadSegment = _connect_line(node_a, node_b, road_type)
	var segment_b: RoadSegment = _connect_line(node_a, node_b, road_type)
	var enum_a: Dictionary = _make_enumeration(node_a, [_make_approach("a_path", segment_a, true)])
	var enum_b: Dictionary = _make_enumeration(node_b, [_make_approach("b_path", segment_b, false)])
	var placement_a: Dictionary = _make_placement(node_a, enum_a, {"a_path": 5.0})
	var placement_b: Dictionary = _make_placement(node_b, enum_b, {"b_path": 5.0})
	var result: Dictionary = Validator.validate_pair(
		placement_a, enum_a, placement_b, enum_b,
		{"minimum_adjacent_junction_clearance_m": 0.0})
	_expect(bool(result.get("valid", false)),
		"two valid endpoint paths can be compared even when source identity differs")
	_expect(str(result.get("status", "")) == "pair_matching_failed",
		"different source road segments are not mistaken for one shared chain")
	_expect(int(result.get("matched_chain_count", -1)) == 0,
		"geometrically parallel but unrelated paths are not paired")


func _test_one_boundary_missing_is_not_evaluated() -> void:
	var fixture: Dictionary = _make_fixture([50.0])
	var placement_b: Dictionary = fixture["placement_b"]
	placement_b["approach_results"] = [{
		"approach_id": str(fixture["enumeration_b"]["approaches"][0]["approach_id"]),
		"placement_status": "no_reference",
		"reason": "fixture_missing_reference",
		"is_read_only": true,
	}]
	fixture["placement_b"] = placement_b
	var result: Dictionary = Validator.validate_pair(
		fixture["placement_a"], fixture["enumeration_a"],
		fixture["placement_b"], fixture["enumeration_b"],
		{"minimum_adjacent_junction_clearance_m": 1.0})
	var pair: Dictionary = _first_pair(result)
	_expect(bool(result.get("valid", false)), "missing boundary does not invalidate the paired snapshot")
	_expect(str(pair.get("evaluation_status", "")) == "not_evaluated",
		"paired chain without both boundaries remains explicitly not evaluated")
	_expect(int(result.get("not_evaluated_chain_count", 0)) == 1,
		"not-evaluated chain is counted")
	_expect(not bool(result.get("all_matched_chain_clearances_accepted", true)),
		"missing boundary cannot be treated as accepted clearance")


func _test_minimum_clearance_option_is_required() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var result: Dictionary = Validator.validate_pair(
		fixture["placement_a"], fixture["enumeration_a"],
		fixture["placement_b"], fixture["enumeration_b"], {})
	_expect(not bool(result.get("valid", false)), "missing minimum clearance is rejected")
	_expect(str(result.get("reason", "")) == "minimum_adjacent_junction_clearance_m_is_required_and_must_be_finite",
		"missing threshold has a specific diagnostic")


func _test_negative_minimum_clearance_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var result: Dictionary = Validator.validate_pair(
		fixture["placement_a"], fixture["enumeration_a"],
		fixture["placement_b"], fixture["enumeration_b"],
		{"minimum_adjacent_junction_clearance_m": -0.1})
	_expect(not bool(result.get("valid", false)), "negative minimum clearance is rejected")


func _test_identical_junction_nodes_are_rejected() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var result: Dictionary = Validator.validate_pair(
		fixture["placement_a"], fixture["enumeration_a"],
		fixture["placement_a"], fixture["enumeration_a"],
		{"minimum_adjacent_junction_clearance_m": 0.0})
	_expect(not bool(result.get("valid", false)), "a junction cannot be paired with itself")
	_expect(str(result.get("reason", "")) == "junction_pair_must_contain_two_distinct_nodes",
		"identical-junction rejection is explicit")


func _test_placement_and_enumeration_node_ids_must_match() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var placement_b: Dictionary = fixture["placement_b"].duplicate(true)
	placement_b["node_id"] = int(placement_b["node_id"]) + 1
	var result: Dictionary = Validator.validate_pair(
		fixture["placement_a"], fixture["enumeration_a"],
		placement_b, fixture["enumeration_b"],
		{"minimum_adjacent_junction_clearance_m": 0.0})
	_expect(not bool(result.get("valid", false)), "stale placement node identity is rejected")


func _test_boundary_beyond_chain_length_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture([30.0])
	var placement_a: Dictionary = fixture["placement_a"]
	var records: Array = placement_a["approach_results"]
	var record: Dictionary = records[0]
	record["boundary_station_m"] = 31.0
	record["remaining_path_length_m"] = 0.0
	record["boundary_position"] = Vector3(31.0, 0.0, 0.0)
	records[0] = record
	placement_a["approach_results"] = records
	fixture["placement_a"] = placement_a
	var result: Dictionary = _validate(fixture, 31.0, 5.0, 0.0)
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "rejected",
		"boundary station beyond the shared chain is rejected")
	_expect(str(pair.get("reason", "")) == "junction_a_boundary_station_exceeds_shared_chain_length",
		"out-of-chain rejection identifies the invalid side")


func _test_stale_remaining_path_metric_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var placement_a: Dictionary = fixture["placement_a"]
	var records: Array = placement_a["approach_results"]
	var record: Dictionary = records[0]
	record["boundary_station_m"] = 5.0
	record["remaining_path_length_m"] = 999.0
	records[0] = record
	placement_a["approach_results"] = records
	fixture["placement_a"] = placement_a
	var placement_b: Dictionary = fixture["placement_b"]
	var records_b: Array = placement_b["approach_results"]
	var record_b: Dictionary = records_b[0]
	record_b["boundary_station_m"] = 5.0
	record_b["remaining_path_length_m"] = 35.0
	records_b[0] = record_b
	placement_b["approach_results"] = records_b
	fixture["placement_b"] = placement_b
	var result: Dictionary = Validator.validate_pair(
		placement_a, fixture["enumeration_a"],
		placement_b, fixture["enumeration_b"],
		{"minimum_adjacent_junction_clearance_m": 0.0})
	var pair: Dictionary = _first_pair(result)
	_expect(str(pair.get("evaluation_status", "")) == "rejected",
		"stale remaining-path snapshot is rejected")
	_expect(str(pair.get("reason", "")) == "junction_a_remaining_path_length_does_not_match_shared_chain",
		"stale path diagnostic identifies its source")


func _test_duplicate_approach_identity_is_rejected() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var enumeration_b: Dictionary = fixture["enumeration_b"].duplicate()
	var approaches: Array = enumeration_b["approaches"].duplicate()
	approaches.append(approaches[0])
	enumeration_b["approaches"] = approaches
	var result: Dictionary = Validator.validate_pair(
		fixture["placement_a"], fixture["enumeration_a"],
		fixture["placement_b"], enumeration_b,
		{"minimum_adjacent_junction_clearance_m": 0.0})
	_expect(not bool(result.get("valid", false)), "duplicate approach IDs invalidate the snapshot")


func _test_results_are_read_only_and_sources_are_not_mutated() -> void:
	var fixture: Dictionary = _make_fixture([40.0])
	var before_a: float = float(fixture["placement_a"]["approach_results"][0]["boundary_station_m"])
	var before_b: float = float(fixture["placement_b"]["approach_results"][0]["boundary_station_m"])
	var result: Dictionary = Validator.validate_pair(
		fixture["placement_a"], fixture["enumeration_a"],
		fixture["placement_b"], fixture["enumeration_b"],
		{"minimum_adjacent_junction_clearance_m": 0.0})
	_expect(bool(result.get("is_read_only", false)), "paired clearance result is explicitly read-only")
	_expect(not bool(result.get("ready_for_cross_section", true)),
		"paired clearance alone does not authorize cross-section construction")
	_expect(is_equal_approx(float(fixture["placement_a"]["approach_results"][0]["boundary_station_m"]), before_a)
		and is_equal_approx(float(fixture["placement_b"]["approach_results"][0]["boundary_station_m"]), before_b),
		"source placement results remain unchanged")


func _make_fixture(segment_lengths: Array[float]) -> Dictionary:
	return _make_multi_chain_fixture([segment_lengths])


func _make_parallel_fixture(segment_lengths: Array[float]) -> Dictionary:
	# Give each route a distinct midpoint waypoint so the two chains are
	# physically separated while sharing the same junction endpoints.
	return _make_multi_chain_fixture([
		[segment_lengths[0] * 0.5, segment_lengths[0] * 0.5],
		[segment_lengths[1] * 0.5, segment_lengths[1] * 0.5],
	])


func _make_multi_chain_fixture(chains: Array) -> Dictionary:
	var primary_lengths: Array = chains[0]
	var total_length: float = 0.0
	for length_value in primary_lengths:
		total_length += float(length_value)
	var node_a: RoadNode = _make_node(Vector3.ZERO)
	var node_b: RoadNode = _make_node(Vector3(total_length, 0.0, 0.0))
	var approaches_a: Array[Dictionary] = []
	var approaches_b: Array[Dictionary] = []
	var all_segments_by_chain: Array = []
	for chain_index in range(chains.size()):
		var lengths: Array = chains[chain_index]
		var z_offset: float = float(chain_index) * 12.0
		var road_type: RoadType = _make_road_type()
		var chain_nodes: Array[RoadNode] = [node_a]
		var x: float = 0.0
		for segment_index in range(lengths.size() - 1):
			x += float(lengths[segment_index])
			chain_nodes.append(_make_node(Vector3(x, 0.0, z_offset), true))
		chain_nodes.append(node_b)
		var chain_segments: Array[RoadSegment] = []
		for segment_index in range(lengths.size()):
			var segment: RoadSegment = _connect_line(
				chain_nodes[segment_index], chain_nodes[segment_index + 1], road_type)
			chain_segments.append(segment)
		var prefix: String = "chain_%d" % chain_index
		approaches_a.append(_make_approach("%s_a" % prefix, chain_segments[0], true))
		approaches_b.append(_make_approach("%s_b" % prefix, chain_segments[chain_segments.size() - 1], false))
		all_segments_by_chain.append(chain_segments)
	var enumeration_a: Dictionary = _make_enumeration(node_a, approaches_a)
	var enumeration_b: Dictionary = _make_enumeration(node_b, approaches_b)
	var stations_a: Dictionary = {}
	var stations_b: Dictionary = {}
	for approach in approaches_a:
		stations_a[str(approach["approach_id"])] = 10.0
	for approach in approaches_b:
		stations_b[str(approach["approach_id"])] = 10.0
	var placement_a: Dictionary = _make_placement(node_a, enumeration_a, stations_a)
	var placement_b: Dictionary = _make_placement(node_b, enumeration_b, stations_b)
	return {
		"enumeration_a": enumeration_a,
		"enumeration_b": enumeration_b,
		"placement_a": placement_a,
		"placement_b": placement_b,
		"node_a": node_a,
		"node_b": node_b,
		"chain_segments": all_segments_by_chain,
	}


func _make_unrelated_fixture() -> Dictionary:
	var node_a: RoadNode = _make_node(Vector3.ZERO)
	var node_b: RoadNode = _make_node(Vector3(100.0, 0.0, 0.0))
	var road_type: RoadType = _make_road_type()
	var a_far: RoadNode = _make_node(Vector3(20.0, 0.0, 0.0))
	var b_far: RoadNode = _make_node(Vector3(120.0, 0.0, 0.0))
	var segment_a: RoadSegment = _connect_line(node_a, a_far, road_type)
	var segment_b: RoadSegment = _connect_line(node_b, b_far, road_type)
	var enum_a: Dictionary = _make_enumeration(node_a, [_make_approach("a_unrelated", segment_a, true)])
	var enum_b: Dictionary = _make_enumeration(node_b, [_make_approach("b_unrelated", segment_b, true)])
	return {
		"enumeration_a": enum_a,
		"enumeration_b": enum_b,
		"placement_a": _make_placement(node_a, enum_a, {"a_unrelated": 4.0}),
		"placement_b": _make_placement(node_b, enum_b, {"b_unrelated": 4.0}),
	}


func _make_enumeration(node: RoadNode, approaches: Array[Dictionary]) -> Dictionary:
	return {
		"valid": true,
		"is_junction": true,
		"status": "enumerated",
		"node_id": node.id,
		"node": node,
		"approaches": approaches,
		"is_read_only": true,
	}


func _make_approach(approach_id: String, segment: RoadSegment, endpoint_is_start: bool) -> Dictionary:
	var path: VirtualRoadPath = VirtualPath.build(segment, endpoint_is_start)
	return {
		"approach_id": approach_id,
		"segment": segment,
		"segment_uid": segment.uid,
		"endpoint_is_start": endpoint_is_start,
		"path": path,
		"path_total_length_m": path.total_length,
		"path_stop_reason": path.stop_reason,
	}


func _make_placement(node: RoadNode, enumeration: Dictionary, stations: Dictionary) -> Dictionary:
	var results: Array[Dictionary] = []
	for approach in enumeration["approaches"]:
		var approach_id: String = str(approach["approach_id"])
		var path: VirtualRoadPath = approach["path"]
		var station_m: float = float(stations.get(approach_id, NAN))
		var position: Vector3
		var sample_source: String
		if station_m < 0.0:
			var origin: Dictionary = path.sample_at_distance(0.0)
			position = Vector3(origin["position"]) + Vector3(origin["tangent"]) * station_m
			sample_source = "finite_inward_tangent_extension"
		else:
			var sample: Dictionary = path.sample_at_distance(station_m)
			position = Vector3(sample["position"])
			sample_source = "virtual_road_path"
		results.append({
			"approach_id": approach_id,
			"placement_status": "placed",
			"boundary_station_m": station_m,
			"remaining_path_length_m": maxf(0.0, path.total_length - maxf(0.0, station_m)),
			"boundary_position": position,
			"sample_source": sample_source,
			"is_read_only": true,
		})
	return {
		"valid": true,
		"status": "placed",
		"node_id": node.id,
		"tangent_extension_m": 10.0,
		"approach_results": results,
		"approach_count": results.size(),
		"placed_approach_count": results.size(),
		"is_read_only": true,
	}


func _connect_line(
		start: RoadNode,
		finish: RoadNode,
		road_type: RoadType) -> RoadSegment:
	var curve := Curve3D.new()
	var delta: Vector3 = finish.position - start.position
	curve.add_point(start.position)
	curve.add_point(finish.position)
	curve.set_point_out(0, delta / 3.0)
	curve.set_point_in(1, -delta / 3.0)
	_curves.append(curve)
	var segment: RoadSegment = RoadSegmentScript.new()
	segment.uid = _next_segment_uid
	_next_segment_uid += 1
	segment.start_node = start
	segment.end_node = finish
	segment.road_type = road_type
	segment.curve = curve
	_segments.append(segment)
	start.add_segment_end(segment, true)
	finish.add_segment_end(segment, false)
	return segment


func _make_node(position: Vector3, is_waypoint: bool = false) -> RoadNode:
	var node: RoadNode = RoadNodeScript.new(position, _next_node_id)
	_next_node_id += 1
	node.is_waypoint = is_waypoint
	_nodes.append(node)
	return node


func _make_road_type() -> RoadType:
	var road_type: RoadType = RoadTypeScript.new()
	road_type.id = "test_road"
	road_type.display_name = "Test Road"
	road_type.lane_layout_string = "FB"
	road_type.lane_width = 3.2
	road_type.speed_limit_kmh = 50.0
	road_type.slab_thickness = 0.2
	_road_types.append(road_type)
	return road_type


func _first_pair(result: Dictionary) -> Dictionary:
	var pairs: Array = result.get("pair_results", [])
	return pairs[0] if not pairs.is_empty() else {}


func _validate(fixture: Dictionary, station_a: float, station_b: float, minimum: float) -> Dictionary:
	var placement_a: Dictionary = fixture["placement_a"]
	var placement_b: Dictionary = fixture["placement_b"]
	for record_value in placement_a.get("approach_results", []):
		var record: Dictionary = record_value
		var path_length_a: float = _path_length_for_approach(
			fixture["enumeration_a"], str(record.get("approach_id", "")))
		record["boundary_station_m"] = station_a
		record["remaining_path_length_m"] = maxf(0.0,
			path_length_a - maxf(0.0, station_a))
	for record_value in placement_b.get("approach_results", []):
		var record: Dictionary = record_value
		var path_length_b: float = _path_length_for_approach(
			fixture["enumeration_b"], str(record.get("approach_id", "")))
		record["boundary_station_m"] = station_b
		record["remaining_path_length_m"] = maxf(0.0,
			path_length_b - maxf(0.0, station_b))
	return Validator.validate_pair(
		placement_a, fixture["enumeration_a"],
		placement_b, fixture["enumeration_b"],
		{"minimum_adjacent_junction_clearance_m": minimum})


func _path_length_for_approach(enumeration: Dictionary, approach_id: String) -> float:
	for approach_value in enumeration.get("approaches", []):
		var approach: Dictionary = approach_value
		if str(approach.get("approach_id", "")) == approach_id:
			return float(approach.get("path_total_length_m", NAN))
	return NAN


func _cleanup_test_objects() -> void:
	for segment in _segments:
		if is_instance_valid(segment):
			segment.free()
	_nodes.clear()
	_curves.clear()
	_road_types.clear()


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		push_error("[FAIL] %s" % description)
		_failures += 1
