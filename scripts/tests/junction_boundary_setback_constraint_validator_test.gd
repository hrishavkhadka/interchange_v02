extends SceneTree

const Validator = preload("res://scripts/core/junction_boundary_setback_constraint_validator.gd")

var _failures: int = 0


func _initialize() -> void:
	_test_boundaries_inside_both_limits_are_accepted()
	_test_extent_at_limit_is_accepted()
	_test_extent_beyond_limit_is_rejected()
	_test_negative_station_uses_absolute_extent()
	_test_remaining_road_at_minimum_is_accepted()
	_test_remaining_road_below_minimum_is_rejected()
	_test_both_constraint_failures_are_reported()
	_test_unplaced_approach_is_not_evaluated()
	_test_invalid_placed_metrics_are_rejected_per_approach()
	_test_maximum_extent_option_is_required()
	_test_minimum_remaining_option_is_required()
	_test_invalid_threshold_values_are_rejected()
	_test_duplicate_approach_ids_invalidate_input()
	_test_non_junction_is_passthrough()
	_test_result_is_read_only_and_does_not_mutate_input()
	_test_adjacent_separation_is_explicitly_deferred()

	if _failures == 0:
		print("[junction_boundary_setback_constraint_validator] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_boundary_setback_constraint_validator] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_boundaries_inside_both_limits_are_accepted() -> void:
	var placement: Dictionary = _placement([_approach("a", 8.0, 24.0)])
	var result: Dictionary = _validate(placement, 12.0, 5.0)
	var approach: Dictionary = _find_approach(result, "a")
	_expect(bool(result.get("valid", false)), "valid placement result is accepted for constraint evaluation")
	_expect(str(approach.get("constraint_status", "")) == "accepted",
		"boundary satisfying both constraints is accepted")
	_expect(int(result.get("accepted_approach_count", 0)) == 1,
		"accepted approach is counted")
	_expect(is_equal_approx(float(approach.get("boundary_extent_from_port_m", NAN)), 8.0),
		"boundary extent is measured from the physical port")


func _test_extent_at_limit_is_accepted() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", 12.0, 20.0)]), 12.0, 5.0)
	_expect(str(_find_approach(result, "a").get("constraint_status", "")) == "accepted",
		"boundary extent exactly at the configured maximum is accepted")


func _test_extent_beyond_limit_is_rejected() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", 12.01, 20.0)]), 12.0, 5.0)
	var approach: Dictionary = _find_approach(result, "a")
	_expect(str(approach.get("constraint_status", "")) == "rejected",
		"boundary beyond maximum extent is rejected")
	_expect(approach.get("constraint_failures", []).has("maximum_junction_extent_exceeded"),
		"maximum extent rejection has a specific reason")


func _test_negative_station_uses_absolute_extent() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", -13.0, 20.0)]), 12.0, 5.0)
	var approach: Dictionary = _find_approach(result, "a")
	_expect(str(approach.get("constraint_status", "")) == "rejected",
		"negative boundary station is also bounded by maximum extent")
	_expect(is_equal_approx(float(approach.get("boundary_extent_from_port_m", NAN)), 13.0),
		"negative station extent is measured by absolute distance")


func _test_remaining_road_at_minimum_is_accepted() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", 4.0, 5.0)]), 12.0, 5.0)
	_expect(str(_find_approach(result, "a").get("constraint_status", "")) == "accepted",
		"remaining road length exactly at the minimum is accepted")


func _test_remaining_road_below_minimum_is_rejected() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", 4.0, 4.5)]), 12.0, 5.0)
	var approach: Dictionary = _find_approach(result, "a")
	_expect(str(approach.get("constraint_status", "")) == "rejected",
		"insufficient remaining virtual-chain length is rejected")
	_expect(approach.get("constraint_failures", []).has("minimum_remaining_road_length_not_met"),
		"minimum remaining-length rejection has a specific reason")


func _test_both_constraint_failures_are_reported() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", 8.0, 2.0)]), 6.0, 5.0)
	var approach: Dictionary = _find_approach(result, "a")
	var failures: Array = approach.get("constraint_failures", [])
	_expect(str(approach.get("constraint_status", "")) == "rejected",
		"approach failing both limits is rejected")
	_expect(failures.has("maximum_junction_extent_exceeded") \
			and failures.has("minimum_remaining_road_length_not_met"),
		"both constraint failures are reported rather than stopping at the first")
	_expect(result.get("status", "") == "local_constraints_failed",
		"all-failed result has an explicit status")


func _test_unplaced_approach_is_not_evaluated() -> void:
	var source: Dictionary = {
		"approach_id": "a",
		"placement_status": "no_reference",
		"reason": "no_selected_reference_candidate",
	}
	var result: Dictionary = _validate(_placement([source]), 12.0, 5.0)
	var approach: Dictionary = _find_approach(result, "a")
	_expect(str(approach.get("constraint_status", "")) == "not_evaluated",
		"approach without a placed boundary is not evaluated against numeric limits")
	_expect(int(result.get("not_evaluated_approach_count", 0)) == 1,
		"not-evaluated approach is counted separately")


func _test_invalid_placed_metrics_are_rejected_per_approach() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", NAN, 5.0)]), 12.0, 5.0)
	var approach: Dictionary = _find_approach(result, "a")
	_expect(bool(result.get("valid", false)), "one malformed approach does not invalidate the whole result")
	_expect(str(approach.get("constraint_status", "")) == "rejected",
		"non-finite boundary metric is rejected")
	_expect(approach.get("constraint_failures", []).has("boundary_extent_or_remaining_length_is_invalid"),
		"malformed boundary metric has a diagnostic")


func _test_maximum_extent_option_is_required() -> void:
	var result: Dictionary = Validator.validate(_placement([_approach("a", 4.0, 20.0)]), {
		"minimum_remaining_road_length_m": 5.0,
	})
	_expect(not bool(result.get("valid", false)), "maximum junction extent must be explicitly configured")
	_expect(str(result.get("reason", "")) == "maximum_junction_extent_m_is_required_and_must_be_finite",
		"missing maximum extent has a specific configuration error")


func _test_minimum_remaining_option_is_required() -> void:
	var result: Dictionary = Validator.validate(_placement([_approach("a", 4.0, 20.0)]), {
		"maximum_junction_extent_m": 12.0,
	})
	_expect(not bool(result.get("valid", false)), "minimum remaining road length must be explicitly configured")
	_expect(str(result.get("reason", "")) == "minimum_remaining_road_length_m_is_required_and_must_be_finite",
		"missing minimum remaining length has a specific configuration error")


func _test_invalid_threshold_values_are_rejected() -> void:
	var zero_max: Dictionary = Validator.validate(
		_placement([_approach("a", 4.0, 20.0)]), {
			"maximum_junction_extent_m": 0.0,
			"minimum_remaining_road_length_m": 5.0,
		})
	var negative_min: Dictionary = Validator.validate(
		_placement([_approach("a", 4.0, 20.0)]), {
			"maximum_junction_extent_m": 12.0,
			"minimum_remaining_road_length_m": -1.0,
		})
	var infinite_max: Dictionary = Validator.validate(
		_placement([_approach("a", 4.0, 20.0)]), {
			"maximum_junction_extent_m": INF,
			"minimum_remaining_road_length_m": 5.0,
		})
	_expect(not bool(zero_max.get("valid", false)), "zero maximum extent is rejected")
	_expect(not bool(negative_min.get("valid", false)), "negative minimum remaining length is rejected")
	_expect(not bool(infinite_max.get("valid", false)), "infinite maximum extent is rejected")


func _test_duplicate_approach_ids_invalidate_input() -> void:
	var result: Dictionary = _validate(
		_placement([_approach("a", 4.0, 20.0), _approach("a", 5.0, 19.0)]), 12.0, 5.0)
	_expect(not bool(result.get("valid", false)), "duplicate approach identities are rejected")
	_expect(str(result.get("reason", "")) == "approach_id_is_empty_or_duplicated",
		"duplicate approach identity has a specific error")


func _test_non_junction_is_passthrough() -> void:
	var result: Dictionary = Validator.validate({
		"valid": true,
		"status": "not_a_junction",
		"node_id": 41,
		"is_read_only": true,
		"approach_results": [],
	}, {})
	_expect(bool(result.get("valid", false)), "non-junction placement result is a valid passthrough")
	_expect(str(result.get("status", "")) == "not_a_junction", "non-junction status is preserved")


func _test_result_is_read_only_and_does_not_mutate_input() -> void:
	var record: Dictionary = _approach("a", -3.0, 18.0)
	var placement: Dictionary = _placement([record])
	var record_before: Dictionary = record.duplicate(true)
	var result: Dictionary = _validate(placement, 12.0, 5.0)
	_expect(bool(result.get("is_read_only", false)), "constraint result is explicitly read-only")
	_expect(record == record_before, "validation does not mutate the source approach record")
	_expect(bool(placement.get("is_read_only", false)), "source placement stays marked read-only")


func _test_adjacent_separation_is_explicitly_deferred() -> void:
	var result: Dictionary = _validate(_placement([_approach("a", 4.0, 20.0)]), 12.0, 5.0)
	_expect(not bool(result.get("adjacent_junction_separation_evaluated", true)),
		"local constraints do not claim to evaluate adjacent-junction spacing")
	_expect(str(result.get("adjacent_junction_separation_status", "")) == "deferred_to_step_7b_b2",
		"adjacent-junction pair validation is explicitly deferred to B2")
	_expect(not bool(result.get("ready_for_cross_section", true)),
		"local constraints alone do not authorize boundary cross-section construction")


func _validate(placement: Dictionary, maximum_extent_m: float, minimum_remaining_m: float) -> Dictionary:
	return Validator.validate(placement, {
		"maximum_junction_extent_m": maximum_extent_m,
		"minimum_remaining_road_length_m": minimum_remaining_m,
	})


func _placement(approaches: Array) -> Dictionary:
	return {
		"valid": true,
		"status": "placed",
		"node_id": 123,
		"approach_results": approaches,
		"approach_count": approaches.size(),
		"placed_approach_count": approaches.size(),
		"is_read_only": true,
	}


func _approach(approach_id: String, boundary_station_m: float, remaining_path_length_m: float) -> Dictionary:
	return {
		"approach_id": approach_id,
		"placement_status": "placed",
		"boundary_station_m": boundary_station_m,
		"remaining_path_length_m": remaining_path_length_m,
		"is_read_only": true,
	}


func _find_approach(result: Dictionary, approach_id: String) -> Dictionary:
	for approach_value in result.get("approach_results", []):
		if str(approach_value.get("approach_id", "")) == approach_id:
			return approach_value
	return {}


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] %s" % description)
	else:
		push_error("[FAIL] %s" % description)
		_failures += 1
