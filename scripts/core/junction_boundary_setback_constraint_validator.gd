class_name JunctionBoundarySetbackConstraintValidator
extends RefCounted

## Read-only Step 7B-B1 validation of the Step 7B-A boundary stations against
## caller-supplied maximum extent and minimum remaining-road constraints.
## Thresholds are required inputs: the rebuild plan has not selected project-wide
## defaults. Adjacent-junction boundary-to-boundary spacing is a separate B2 pass.

const DISTANCE_TOLERANCE_M: float = 0.001


## Validates an existing Step 7B-A result without changing it.
## Required options:
## - maximum_junction_extent_m: positive limit on abs(boundary_station_m).
## - minimum_remaining_road_length_m: non-negative minimum distance from the
##   placed boundary to the end of its continuous VirtualRoadPath.
static func validate(
		placement_result: Dictionary,
		options: Dictionary = {}) -> Dictionary:
	if not bool(placement_result.get("valid", false)):
		return _invalid_result("setback_placement_result_is_invalid")
	if not bool(placement_result.get("is_read_only", false)):
		return _invalid_result("setback_placement_result_must_be_read_only")

	var node_id: int = int(placement_result.get("node_id", -1))
	if str(placement_result.get("status", "")) == "not_a_junction":
		return {
			"valid": true,
			"status": "not_a_junction",
			"node_id": node_id,
			"approach_results": [],
			"approach_count": 0,
			"placed_approach_count": 0,
			"accepted_approach_count": 0,
			"rejected_approach_count": 0,
			"not_evaluated_approach_count": 0,
			"adjacent_junction_separation_evaluated": false,
			"ready_for_cross_section": false,
			"is_read_only": true,
		}

	var extent_value: Variant = options.get("maximum_junction_extent_m", null)
	if not _is_numeric_finite(extent_value):
		return _invalid_result("maximum_junction_extent_m_is_required_and_must_be_finite")
	var maximum_extent_m: float = float(extent_value)
	if maximum_extent_m <= 0.0:
		return _invalid_result("maximum_junction_extent_m_must_be_positive")

	var remaining_value: Variant = options.get("minimum_remaining_road_length_m", null)
	if not _is_numeric_finite(remaining_value):
		return _invalid_result("minimum_remaining_road_length_m_is_required_and_must_be_finite")
	var minimum_remaining_m: float = float(remaining_value)
	if minimum_remaining_m < 0.0:
		return _invalid_result("minimum_remaining_road_length_m_must_be_non_negative")

	var approaches_value: Variant = placement_result.get("approach_results")
	if typeof(approaches_value) != TYPE_ARRAY:
		return _invalid_result("setback_placement_result_has_no_approach_results_array")

	var approach_results: Array[Dictionary] = []
	var seen_approach_ids: Dictionary = {}
	var placed_count: int = 0
	var accepted_count: int = 0
	var rejected_count: int = 0
	var not_evaluated_count: int = 0

	for approach_value in approaches_value:
		if not (approach_value is Dictionary):
			return _invalid_result("setback_result_contains_a_non_dictionary_approach")
		var approach: Dictionary = approach_value
		var approach_id: String = str(approach.get("approach_id", ""))
		if approach_id.is_empty() or seen_approach_ids.has(approach_id):
			return _invalid_result("approach_id_is_empty_or_duplicated")
		seen_approach_ids[approach_id] = true

		var checked: Dictionary = approach.duplicate(false)
		var placement_status: String = str(approach.get("placement_status", ""))
		if placement_status != "placed":
			checked["constraint_status"] = "not_evaluated"
			checked["constraint_failures"] = []
			checked["constraint_checks"] = []
			checked["constraint_reason"] = "boundary_was_not_placed"
			not_evaluated_count += 1
			approach_results.append(checked)
			continue

		placed_count += 1
		var station_value: Variant = approach.get("boundary_station_m", null)
		var remaining_length_value: Variant = approach.get("remaining_path_length_m", null)
		if not _is_numeric_finite(station_value) \
				or not _is_numeric_finite(remaining_length_value) \
				or float(remaining_length_value) < -DISTANCE_TOLERANCE_M:
			checked["constraint_status"] = "rejected"
			checked["constraint_failures"] = ["boundary_extent_or_remaining_length_is_invalid"]
			checked["constraint_checks"] = []
			checked["constraint_reason"] = "boundary_extent_or_remaining_length_is_invalid"
			rejected_count += 1
			approach_results.append(checked)
			continue

		var boundary_station_m: float = float(station_value)
		var remaining_road_length_m: float = maxf(0.0, float(remaining_length_value))
		var boundary_extent_m: float = absf(boundary_station_m)
		var extent_passed: bool = boundary_extent_m <= maximum_extent_m + DISTANCE_TOLERANCE_M
		var remaining_passed: bool = remaining_road_length_m + DISTANCE_TOLERANCE_M \
				>= minimum_remaining_m
		var checks: Array[Dictionary] = [
			{
				"constraint_id": "maximum_junction_extent",
				"passed": extent_passed,
				"measured_m": boundary_extent_m,
				"limit_m": maximum_extent_m,
			},
			{
				"constraint_id": "minimum_remaining_road_length",
				"passed": remaining_passed,
				"measured_m": remaining_road_length_m,
				"minimum_m": minimum_remaining_m,
			},
		]
		var failures: Array[String] = []
		if not extent_passed:
			failures.append("maximum_junction_extent_exceeded")
		if not remaining_passed:
			failures.append("minimum_remaining_road_length_not_met")

		checked["boundary_extent_from_port_m"] = boundary_extent_m
		checked["remaining_road_length_checked_m"] = remaining_road_length_m
		checked["constraint_checks"] = checks
		checked["constraint_failures"] = failures
		checked["constraint_status"] = "accepted" if failures.is_empty() else "rejected"
		var failure_reason_parts := PackedStringArray()
		for failure in failures:
			failure_reason_parts.append(failure)
		checked["constraint_reason"] = ";".join(failure_reason_parts)
		if failures.is_empty():
			accepted_count += 1
		else:
			rejected_count += 1
		approach_results.append(checked)

	var status: String = "no_placed_approaches"
	if placed_count > 0:
		if rejected_count == 0 and not_evaluated_count == 0:
			status = "local_constraints_passed"
		elif accepted_count == 0:
			status = "local_constraints_failed"
		else:
			status = "local_constraints_partially_passed"

	return {
		"valid": true,
		"status": status,
		"node_id": node_id,
		"maximum_junction_extent_m": maximum_extent_m,
		"minimum_remaining_road_length_m": minimum_remaining_m,
		"approach_results": approach_results,
		"approach_count": approach_results.size(),
		"placed_approach_count": placed_count,
		"accepted_approach_count": accepted_count,
		"rejected_approach_count": rejected_count,
		"not_evaluated_approach_count": not_evaluated_count,
		"adjacent_junction_separation_evaluated": false,
		"adjacent_junction_separation_status": "deferred_to_step_7b_b2",
		"ready_for_cross_section": false,
		"is_read_only": true,
	}


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"approach_results": [],
		"approach_count": 0,
		"placed_approach_count": 0,
		"accepted_approach_count": 0,
		"rejected_approach_count": 0,
		"not_evaluated_approach_count": 0,
		"adjacent_junction_separation_evaluated": false,
		"ready_for_cross_section": false,
		"is_read_only": true,
	}


static func _is_numeric_finite(value: Variant) -> bool:
	if typeof(value) != TYPE_INT and typeof(value) != TYPE_FLOAT:
		return false
	var number: float = float(value)
	return not is_nan(number) and not is_inf(number)
