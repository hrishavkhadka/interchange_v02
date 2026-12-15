class_name JunctionBoundaryLiveDiagnosticPipeline
extends RefCounted

## Read-only graph-wide orchestration for the completed Step 6–7 calculation
## pipeline. It snapshots the supplied RoadGraph nodes, evaluates each actual
## junction, validates paired adjacent-junction chains, and prepares renderer
## snapshots. It never modifies graph topology, source curves, road meshes, or
## junction meshes.

const Enumerator = preload("res://scripts/core/junction_lane_pair_enumerator.gd")
const GeometryEvaluator = preload("res://scripts/core/junction_lane_pair_geometry_evaluator.gd")
const Consolidator = preload("res://scripts/core/junction_lane_candidate_consolidator.gd")
const BoundarySelector = preload("res://scripts/core/junction_boundary_candidate_selector.gd")
const SetbackPlacer = preload("res://scripts/core/junction_boundary_setback_placer.gd")
const LocalConstraintValidator = preload("res://scripts/core/junction_boundary_setback_constraint_validator.gd")
const AdjacentClearanceValidator = preload("res://scripts/core/junction_adjacent_boundary_clearance_validator.gd")
const CrossSectionBuilder = preload("res://scripts/core/junction_boundary_cross_section_builder.gd")

const DEFAULT_SETBACK_DISTANCE_M: float = 2.0
const DEFAULT_VERTICAL_TOLERANCE_M: float = 5.0
const DEFAULT_MAX_CHAIN_SEGMENTS: int = 256
const EPSILON: float = 0.000001


## Runs the complete read-only Step 6–7 pipeline against a snapshot of graph
## nodes. Required options:
## - max_search_radius_m
## - tangent_extension_m
## - maximum_junction_extent_m
## - minimum_remaining_road_length_m
## - minimum_adjacent_junction_clearance_m
## Optional options: setback_distance_m, vertical_tolerance_m,
## max_chain_segments, geometry_options, selection_options.
##
## The search disk for each junction is centred at its logical RoadNode.position.
## Extent and clearance policies are deliberately required caller inputs; this
## class does not introduce project-wide policy defaults.
static func analyze_nodes(graph_nodes: Array, options: Dictionary) -> Dictionary:
	var config: Dictionary = _validate_options(options)
	if not bool(config.get("valid", false)):
		return _invalid_result(str(config.get("reason", "live_diagnostic_options_are_invalid")))

	var node_snapshot: Dictionary = _prepare_node_snapshot(graph_nodes)
	if not bool(node_snapshot.get("valid", false)):
		return _invalid_result(str(node_snapshot.get("reason", "road_graph_node_snapshot_is_invalid")))
	var ordered_nodes: Array[RoadNode] = node_snapshot["nodes"]
	var node_count: int = ordered_nodes.size()
	var detected_junctions: Array[Dictionary] = []
	var junction_records: Array[Dictionary] = []
	var unresolved_node_enumerations: Array[RoadNode] = []
	var node_errors: Array[Dictionary] = []
	var skipped_non_junction_count: int = 0
	var indeterminate_node_count: int = 0

	var max_chain_segments: int = int(config["max_chain_segments"])
	var search_radius_m: float = float(config["max_search_radius_m"])
	var tangent_extension_m: float = float(config["tangent_extension_m"])
	var vertical_tolerance_m: float = float(config["vertical_tolerance_m"])
	var geometry_options: Dictionary = config["geometry_options"].duplicate(true)
	geometry_options["vertical_tolerance_m"] = vertical_tolerance_m
	var selection_options: Dictionary = config["selection_options"].duplicate(true)
	var setback_options: Dictionary = {"setback_distance_m": float(config["setback_distance_m"])}
	var local_options: Dictionary = {
		"maximum_junction_extent_m": float(config["maximum_junction_extent_m"]),
		"minimum_remaining_road_length_m": float(config["minimum_remaining_road_length_m"]),
	}
	var adjacent_options: Dictionary = {
		"minimum_adjacent_junction_clearance_m": float(
			config["minimum_adjacent_junction_clearance_m"]),
	}

	for node in ordered_nodes:
		var enumeration: Dictionary = Enumerator.enumerate(node, max_chain_segments)
		if not bool(enumeration.get("valid", false)):
			var reason: String = str(enumeration.get("reason", "junction_enumeration_failed"))
			var classification: String = str(enumeration.get("classification", ""))
			if classification == "indeterminate":
				indeterminate_node_count += 1
			unresolved_node_enumerations.append(node)
			node_errors.append(_stage_error(node.id, "enumeration", reason))
			continue
		if not bool(enumeration.get("is_junction", false)):
			skipped_non_junction_count += 1
			continue

		detected_junctions.append({
			"node": node,
			"node_id": node.id,
			"enumeration_result": enumeration,
		})
		var search_center: Vector3 = node.position
		var evaluation: Dictionary = GeometryEvaluator.evaluate(
			enumeration, search_center, search_radius_m,
			tangent_extension_m, geometry_options)
		if not bool(evaluation.get("valid", false)):
			node_errors.append(_stage_error(
				node.id, "geometry_evaluation",
				str(evaluation.get("reason", "geometry_evaluation_failed"))))
			continue

		var consolidated: Dictionary = Consolidator.consolidate(evaluation, geometry_options)
		if not bool(consolidated.get("valid", false)):
			node_errors.append(_stage_error(
				node.id, "candidate_consolidation",
				str(consolidated.get("reason", "candidate_consolidation_failed"))))
			continue

		var selection: Dictionary = BoundarySelector.select(
			enumeration, consolidated, selection_options)
		if not bool(selection.get("valid", false)):
			node_errors.append(_stage_error(
				node.id, "boundary_selection",
				str(selection.get("reason", "boundary_selection_failed"))))
			continue

		var placement: Dictionary = SetbackPlacer.place(
			selection, enumeration, setback_options)
		if not bool(placement.get("valid", false)):
			node_errors.append(_stage_error(
				node.id, "setback_placement",
				str(placement.get("reason", "setback_placement_failed"))))
			continue

		var local_constraints: Dictionary = LocalConstraintValidator.validate(
			placement, local_options)
		if not bool(local_constraints.get("valid", false)):
			node_errors.append(_stage_error(
				node.id, "local_setback_constraints",
				str(local_constraints.get("reason", "local_constraint_validation_failed"))))
			continue

		junction_records.append({
			"node": node,
			"node_id": node.id,
			"search_center": search_center,
			"enumeration_result": enumeration,
			"geometry_evaluation_result": evaluation,
			"consolidation_result": consolidated,
			"selection_result": selection,
			"placement_result": placement,
			"local_constraint_result": local_constraints,
			"adjacent_clearance_results": [],
			"adjacent_scan_errors": [],
			"cross_section_result": {},
		})

	# Keep a map only for junctions whose Steps 6–7A/B1 snapshots are complete.
	# A junction that failed earlier must not be silently ignored as a neighbour:
	# any successfully analysed approach reaching that node remains not evaluated.
	var successful_record_by_id: Dictionary = {}
	for record_value in junction_records:
		var record: Dictionary = record_value
		successful_record_by_id[int(record["node_id"])] = record

	var adjacent_pair_scan_count: int = 0
	for record_value in junction_records:
		var current_record: Dictionary = record_value
		var current_node: RoadNode = current_record["node"]
		var current_enumeration: Dictionary = current_record["enumeration_result"]
		for unresolved_node in unresolved_node_enumerations:
			if _has_approach_reaching_node(current_enumeration, unresolved_node):
				_append_adjacent_scan_error(
					current_record, unresolved_node.id,
					"opposite_endpoint_junction_classification_is_indeterminate")
		for failed_node_value in detected_junctions:
			var failed_node_record: Dictionary = failed_node_value
			var failed_node: RoadNode = failed_node_record["node"]
			if failed_node == current_node or successful_record_by_id.has(failed_node.id):
				continue
			if _has_approach_reaching_node(current_enumeration, failed_node):
				_append_adjacent_scan_error(
					current_record, failed_node.id,
					"opposite_junction_pipeline_did_not_produce_a_complete_B2_snapshot")

	# Only pairs with a virtual approach terminating at the opposite junction
	# need the exact reverse-chain B2 validation. This topology prefilter avoids
	# a quadratic sequence of empty checks for unrelated junctions.
	for index_a in range(detected_junctions.size()):
		var detected_a: Dictionary = detected_junctions[index_a]
		for index_b in range(index_a + 1, detected_junctions.size()):
			var detected_b: Dictionary = detected_junctions[index_b]
			var node_a: RoadNode = detected_a["node"]
			var node_b: RoadNode = detected_b["node"]
			var enumeration_a: Dictionary = detected_a["enumeration_result"]
			var enumeration_b: Dictionary = detected_b["enumeration_result"]
			if not _has_approach_reaching_node(enumeration_a, node_b) \
					and not _has_approach_reaching_node(enumeration_b, node_a):
				continue
			adjacent_pair_scan_count += 1

			if not successful_record_by_id.has(node_a.id) or not successful_record_by_id.has(node_b.id):
				if successful_record_by_id.has(node_a.id):
					_append_adjacent_scan_error(
						successful_record_by_id[node_a.id], node_b.id,
						"opposite_junction_pipeline_did_not_produce_a_complete_B2_snapshot")
				if successful_record_by_id.has(node_b.id):
					_append_adjacent_scan_error(
						successful_record_by_id[node_b.id], node_a.id,
						"opposite_junction_pipeline_did_not_produce_a_complete_B2_snapshot")
				continue

			var record_a: Dictionary = successful_record_by_id[node_a.id]
			var record_b: Dictionary = successful_record_by_id[node_b.id]
			var adjacent_result: Dictionary = AdjacentClearanceValidator.validate_pair(
				record_a["placement_result"], enumeration_a,
				record_b["placement_result"], enumeration_b,
				adjacent_options)
			if not bool(adjacent_result.get("valid", false)):
				var pair_reason: String = str(adjacent_result.get(
					"reason", "adjacent_clearance_validation_failed"))
				_append_adjacent_scan_error(record_a, node_b.id, pair_reason)
				_append_adjacent_scan_error(record_b, node_a.id, pair_reason)
				continue
			var adjacent_a: Array = record_a["adjacent_clearance_results"]
			adjacent_a.append(adjacent_result)
			record_a["adjacent_clearance_results"] = adjacent_a
			var adjacent_b: Array = record_b["adjacent_clearance_results"]
			adjacent_b.append(adjacent_result)
			record_b["adjacent_clearance_results"] = adjacent_b

	var cross_section_results: Array[Dictionary] = []
	var selection_results: Array[Dictionary] = []
	var placement_results: Array[Dictionary] = []
	var consolidated_results: Array[Dictionary] = []
	var adjacent_clearance_results: Array[Dictionary] = []
	var cross_section_failure_count: int = 0
	for record_value in junction_records:
		var record: Dictionary = record_value
		var node_id: int = int(record["node_id"])
		for adjacent_value in record["adjacent_clearance_results"]:
			# Store each pair once in the top-level collection; both node records
			# keep their local reference for the 7C builder.
			var adjacent_result: Dictionary = adjacent_value
			if not _result_reference_in_array(adjacent_clearance_results, adjacent_result):
				adjacent_clearance_results.append(adjacent_result)

		var scan_errors: Array = record["adjacent_scan_errors"]
		if not scan_errors.is_empty():
			node_errors.append(_stage_error(
				node_id, "adjacent_clearance_scan",
				"one_or_more_adjacent_junction_pairs_could_not_be_validated", {
					"pair_errors": scan_errors.duplicate(true),
				}))
			cross_section_failure_count += 1
			continue

		var cross_section: Dictionary = CrossSectionBuilder.build(
			record["placement_result"],
			record["enumeration_result"],
			record["local_constraint_result"],
			record["adjacent_clearance_results"],
			{"adjacent_pair_scan_complete": true})
		if not bool(cross_section.get("valid", false)):
			node_errors.append(_stage_error(
				node_id, "cross_section",
				str(cross_section.get("reason", "cross_section_build_failed"))))
			cross_section_failure_count += 1
			continue
		record["cross_section_result"] = cross_section
		cross_section_results.append(cross_section)
		selection_results.append(record["selection_result"])
		placement_results.append(record["placement_result"])
		consolidated_results.append(record["consolidation_result"])

	var failed_node_ids: Dictionary = {}
	for error_value in node_errors:
		var error: Dictionary = error_value
		failed_node_ids[int(error.get("node_id", -1))] = true
	var successful_junction_count: int = cross_section_results.size()
	var status: String = "complete"
	if detected_junctions.is_empty():
		# Do not report "no_junctions" when nodes failed enumeration. A malformed
		# forced-junction record, for example, is unresolved rather than absent.
		status = "classification_incomplete" if indeterminate_node_count > 0 or not node_errors.is_empty() else "no_junctions"
	elif not node_errors.is_empty() or cross_section_failure_count > 0:
		status = "partially_analyzed" if successful_junction_count > 0 else "analysis_failed"
	elif successful_junction_count == 0:
		status = "no_cross_section_snapshots"

	var summary: Dictionary = {
		"graph_node_count": node_count,
		"junction_count": detected_junctions.size(),
		"pre_adjacent_scan_junction_count": junction_records.size(),
		"pipeline_completed_junction_count": successful_junction_count,
		"cross_section_snapshot_count": cross_section_results.size(),
		"skipped_non_junction_count": skipped_non_junction_count,
		"indeterminate_node_count": indeterminate_node_count,
		"failed_node_count": failed_node_ids.size(),
		"node_error_count": node_errors.size(),
		"adjacent_pair_scan_count": adjacent_pair_scan_count,
		"adjacent_pair_result_count": adjacent_clearance_results.size(),
		"cross_section_failure_count": cross_section_failure_count,
		"status": status,
		"is_read_only": true,
		"ready_for_patch": false,
	}
	return {
		"valid": true,
		"status": status,
		"summary": summary,
		"graph_node_count": node_count,
		"junction_count": detected_junctions.size(),
		"pre_adjacent_scan_junction_count": junction_records.size(),
		"pipeline_completed_junction_count": successful_junction_count,
		"skipped_non_junction_count": skipped_non_junction_count,
		"indeterminate_node_count": indeterminate_node_count,
		"node_errors": node_errors,
		"junction_results": junction_records,
		"cross_section_results": cross_section_results,
		"selection_results": selection_results,
		"placement_results": placement_results,
		"consolidated_results": consolidated_results,
		"adjacent_clearance_results": adjacent_clearance_results,
		"ready_for_patch": false,
		"is_read_only": true,
	}


static func _validate_options(options: Dictionary) -> Dictionary:
	var required_positive: Array[String] = [
		"max_search_radius_m", "tangent_extension_m", "maximum_junction_extent_m"]
	for key in required_positive:
		var positive_value: Variant = options.get(key, null)
		if not _is_finite_number(positive_value) or float(positive_value) <= EPSILON:
			return {"valid": false, "reason": "%s_must_be_supplied_as_a_positive_finite_value" % key}
	var required_non_negative: Array[String] = [
		"minimum_remaining_road_length_m", "minimum_adjacent_junction_clearance_m"]
	for key in required_non_negative:
		var non_negative_value: Variant = options.get(key, null)
		if not _is_finite_number(non_negative_value) or float(non_negative_value) < 0.0:
			return {"valid": false, "reason": "%s_must_be_supplied_as_a_non_negative_finite_value" % key}

	var setback_distance: float = float(options.get("setback_distance_m", DEFAULT_SETBACK_DISTANCE_M))
	var vertical_tolerance: float = float(options.get("vertical_tolerance_m", DEFAULT_VERTICAL_TOLERANCE_M))
	var max_chain_segments: int = int(options.get("max_chain_segments", DEFAULT_MAX_CHAIN_SEGMENTS))
	if not _is_finite_float(setback_distance) or setback_distance < 0.0:
		return {"valid": false, "reason": "setback_distance_m_must_be_finite_and_non_negative"}
	if not _is_finite_float(vertical_tolerance) or vertical_tolerance < 0.0:
		return {"valid": false, "reason": "vertical_tolerance_m_must_be_finite_and_non_negative"}
	if max_chain_segments < 1 or max_chain_segments > 256:
		return {"valid": false, "reason": "max_chain_segments_must_be_between_1_and_256"}

	var geometry_options_value: Variant = options.get("geometry_options", {})
	var selection_options_value: Variant = options.get("selection_options", {})
	if typeof(geometry_options_value) != TYPE_DICTIONARY \
			or typeof(selection_options_value) != TYPE_DICTIONARY:
		return {"valid": false, "reason": "nested_geometry_and_selection_options_must_be_dictionaries"}
	return {
		"valid": true,
		"max_search_radius_m": float(options["max_search_radius_m"]),
		"tangent_extension_m": float(options["tangent_extension_m"]),
		"maximum_junction_extent_m": float(options["maximum_junction_extent_m"]),
		"minimum_remaining_road_length_m": float(options["minimum_remaining_road_length_m"]),
		"minimum_adjacent_junction_clearance_m": float(options["minimum_adjacent_junction_clearance_m"]),
		"setback_distance_m": setback_distance,
		"vertical_tolerance_m": vertical_tolerance,
		"max_chain_segments": max_chain_segments,
		"geometry_options": geometry_options_value,
		"selection_options": selection_options_value,
	}


static func _prepare_node_snapshot(graph_nodes: Array) -> Dictionary:
	var nodes: Array[RoadNode] = []
	var seen_ids: Dictionary = {}
	for value in graph_nodes:
		if not (value is RoadNode) or not is_instance_valid(value):
			return {"valid": false, "reason": "graph_node_snapshot_contains_an_invalid_node"}
		var node: RoadNode = value
		if node.id < 0 or seen_ids.has(node.id):
			return {"valid": false, "reason": "graph_node_snapshot_has_a_negative_or_duplicate_node_id"}
		seen_ids[node.id] = true
		nodes.append(node)
	nodes.sort_custom(func(a: RoadNode, b: RoadNode) -> bool:
		return a.id < b.id)
	return {"valid": true, "nodes": nodes}


static func _has_approach_reaching_node(enumeration_result: Dictionary, target_node: RoadNode) -> bool:
	for approach_value in enumeration_result.get("approaches", []):
		if not (approach_value is Dictionary):
			continue
		var approach: Dictionary = approach_value
		var path_value: Variant = approach.get("path")
		if path_value is VirtualRoadPath and is_instance_valid(path_value):
			var path: VirtualRoadPath = path_value
			if path.stop_node == target_node:
				return true
	return false


static func _append_adjacent_scan_error(
		record: Dictionary,
		other_node_id: int,
		reason: String) -> void:
	var errors: Array = record.get("adjacent_scan_errors", [])
	for existing_value in errors:
		if existing_value is Dictionary \
				and int(existing_value.get("other_node_id", -1)) == other_node_id \
				and str(existing_value.get("reason", "")) == reason:
			return
	errors.append({"other_node_id": other_node_id, "reason": reason})
	record["adjacent_scan_errors"] = errors


static func _result_reference_in_array(results: Array, candidate: Dictionary) -> bool:
	for value in results:
		if value is Dictionary and int(value.get("node_id_a", -1)) == int(candidate.get("node_id_a", -2)) \
				and int(value.get("node_id_b", -1)) == int(candidate.get("node_id_b", -2)):
			return true
	return false


static func _stage_error(
		node_id: int,
		stage: String,
		reason: String,
		details: Dictionary = {}) -> Dictionary:
	return {
		"node_id": node_id,
		"stage": stage,
		"reason": reason,
		"details": details.duplicate(true),
		"is_read_only": true,
	}


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"status": "invalid_input",
		"reason": reason,
		"node_errors": [],
		"cross_section_results": [],
		"is_read_only": true,
		"ready_for_patch": false,
	}


static func _is_finite_number(value: Variant) -> bool:
	if typeof(value) != TYPE_FLOAT and typeof(value) != TYPE_INT:
		return false
	return _is_finite_float(float(value))


static func _is_finite_float(value: float) -> bool:
	return not is_nan(value) and not is_inf(value)
