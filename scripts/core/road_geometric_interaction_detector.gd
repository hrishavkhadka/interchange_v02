class_name RoadGeometricInteractionDetector
extends RefCounted

## Read-only geometric candidate detection for a proposed road.
## Step 4B1 detects projected centreline crossings. Step 4B2 detects physical
## road-footprint overlap, including parallel/offset roads, and classifies the
## vertical relationship within each overlap region. Existing-junction entry
## is implemented separately in Step 4B3.

const DEFAULT_SAMPLE_STEP_M: float = 0.75
const MIN_SAMPLE_STEP_M: float = 0.1
const MAX_SAMPLES_PER_CURVE: int = 8192
const BROAD_PHASE_PADDING_M: float = 0.05
const PARALLEL_EPSILON: float = 0.0000001
const INTERSECTION_RESIDUAL_TOLERANCE_M: float = 0.05
const DEDUPLICATION_TOLERANCE_M: float = 0.15
const DEFAULT_GRADE_SEPARATION_CLEARANCE_M: float = 5.0
const NEWTON_MAX_ITERATIONS: int = 16
const NEWTON_MAX_DISTANCE_STEP_M: float = 2.0
const DEFAULT_MIN_FOOTPRINT_OVERLAP_AREA_M2: float = 0.25
const DEFAULT_MIN_FOOTPRINT_OVERLAP_DEPTH_M: float = 0.05
const DEFAULT_FOOTPRINT_SAMPLE_SPACING_M: float = 2.0
const DEFAULT_FOOTPRINT_HEIGHT_SAMPLE_STEP_M: float = 0.5
const MAX_HEIGHT_SAMPLES_PER_OVERLAP_REGION: int = 512
const DEFAULT_JUNCTION_ATTACHMENT_VERTICAL_TOLERANCE_M: float = 3.5
const DEFAULT_JUNCTION_ENDPOINT_EDGE_TOLERANCE_M: float = 0.25
const DEFAULT_MIN_JUNCTION_OVERLAP_AREA_M2: float = DEFAULT_MIN_FOOTPRINT_OVERLAP_AREA_M2
const DEFAULT_MIN_JUNCTION_OVERLAP_DEPTH_M: float = DEFAULT_MIN_FOOTPRINT_OVERLAP_DEPTH_M
const DEFAULT_JUNCTION_PAIR_DIAGNOSTIC_RADIUS_M: float = 100.0


## Returns all projected centreline crossings between `candidate_curve` and the
## supplied existing RoadSegments. The graph and source curves are not changed.
##
## Options:
## - sample_step_m: coarse chord spacing used only to locate candidate intervals.
## - grade_separation_clearance_m: vertical clearance at/above which a crossing
##   is treated as grade-separated (default: the project's existing 5.0 m rule).
##
## Every returned candidate retains both curve positions and arc-length stations.
## A grade-separated crossing is reported for diagnostics but is not a junction
## candidate. Mere proximity / near misses are not returned in this substep.
static func detect_centerline_interactions(
		candidate_curve: Curve3D,
		existing_segments: Array,
		options: Dictionary = {}) -> Dictionary:
	if candidate_curve == null or candidate_curve.point_count < 2:
		return _invalid_result("candidate_curve_is_invalid")

	var sample_step: float = maxf(
		MIN_SAMPLE_STEP_M,
		float(options.get("sample_step_m", DEFAULT_SAMPLE_STEP_M)))
	var grade_clearance: float = maxf(
		0.0,
		float(options.get(
			"grade_separation_clearance_m", DEFAULT_GRADE_SEPARATION_CLEARANCE_M)))
	var candidate_length: float = CurveMath.get_arc_length(candidate_curve)
	if candidate_length <= 0.0001:
		return _invalid_result("candidate_curve_has_no_length")

	var candidate_bounds: Rect2 = _curve_control_bounds_xz(candidate_curve).grow(
		BROAD_PHASE_PADDING_M)
	var candidate_samples: Array[Dictionary] = _sample_curve(candidate_curve, candidate_length, sample_step)
	if candidate_samples.size() < 2:
		return _invalid_result("candidate_curve_could_not_be_sampled")

	var candidates: Array[Dictionary] = []
	var segments_checked: int = 0
	var broad_phase_rejected: int = 0
	var invalid_segments: int = 0
	var duplicate_segments: Dictionary = {}

	for segment_value in existing_segments:
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			invalid_segments += 1
			continue
		var existing_segment: RoadSegment = segment_value
		var instance_id: int = existing_segment.get_instance_id()
		if duplicate_segments.has(instance_id):
			continue
		duplicate_segments[instance_id] = true
		if existing_segment.curve == null or existing_segment.curve.point_count < 2:
			invalid_segments += 1
			continue

		var existing_curve: Curve3D = existing_segment.curve
		var existing_bounds: Rect2 = _curve_control_bounds_xz(existing_curve).grow(
			BROAD_PHASE_PADDING_M)
		if not candidate_bounds.intersects(existing_bounds, true):
			broad_phase_rejected += 1
			continue

		var existing_length: float = CurveMath.get_arc_length(existing_curve)
		if existing_length <= 0.0001:
			invalid_segments += 1
			continue
		var existing_samples: Array[Dictionary] = _sample_curve(
			existing_curve, existing_length, sample_step)
		if existing_samples.size() < 2:
			invalid_segments += 1
			continue

		segments_checked += 1
		var segment_candidates: Array[Dictionary] = _find_curve_polyline_crossings(
			candidate_curve,
			existing_curve,
			candidate_length,
			existing_length,
			candidate_samples,
			existing_samples,
			grade_clearance,
			existing_segment)
		for candidate in segment_candidates:
			if not _contains_duplicate_candidate(candidates, candidate):
				candidates.append(candidate)

	candidates.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		return float(a["candidate_distance_m"]) < float(b["candidate_distance_m"])
	)
	return {
		"valid": true,
		"candidates": candidates,
		"candidate_count": candidates.size(),
		"segments_checked": segments_checked,
		"broad_phase_rejected": broad_phase_rejected,
		"invalid_segments": invalid_segments,
		"sample_step_m": sample_step,
		"grade_separation_clearance_m": grade_clearance,
		"read_only": true,
	}


## Detects top-down physical road-surface overlap between a proposed road and
## existing segments. Unlike centreline crossing detection, this also finds
## same-level parallel/offset approaches whose centre lines never intersect.
## The result is diagnostic only: it does not approve placement or change the graph.
##
## Options:
## - minimum_overlap_area_m2: ignore smaller polygon intersections as boundary
##   slivers (default: 0.25 m^2).
## - minimum_overlap_depth_m: ignore long, very thin boundary slivers using the
##   polygon's area/perimeter effective thickness (default: 0.05 m).
## - grade_separation_clearance_m: same threshold as Step 4B1 (default: 5.0 m).
## - height_sample_step_m: baked centreline spacing for height projection.
## - max_height_samples_per_region: caps elevation samples for large overlap regions.
static func detect_footprint_overlaps(
		candidate_curve: Curve3D,
		candidate_road_type: RoadType,
		existing_segments: Array,
		options: Dictionary = {}) -> Dictionary:
	if candidate_curve == null or candidate_curve.point_count < 2:
		return _invalid_result("candidate_curve_is_invalid")
	if candidate_road_type == null or candidate_road_type.total_width() <= 0.0:
		return _invalid_result("candidate_road_type_is_invalid")
	var candidate_length: float = candidate_curve.get_baked_length()
	if candidate_length <= 0.0001:
		return _invalid_result("candidate_curve_has_no_length")

	var minimum_area: float = maxf(
		0.0, float(options.get("minimum_overlap_area_m2", DEFAULT_MIN_FOOTPRINT_OVERLAP_AREA_M2)))
	var minimum_depth: float = maxf(
		0.0, float(options.get("minimum_overlap_depth_m", DEFAULT_MIN_FOOTPRINT_OVERLAP_DEPTH_M)))
	var grade_clearance: float = maxf(
		0.0, float(options.get(
			"grade_separation_clearance_m", DEFAULT_GRADE_SEPARATION_CLEARANCE_M)))
	var height_sample_step: float = maxf(
		0.1, float(options.get("height_sample_step_m", DEFAULT_FOOTPRINT_HEIGHT_SAMPLE_STEP_M)))
	var max_height_samples: int = clampi(
		int(options.get("max_height_samples_per_region", MAX_HEIGHT_SAMPLES_PER_OVERLAP_REGION)),
		1, 4096)

	var candidate_footprint: PackedVector2Array = RoadSegment.build_footprint_xz(
		candidate_curve,
		candidate_road_type.total_width(),
		DEFAULT_FOOTPRINT_SAMPLE_SPACING_M)
	if candidate_footprint.size() < 3:
		return _invalid_result("candidate_footprint_is_invalid")
	var candidate_bounds: Rect2 = _polygon_bounds(candidate_footprint)
	var candidate_height_polyline: Dictionary = _build_height_polyline(
		candidate_curve, height_sample_step)
	if not bool(candidate_height_polyline.get("valid", false)):
		return _invalid_result("candidate_height_geometry_is_invalid")

	var candidates: Array[Dictionary] = []
	var segments_checked: int = 0
	var broad_phase_rejected: int = 0
	var invalid_segments: int = 0
	var duplicate_segments: int = 0
	var overlap_regions_tested: int = 0
	var ignored_slivers: int = 0
	var unclassified_regions: int = 0
	var seen_segments: Dictionary = {}

	for segment_value in existing_segments:
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			invalid_segments += 1
			continue
		var existing_segment: RoadSegment = segment_value
		var instance_id: int = existing_segment.get_instance_id()
		if seen_segments.has(instance_id):
			duplicate_segments += 1
			continue
		seen_segments[instance_id] = true
		if existing_segment.curve == null or existing_segment.road_type == null \
				or existing_segment.curve.point_count < 2:
			invalid_segments += 1
			continue
		var existing_footprint: PackedVector2Array = existing_segment.get_cached_footprint_xz()
		if existing_footprint.size() < 3:
			invalid_segments += 1
			continue
		var existing_bounds: Rect2 = _polygon_bounds(existing_footprint)
		if not candidate_bounds.intersects(existing_bounds, true):
			broad_phase_rejected += 1
			continue

		segments_checked += 1
		var overlap_regions: Array = Geometry2D.intersect_polygons(
			candidate_footprint, existing_footprint)
		if overlap_regions.is_empty():
			continue
		var existing_height_polyline: Dictionary = _build_height_polyline(
			existing_segment.curve, height_sample_step)
		if not bool(existing_height_polyline.get("valid", false)):
			invalid_segments += 1
			continue

		for region_index in range(overlap_regions.size()):
			var overlap_polygon: PackedVector2Array = overlap_regions[region_index]
			overlap_regions_tested += 1
			if overlap_polygon.size() < 3:
				ignored_slivers += 1
				continue
			var overlap_area: float = _polygon_area(overlap_polygon)
			var effective_overlap_depth: float = _polygon_effective_thickness(
				overlap_polygon, overlap_area)
			if overlap_area < minimum_area or effective_overlap_depth < minimum_depth:
				ignored_slivers += 1
				continue

			var sample_points: Array[Vector2] = _sample_overlap_region(
				overlap_polygon, overlap_area, max_height_samples)
			if sample_points.is_empty():
				unclassified_regions += 1
				continue
			var elevation: Dictionary = _evaluate_overlap_elevation(
				sample_points,
				candidate_height_polyline,
				existing_height_polyline,
				grade_clearance)
			if not bool(elevation.get("valid", false)):
				unclassified_regions += 1
				continue

			var valid_sample_count: int = int(elevation["sample_count"])
			var same_level_count: int = int(elevation["same_level_sample_count"])
			var grade_separated_count: int = int(elevation["grade_separated_sample_count"])
			var is_mixed_elevation: bool = same_level_count > 0 and grade_separated_count > 0
			var is_grade_separated: bool = same_level_count == 0
			var classification: String = "same_level_footprint_overlap"
			var reason: String = "physical_road_footprints_overlap_at_compatible_elevation"
			if is_grade_separated:
				classification = "grade_separated_footprint_overlap"
				reason = "footprint_overlap_has_grade_separation_at_all_samples"
			elif is_mixed_elevation:
				classification = "mixed_elevation_footprint_overlap"
				reason = "footprint_overlap_contains_same_level_and_grade_separated_regions"

			var representative_xz: Vector2 = sample_points[0]
			var candidate_projection: Dictionary = _project_xz_to_height_polyline(
				representative_xz, candidate_height_polyline)
			var existing_projection: Dictionary = _project_xz_to_height_polyline(
				representative_xz, existing_height_polyline)
			if not bool(candidate_projection.get("valid", false)) \
					or not bool(existing_projection.get("valid", false)):
				unclassified_regions += 1
				continue
			var candidate_height: float = float(candidate_projection["height"])
			var existing_height: float = float(existing_projection["height"])
			var representative_point := Vector3(
				representative_xz.x,
				(candidate_height + existing_height) * 0.5,
				representative_xz.y)

			candidates.append({
				"kind": "physical_footprint_overlap",
				"classification": classification,
				"reason": reason,
				"is_junction_candidate": same_level_count > 0,
				"is_grade_separated": is_grade_separated,
				"is_mixed_elevation": is_mixed_elevation,
				"point": representative_point,
				"overlap_polygon_xz": overlap_polygon.duplicate(),
				"overlap_area_m2": overlap_area,
				"effective_overlap_depth_m": effective_overlap_depth,
				"overlap_centroid_xz": _polygon_centroid(overlap_polygon),
				"candidate_height_m": candidate_height,
				"existing_height_m": existing_height,
				"candidate_distance_m": float(candidate_projection["distance_m"]),
				"existing_distance_m": float(existing_projection["distance_m"]),
				"minimum_vertical_separation_m": float(elevation["minimum_vertical_separation_m"]),
				"maximum_vertical_separation_m": float(elevation["maximum_vertical_separation_m"]),
				"average_vertical_separation_m": float(elevation["average_vertical_separation_m"]),
				"height_sample_count": valid_sample_count,
				"same_level_sample_count": same_level_count,
				"grade_separated_sample_count": grade_separated_count,
				"invalid_height_sample_count": int(elevation["invalid_sample_count"]),
				"existing_segment_uid": existing_segment.uid,
				"existing_segment": existing_segment,
				"overlap_region_index": region_index,
			})

	candidates.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		return float(a["candidate_distance_m"]) < float(b["candidate_distance_m"])
	)
	return {
		"valid": true,
		"candidates": candidates,
		"candidate_count": candidates.size(),
		"segments_checked": segments_checked,
		"broad_phase_rejected": broad_phase_rejected,
		"invalid_segments": invalid_segments,
		"duplicate_segments": duplicate_segments,
		"overlap_regions_tested": overlap_regions_tested,
		"ignored_slivers": ignored_slivers,
		"unclassified_regions": unclassified_regions,
		"minimum_overlap_area_m2": minimum_area,
		"minimum_overlap_depth_m": minimum_depth,
		"grade_separation_clearance_m": grade_clearance,
		"height_sample_step_m": height_sample_step,
		"read_only": true,
	}

## Detects a proposed road endpoint or its physical footprint entering an
## existing junction's attachment region. Each junction remains an independent
## identity in the result; this method never merges or mutates graph nodes.
##
## Options:
## - attachment_vertical_tolerance_m: maximum vertical distance from the
##   generated junction patch surface (default: 3.5 m).
## - endpoint_edge_tolerance_m: horizontal tolerance outside the patch edge for
##   a deliberate endpoint attachment (default: 0.25 m).
## - minimum_overlap_area_m2 / minimum_overlap_depth_m: reject footprint
##   slivers using the same defaults as Step 4B2.
## - height_sample_step_m / max_height_samples_per_region: bounded elevation
##   sampling controls for road-footprint entry.
static func detect_junction_region_entries(
		candidate_curve: Curve3D,
		candidate_road_type: RoadType,
		junction_nodes: Array,
		options: Dictionary = {}) -> Dictionary:
	if candidate_curve == null or candidate_curve.point_count < 2:
		return _invalid_result("candidate_curve_is_invalid")
	if candidate_road_type == null or candidate_road_type.total_width() <= 0.0:
		return _invalid_result("candidate_road_type_is_invalid")
	var candidate_length: float = CurveMath.get_arc_length(candidate_curve)
	if candidate_length <= 0.0001:
		return _invalid_result("candidate_curve_has_no_length")

	var vertical_tolerance: float = maxf(
		0.0, float(options.get("attachment_vertical_tolerance_m", DEFAULT_JUNCTION_ATTACHMENT_VERTICAL_TOLERANCE_M)))
	var endpoint_edge_tolerance: float = maxf(
		0.0, float(options.get("endpoint_edge_tolerance_m", DEFAULT_JUNCTION_ENDPOINT_EDGE_TOLERANCE_M)))
	var minimum_area: float = maxf(
		0.0, float(options.get("minimum_overlap_area_m2", DEFAULT_MIN_JUNCTION_OVERLAP_AREA_M2)))
	var minimum_depth: float = maxf(
		0.0, float(options.get("minimum_overlap_depth_m", DEFAULT_MIN_JUNCTION_OVERLAP_DEPTH_M)))
	var height_sample_step: float = maxf(
		0.1, float(options.get("height_sample_step_m", DEFAULT_FOOTPRINT_HEIGHT_SAMPLE_STEP_M)))
	var maximum_samples: int = clampi(
		int(options.get("max_height_samples_per_region", MAX_HEIGHT_SAMPLES_PER_OVERLAP_REGION)),
		1, 4096)

	var candidate_footprint: PackedVector2Array = RoadSegment.build_footprint_xz(
		candidate_curve, candidate_road_type.total_width(), DEFAULT_FOOTPRINT_SAMPLE_SPACING_M)
	if candidate_footprint.size() < 3:
		return _invalid_result("candidate_footprint_is_invalid")
	var candidate_height_polyline: Dictionary = _build_height_polyline(
		candidate_curve, height_sample_step)
	if not bool(candidate_height_polyline.get("valid", false)):
		return _invalid_result("candidate_height_geometry_is_invalid")

	var candidate_start: Vector3 = candidate_curve.get_point_position(0)
	var candidate_end: Vector3 = candidate_curve.get_point_position(candidate_curve.point_count - 1)
	var candidate_bounds: Rect2 = _polygon_bounds(candidate_footprint)
	var matches: Array[Dictionary] = []
	var seen_nodes: Dictionary = {}
	var invalid_nodes: int = 0
	var non_junction_nodes: int = 0
	var duplicate_nodes: int = 0
	var nodes_checked: int = 0
	var broad_phase_rejected: int = 0
	var overlap_regions_tested: int = 0
	var ignored_slivers: int = 0
	var unclassified_regions: int = 0
	var endpoint_targets: Dictionary = {"start": [], "end": []}

	for node_value in junction_nodes:
		if not (node_value is RoadNode) or not is_instance_valid(node_value):
			invalid_nodes += 1
			continue
		var node: RoadNode = node_value
		var node_instance_id: int = node.get_instance_id()
		if seen_nodes.has(node_instance_id):
			duplicate_nodes += 1
			continue
		seen_nodes[node_instance_id] = true

		var node_classification: Dictionary = JunctionInteractionDetector.classify_node(node)
		if not bool(node_classification.get("valid", false)):
			invalid_nodes += 1
			continue
		if not bool(node_classification.get("is_junction", false)):
			non_junction_nodes += 1
			continue

		var patch_xz: PackedVector2Array = JunctionMesh.get_footprint_xz(node)
		if patch_xz.size() < 3:
			invalid_nodes += 1
			continue
		var patch_bounds: Rect2 = _polygon_bounds(patch_xz)
		if not candidate_bounds.intersects(
				patch_bounds.grow(endpoint_edge_tolerance), true):
			# Still test endpoints independently if they land within the configured
			# edge tolerance; the broad phase is based on the road footprint.
			var start_bounds := Rect2(Vector2(candidate_start.x, candidate_start.z), Vector2.ZERO).grow(endpoint_edge_tolerance)
			var end_bounds := Rect2(Vector2(candidate_end.x, candidate_end.z), Vector2.ZERO).grow(endpoint_edge_tolerance)
			if not patch_bounds.intersects(start_bounds, true) and not patch_bounds.intersects(end_bounds, true):
				broad_phase_rejected += 1
				continue

		nodes_checked += 1
		var node_match: Dictionary = {
			"junction_node": node,
			"junction_node_id": node.id,
			"junction_classification": str(node_classification.get("classification", "unknown")),
			"endpoint_matches": [],
			"overlap_regions": [],
			"candidate_station_min_m": INF,
			"candidate_station_max_m": -INF,
			"match_evidence": [],
			"merge_with_other_junctions": false,
			"junction_identity_preserved": true,
		}

		var endpoints: Array[Dictionary] = [
			{"name": "start", "position": candidate_start, "station_m": 0.0},
			{"name": "end", "position": candidate_end, "station_m": candidate_length},
		]
		for endpoint in endpoints:
			var endpoint_position: Vector3 = endpoint["position"]
			var surface: Dictionary = _sample_junction_surface_height(
				node, _to_xz(endpoint_position), endpoint_edge_tolerance)
			if not bool(surface.get("valid", false)):
				continue
			var vertical_separation: float = absf(
				endpoint_position.y - float(surface["height_m"]))
			if vertical_separation > vertical_tolerance + 0.00001:
				continue
			var endpoint_name: String = str(endpoint["name"])
			var surface_sample_xz: Vector2 = surface["sample_xz"]
			var endpoint_topology: Dictionary = JunctionInteractionDetector.classify_proposed_attachment(
				node, candidate_curve, candidate_road_type, endpoint_name == "start")
			var endpoint_match: Dictionary = {
				"endpoint": endpoint_name,
				"candidate_station_m": float(endpoint["station_m"]),
				"endpoint_position": endpoint_position,
				"patch_surface_position": Vector3(
					surface_sample_xz.x, float(surface["height_m"]), surface_sample_xz.y),
				"horizontal_edge_distance_m": float(surface["edge_distance_m"]),
				"vertical_separation_m": vertical_separation,
				"topology_classification": str(endpoint_topology.get("classification", "indeterminate")),
				"topology_reason": str(endpoint_topology.get("reason", "classification_unavailable")),
			}
			node_match["endpoint_matches"].append(endpoint_match)
			endpoint_targets[endpoint_name].append(node.id)
			node_match["candidate_station_min_m"] = minf(
				float(node_match["candidate_station_min_m"]), float(endpoint["station_m"]))
			node_match["candidate_station_max_m"] = maxf(
				float(node_match["candidate_station_max_m"]), float(endpoint["station_m"]))
			if not node_match["match_evidence"].has("endpoint_inside_attachment_volume"):
				node_match["match_evidence"].append("endpoint_inside_attachment_volume")

		var overlap_polygons: Array = Geometry2D.intersect_polygons(candidate_footprint, patch_xz)
		for region_index in range(overlap_polygons.size()):
			var overlap_polygon: PackedVector2Array = overlap_polygons[region_index]
			overlap_regions_tested += 1
			if overlap_polygon.size() < 3:
				ignored_slivers += 1
				continue
			var overlap_area: float = _polygon_area(overlap_polygon)
			var effective_depth: float = _polygon_effective_thickness(overlap_polygon, overlap_area)
			if overlap_area < minimum_area or effective_depth < minimum_depth:
				ignored_slivers += 1
				continue

			var sample_points: Array[Vector2] = _sample_overlap_region(
				overlap_polygon, overlap_area, maximum_samples)
			if sample_points.is_empty():
				unclassified_regions += 1
				continue
			var attached_sample_count: int = 0
			var outside_volume_sample_count: int = 0
			var invalid_height_sample_count: int = 0
			var minimum_vertical_separation: float = INF
			var maximum_vertical_separation: float = 0.0
			var attached_stations: Array[float] = []
			for sample_xz in sample_points:
				var candidate_projection: Dictionary = _project_xz_to_height_polyline(
					sample_xz, candidate_height_polyline)
				var patch_surface: Dictionary = _sample_junction_surface_height(node, sample_xz, 0.0)
				if not bool(candidate_projection.get("valid", false)) \
						or not bool(patch_surface.get("valid", false)):
					invalid_height_sample_count += 1
					continue
				var separation: float = absf(
					float(candidate_projection["height"]) - float(patch_surface["height_m"]))
				minimum_vertical_separation = minf(minimum_vertical_separation, separation)
				maximum_vertical_separation = maxf(maximum_vertical_separation, separation)
				if separation <= vertical_tolerance + 0.00001:
					attached_sample_count += 1
					attached_stations.append(float(candidate_projection["distance_m"]))
				else:
					outside_volume_sample_count += 1
			if attached_sample_count == 0:
				continue
			attached_stations.sort()
			var station_min: float = attached_stations[0]
			var station_max: float = attached_stations[attached_stations.size() - 1]
			var is_partial: bool = outside_volume_sample_count > 0
			var region_record: Dictionary = {
				"classification": "partial_attachment_volume_entry" if is_partial \
					else "junction_attachment_volume_entry",
				"overlap_polygon_xz": overlap_polygon.duplicate(),
				"overlap_region_index": region_index,
				"overlap_area_m2": overlap_area,
				"effective_overlap_depth_m": effective_depth,
				"overlap_centroid_xz": _polygon_centroid(overlap_polygon),
				"candidate_station_min_m": station_min,
				"candidate_station_max_m": station_max,
				"attachment_sample_count": attached_sample_count,
				"outside_attachment_volume_sample_count": outside_volume_sample_count,
				"invalid_height_sample_count": invalid_height_sample_count,
				"minimum_vertical_separation_m": minimum_vertical_separation,
				"maximum_vertical_separation_m": maximum_vertical_separation,
				"is_partial_elevation": is_partial,
			}
			node_match["overlap_regions"].append(region_record)
			node_match["candidate_station_min_m"] = minf(
				float(node_match["candidate_station_min_m"]), station_min)
			node_match["candidate_station_max_m"] = maxf(
				float(node_match["candidate_station_max_m"]), station_max)
			if not node_match["match_evidence"].has("road_footprint_enters_attachment_region"):
				node_match["match_evidence"].append("road_footprint_enters_attachment_region")

		if not node_match["endpoint_matches"].is_empty() or not node_match["overlap_regions"].is_empty():
			node_match["is_junction_entry_candidate"] = true
			node_match["is_ambiguous_endpoint_target"] = false
			matches.append(node_match)

	for endpoint_name in ["start", "end"]:
		var unique_ids: Array[int] = _unique_sorted_ints(endpoint_targets[endpoint_name])
		endpoint_targets[endpoint_name] = unique_ids
		if unique_ids.size() > 1:
			for match_record in matches:
				for endpoint_match in match_record["endpoint_matches"]:
					if str(endpoint_match["endpoint"]) == endpoint_name:
						match_record["is_ambiguous_endpoint_target"] = true
						break

	matches.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		return float(a["candidate_station_min_m"]) < float(b["candidate_station_min_m"])
	)
	var all_junction_ids: Array[int] = []
	for match_record in matches:
		if not all_junction_ids.has(int(match_record["junction_node_id"])):
			all_junction_ids.append(int(match_record["junction_node_id"]))
	all_junction_ids.sort()
	var start_targets: Array[int] = endpoint_targets["start"]
	var end_targets: Array[int] = endpoint_targets["end"]
	var connects_distinct_junctions: bool = start_targets.size() == 1 and end_targets.size() == 1 \
		and start_targets[0] != end_targets[0]

	return {
		"valid": true,
		"matches": matches,
		"match_count": matches.size(),
		"junction_node_ids": all_junction_ids,
		"start_endpoint_junction_ids": start_targets,
		"end_endpoint_junction_ids": end_targets,
		"ambiguous_start_endpoint": start_targets.size() > 1,
		"ambiguous_end_endpoint": end_targets.size() > 1,
		"connects_distinct_junctions": connects_distinct_junctions,
		"multiple_junction_region_matches": matches.size() > 1,
		"requires_membership_disambiguation": matches.size() > 1 \
				or start_targets.size() > 1 or end_targets.size() > 1,
		"merge_junctions": false,
		"junction_identities_preserved": true,
		"nodes_checked": nodes_checked,
		"broad_phase_rejected": broad_phase_rejected,
		"invalid_nodes": invalid_nodes,
		"non_junction_nodes": non_junction_nodes,
		"duplicate_nodes": duplicate_nodes,
		"overlap_regions_tested": overlap_regions_tested,
		"ignored_slivers": ignored_slivers,
		"unclassified_regions": unclassified_regions,
		"attachment_vertical_tolerance_m": vertical_tolerance,
		"endpoint_edge_tolerance_m": endpoint_edge_tolerance,
		"read_only": true,
	}


## Pairwise diagnostics for existing junctions. Patch overlap and centre
## proximity are reported but never merge or alias junction identities.
## A direct road segment between the nodes is reported separately so a short
## connector can be protected later by the minimum-usable-section rule.
static func analyze_junction_separation(
		junction_nodes: Array,
		options: Dictionary = {}) -> Dictionary:
	var maximum_pair_distance: float = maxf(
		0.0, float(options.get("maximum_pair_distance_m", DEFAULT_JUNCTION_PAIR_DIAGNOSTIC_RADIUS_M)))
	var nodes: Array[RoadNode] = []
	var seen_nodes: Dictionary = {}
	var invalid_nodes: int = 0
	var non_junction_nodes: int = 0
	var duplicate_nodes: int = 0
	for node_value in junction_nodes:
		if not (node_value is RoadNode) or not is_instance_valid(node_value):
			invalid_nodes += 1
			continue
		var node: RoadNode = node_value
		var instance_id: int = node.get_instance_id()
		if seen_nodes.has(instance_id):
			duplicate_nodes += 1
			continue
		seen_nodes[instance_id] = true
		var classification: Dictionary = JunctionInteractionDetector.classify_node(node)
		if not bool(classification.get("valid", false)):
			invalid_nodes += 1
			continue
		if not bool(classification.get("is_junction", false)):
			non_junction_nodes += 1
			continue
		nodes.append(node)

	var pairs: Array[Dictionary] = []
	var pairs_checked: int = 0
	var nearby_pairs: int = 0
	var overlapping_patch_pairs: int = 0
	var directly_connected_pairs: int = 0
	for first_index in range(nodes.size()):
		var first: RoadNode = nodes[first_index]
		var first_polygon: PackedVector2Array = JunctionMesh.get_footprint_xz(first)
		var first_bounds: Rect2 = _polygon_bounds(first_polygon) if first_polygon.size() >= 3 else Rect2(
			Vector2(first.position.x, first.position.z), Vector2.ZERO)
		for second_index in range(first_index + 1, nodes.size()):
			var second: RoadNode = nodes[second_index]
			var center_distance: float = Vector2(
				first.position.x - second.position.x,
				first.position.z - second.position.z).length()
			var second_polygon: PackedVector2Array = JunctionMesh.get_footprint_xz(second)
			var second_bounds: Rect2 = _polygon_bounds(second_polygon) if second_polygon.size() >= 3 else Rect2(
				Vector2(second.position.x, second.position.z), Vector2.ZERO)
			var direct_segments: Array[Dictionary] = _get_direct_junction_connector_segments(first, second)
			var within_pair_radius: bool = center_distance <= maximum_pair_distance
			var bounds_near: bool = first_bounds.grow(maximum_pair_distance).intersects(second_bounds, true)
			if not within_pair_radius and not bounds_near and direct_segments.is_empty():
				continue
			pairs_checked += 1
			var overlap_area: float = 0.0
			if first_polygon.size() >= 3 and second_polygon.size() >= 3 \
					and first_bounds.intersects(second_bounds, true):
				var overlap_polygons: Array = Geometry2D.intersect_polygons(first_polygon, second_polygon)
				for overlap_value in overlap_polygons:
					var overlap_polygon: PackedVector2Array = overlap_value
					if overlap_polygon.size() >= 3:
						overlap_area += _polygon_area(overlap_polygon)
			var patches_overlap: bool = overlap_area > 0.01
			if center_distance <= maximum_pair_distance:
				nearby_pairs += 1
			if patches_overlap:
				overlapping_patch_pairs += 1
			if not direct_segments.is_empty():
				directly_connected_pairs += 1
			pairs.append({
				"junction_a": first,
				"junction_a_id": first.id,
				"junction_b": second,
				"junction_b_id": second.id,
				"center_distance_m": center_distance,
				"patches_overlap_xz": patches_overlap,
				"patch_overlap_area_m2": overlap_area,
				"direct_connector_segments": direct_segments,
				"has_direct_connector_segment": not direct_segments.is_empty(),
				"relationship": "separate_junctions_connected_by_road_segment" if not direct_segments.is_empty() \
					else "distinct_junctions_no_direct_connector_detected",
				"merge_permitted": false,
				"junction_identities_preserved": true,
				"reason": "proximity_or_patch_overlap_never_merges_junction_identity",
			})
	return {
		"valid": true,
		"pairs": pairs,
		"pair_count": pairs.size(),
		"pairs_checked": pairs_checked,
		"nearby_pairs": nearby_pairs,
		"overlapping_patch_pairs": overlapping_patch_pairs,
		"directly_connected_pairs": directly_connected_pairs,
		"invalid_nodes": invalid_nodes,
		"non_junction_nodes": non_junction_nodes,
		"duplicate_nodes": duplicate_nodes,
		"maximum_pair_distance_m": maximum_pair_distance,
		"merge_junctions": false,
		"read_only": true,
	}


static func _get_direct_junction_connector_segments(
		first: RoadNode, second: RoadNode) -> Array[Dictionary]:
	var result: Array[Dictionary] = []
	var seen_segment_ids: Dictionary = {}
	for connection_value in first.segment_ends:
		if not (connection_value is Dictionary):
			continue
		var connection: Dictionary = connection_value
		var segment_value: Variant = connection.get("segment")
		if not (segment_value is RoadSegment) or not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		if segment.start_node != first and segment.end_node != first:
			continue
		if segment.start_node != second and segment.end_node != second:
			continue
		var instance_id: int = segment.get_instance_id()
		if seen_segment_ids.has(instance_id):
			continue
		seen_segment_ids[instance_id] = true
		result.append({"segment": segment, "segment_uid": segment.uid, "length_m": CurveMath.get_arc_length(segment.curve) if segment.curve != null else 0.0})
	return result


static func _sample_junction_surface_height(
		node: RoadNode, point_xz: Vector2, edge_tolerance_m: float) -> Dictionary:
	if node == null:
		return {"valid": false, "reason": "junction_node_is_null"}
	var hull: Array[Vector3] = JunctionMesh.get_footprint(node)
	if hull.size() < 3:
		return {"valid": false, "reason": "junction_patch_footprint_is_invalid"}
	var polygon: PackedVector2Array = JunctionMesh.get_footprint_xz(node)
	if polygon.size() != hull.size() or polygon.size() < 3:
		return {"valid": false, "reason": "junction_patch_polygon_is_invalid"}

	var sample_xz: Vector2 = point_xz
	var edge_distance: float = 0.0
	if not Geometry2D.is_point_in_polygon(sample_xz, polygon):
		var closest: Dictionary = _closest_point_on_polygon(sample_xz, polygon)
		if not bool(closest.get("valid", false)):
			return {"valid": false, "reason": "junction_patch_edge_projection_failed"}
		edge_distance = float(closest["distance_m"])
		if edge_distance > maxf(0.0, edge_tolerance_m):
			return {"valid": false, "reason": "point_outside_junction_patch"}
		sample_xz = closest["point"]

	var center := Vector3.ZERO
	for hull_point: Vector3 in hull:
		center += hull_point
	center /= float(hull.size())
	center.y = hull[0].y + JunctionMesh.JUNCTION_LIFT
	for point_index in range(hull.size()):
		var a: Vector3 = center
		var b: Vector3 = hull[point_index] + Vector3.UP * JunctionMesh.JUNCTION_LIFT
		var c: Vector3 = hull[(point_index + 1) % hull.size()] + Vector3.UP * JunctionMesh.JUNCTION_LIFT
		var weights: Dictionary = _triangle_barycentric_weights(sample_xz, _to_xz(a), _to_xz(b), _to_xz(c))
		if not bool(weights.get("valid", false)):
			continue
		var height: float = float(weights["a"]) * a.y \
				+ float(weights["b"]) * b.y + float(weights["c"]) * c.y
		return {
			"valid": true,
			"height_m": height,
			"sample_xz": sample_xz,
			"edge_distance_m": edge_distance,
		}
	return {"valid": false, "reason": "point_not_inside_junction_mesh_triangles"}


static func _triangle_barycentric_weights(
		point: Vector2, a: Vector2, b: Vector2, c: Vector2) -> Dictionary:
	var ab: Vector2 = b - a
	var ac: Vector2 = c - a
	var ap: Vector2 = point - a
	var denominator: float = _cross2(ab, ac)
	if absf(denominator) <= 0.0000001:
		return {"valid": false}
	var weight_b: float = _cross2(ap, ac) / denominator
	var weight_c: float = _cross2(ab, ap) / denominator
	var weight_a: float = 1.0 - weight_b - weight_c
	const WEIGHT_TOLERANCE: float = 0.0001
	if weight_a < -WEIGHT_TOLERANCE or weight_b < -WEIGHT_TOLERANCE or weight_c < -WEIGHT_TOLERANCE:
		return {"valid": false}
	return {"valid": true, "a": weight_a, "b": weight_b, "c": weight_c}


static func _closest_point_on_polygon(point: Vector2, polygon: PackedVector2Array) -> Dictionary:
	if polygon.size() < 2:
		return {"valid": false}
	var best_point: Vector2 = Vector2.ZERO
	var best_distance: float = INF
	for point_index in range(polygon.size()):
		var closest: Vector2 = Geometry2D.get_closest_point_to_segment(
			point, polygon[point_index], polygon[(point_index + 1) % polygon.size()])
		var distance: float = point.distance_to(closest)
		if distance < best_distance:
			best_distance = distance
			best_point = closest
	return {"valid": is_finite(best_distance), "point": best_point, "distance_m": best_distance}


static func _unique_sorted_ints(values: Array) -> Array[int]:
	var seen: Dictionary = {}
	var result: Array[int] = []
	for value in values:
		var integer_value: int = int(value)
		if seen.has(integer_value):
			continue
		seen[integer_value] = true
		result.append(integer_value)
	result.sort()
	return result


static func _build_height_polyline(curve: Curve3D, sample_step_m: float) -> Dictionary:
	if curve == null or curve.point_count < 2:
		return {"valid": false, "reason": "curve_is_invalid"}
	var baked_length: float = curve.get_baked_length()
	if baked_length <= 0.0001:
		return {"valid": false, "reason": "curve_has_no_baked_length"}
	var step: float = maxf(0.1, sample_step_m)
	var steps: int = maxi(1, int(ceil(baked_length / step)))
	var points := PackedVector3Array()
	var distances := PackedFloat32Array()
	for sample_index in range(steps + 1):
		var distance: float = baked_length * float(sample_index) / float(steps)
		points.append(curve.sample_baked(distance))
		distances.append(distance)
	return {"valid": points.size() >= 2, "points": points, "distances": distances}


static func _project_xz_to_height_polyline(point: Vector2, polyline: Dictionary) -> Dictionary:
	if not bool(polyline.get("valid", false)):
		return {"valid": false}
	var points: PackedVector3Array = polyline["points"]
	var distances: PackedFloat32Array = polyline["distances"]
	if points.size() < 2 or distances.size() != points.size():
		return {"valid": false}
	var best_distance_squared: float = INF
	var best_height: float = 0.0
	var best_station: float = 0.0
	var found: bool = false
	for point_index in range(points.size() - 1):
		var start: Vector3 = points[point_index]
		var finish: Vector3 = points[point_index + 1]
		var start_xz := Vector2(start.x, start.z)
		var finish_xz := Vector2(finish.x, finish.z)
		var direction: Vector2 = finish_xz - start_xz
		var length_squared: float = direction.length_squared()
		if length_squared <= 0.00000001:
			continue
		var parameter: float = clampf((point - start_xz).dot(direction) / length_squared, 0.0, 1.0)
		var projected: Vector2 = start_xz + direction * parameter
		var distance_squared: float = point.distance_squared_to(projected)
		if distance_squared >= best_distance_squared:
			continue
		best_distance_squared = distance_squared
		best_height = lerpf(start.y, finish.y, parameter)
		best_station = lerpf(float(distances[point_index]), float(distances[point_index + 1]), parameter)
		found = true
	if not found:
		return {"valid": false}
	return {
		"valid": true,
		"height": best_height,
		"distance_m": best_station,
		"horizontal_distance_m": sqrt(best_distance_squared),
	}


static func _evaluate_overlap_elevation(
		sample_points: Array[Vector2],
		candidate_polyline: Dictionary,
		existing_polyline: Dictionary,
		grade_clearance_m: float) -> Dictionary:
	var minimum_separation: float = INF
	var maximum_separation: float = 0.0
	var total_separation: float = 0.0
	var valid_count: int = 0
	var same_level_count: int = 0
	var grade_separated_count: int = 0
	var invalid_count: int = 0
	for sample_point in sample_points:
		var candidate_projection: Dictionary = _project_xz_to_height_polyline(
			sample_point, candidate_polyline)
		var existing_projection: Dictionary = _project_xz_to_height_polyline(
			sample_point, existing_polyline)
		if not bool(candidate_projection.get("valid", false)) \
				or not bool(existing_projection.get("valid", false)):
			invalid_count += 1
			continue
		var separation: float = absf(
			float(candidate_projection["height"]) - float(existing_projection["height"]))
		minimum_separation = minf(minimum_separation, separation)
		maximum_separation = maxf(maximum_separation, separation)
		total_separation += separation
		valid_count += 1
		if separation < grade_clearance_m:
			same_level_count += 1
		else:
			grade_separated_count += 1
	if valid_count <= 0:
		return {"valid": false, "invalid_sample_count": invalid_count}
	return {
		"valid": true,
		"sample_count": valid_count,
		"same_level_sample_count": same_level_count,
		"grade_separated_sample_count": grade_separated_count,
		"invalid_sample_count": invalid_count,
		"minimum_vertical_separation_m": minimum_separation,
		"maximum_vertical_separation_m": maximum_separation,
		"average_vertical_separation_m": total_separation / float(valid_count),
	}


static func _sample_overlap_region(
		polygon: PackedVector2Array,
		area_m2: float,
		maximum_samples: int) -> Array[Vector2]:
	var samples: Array[Vector2] = []
	if polygon.size() < 3:
		return samples
	var polygon_center: Vector2 = _polygon_centroid(polygon)
	if Geometry2D.is_point_in_polygon(polygon_center, polygon):
		_append_unique_sample(samples, polygon_center, maximum_samples)

	var triangles: PackedInt32Array = Geometry2D.triangulate_polygon(polygon)
	if triangles.size() >= 3:
		var triangle_count: int = int(triangles.size() / 3)
		var stride: int = maxi(1, int(ceil(float(triangle_count) / float(maximum_samples))))
		for triangle_index in range(0, triangle_count, stride):
			var base: int = triangle_index * 3
			var index_a: int = int(triangles[base])
			var index_b: int = int(triangles[base + 1])
			var index_c: int = int(triangles[base + 2])
			if index_a < 0 or index_a >= polygon.size() \
					or index_b < 0 or index_b >= polygon.size() \
					or index_c < 0 or index_c >= polygon.size():
				continue
			var triangle_center: Vector2 = (
				polygon[index_a] + polygon[index_b] + polygon[index_c]) / 3.0
			_append_unique_sample(samples, triangle_center, maximum_samples)

	if samples.is_empty():
		var bounds: Rect2 = _polygon_bounds(polygon)
		var sample_spacing: float = maxf(0.5, sqrt(area_m2 / float(maximum_samples)))
		var x: float = bounds.position.x + sample_spacing * 0.5
		while x < bounds.end.x and samples.size() < maximum_samples:
			var z: float = bounds.position.y + sample_spacing * 0.5
			while z < bounds.end.y and samples.size() < maximum_samples:
				var candidate_point := Vector2(x, z)
				if Geometry2D.is_point_in_polygon(candidate_point, polygon):
					_append_unique_sample(samples, candidate_point, maximum_samples)
				z += sample_spacing
			x += sample_spacing
	return samples


static func _append_unique_sample(
		samples: Array[Vector2],
		point: Vector2,
		maximum_samples: int) -> void:
	if samples.size() >= maximum_samples:
		return
	for existing_point in samples:
		if existing_point.distance_squared_to(point) <= 0.0004:
			return
	samples.append(point)


static func _polygon_bounds(polygon: PackedVector2Array) -> Rect2:
	if polygon.is_empty():
		return Rect2()
	var min_x: float = polygon[0].x
	var max_x: float = polygon[0].x
	var min_y: float = polygon[0].y
	var max_y: float = polygon[0].y
	for point in polygon:
		min_x = minf(min_x, point.x)
		max_x = maxf(max_x, point.x)
		min_y = minf(min_y, point.y)
		max_y = maxf(max_y, point.y)
	return Rect2(Vector2(min_x, min_y), Vector2(max_x - min_x, max_y - min_y))


static func _polygon_area(polygon: PackedVector2Array) -> float:
	if polygon.size() < 3:
		return 0.0
	# Translate to the first vertex to avoid large-coordinate cancellation.
	var origin: Vector2 = polygon[0]
	var twice_area: float = 0.0
	for point_index in range(polygon.size()):
		var next_index: int = (point_index + 1) % polygon.size()
		var current_relative: Vector2 = polygon[point_index] - origin
		var next_relative: Vector2 = polygon[next_index] - origin
		twice_area += _cross2(current_relative, next_relative)
	return absf(twice_area) * 0.5


static func _polygon_effective_thickness(polygon: PackedVector2Array, area_m2: float) -> float:
	if polygon.size() < 3 or area_m2 <= 0.0:
		return 0.0
	var perimeter: float = 0.0
	for point_index in range(polygon.size()):
		var next_index: int = (point_index + 1) % polygon.size()
		perimeter += polygon[point_index].distance_to(polygon[next_index])
	if perimeter <= 0.000001:
		return 0.0
	# This is an effective-thickness heuristic, not a minimum-width measurement.
	# It rejects extremely long, shallow polygon slivers that can have a sizeable
	# area despite only a millimetre-scale penetration between road footprints.
	return (2.0 * area_m2) / perimeter


static func _polygon_centroid(polygon: PackedVector2Array) -> Vector2:
	if polygon.size() < 3:
		return _polygon_bounds(polygon).get_center()
	# Use coordinates relative to the first vertex for numerical stability when
	# the interchange is built far from the world origin.
	var origin: Vector2 = polygon[0]
	var cross_sum: float = 0.0
	var weighted_center := Vector2.ZERO
	for point_index in range(polygon.size()):
		var current: Vector2 = polygon[point_index] - origin
		var next: Vector2 = polygon[(point_index + 1) % polygon.size()] - origin
		var cross_value: float = _cross2(current, next)
		cross_sum += cross_value
		weighted_center += (current + next) * cross_value
	if absf(cross_sum) <= 0.0000001:
		return _polygon_bounds(polygon).get_center()
	return origin + weighted_center / (3.0 * cross_sum)


static func _find_curve_polyline_crossings(
		candidate_curve: Curve3D,
		existing_curve: Curve3D,
		candidate_length: float,
		existing_length: float,
		candidate_samples: Array[Dictionary],
		existing_samples: Array[Dictionary],
		grade_clearance: float,
		existing_segment: RoadSegment) -> Array[Dictionary]:
	var result: Array[Dictionary] = []
	for candidate_index in range(candidate_samples.size() - 1):
		var candidate_start: Dictionary = candidate_samples[candidate_index]
		var candidate_end: Dictionary = candidate_samples[candidate_index + 1]
		var a0: Vector2 = _to_xz(candidate_start["position"])
		var a1: Vector2 = _to_xz(candidate_end["position"])
		var a_bounds: Rect2 = _segment_bounds(a0, a1).grow(BROAD_PHASE_PADDING_M)

		for existing_index in range(existing_samples.size() - 1):
			var existing_start: Dictionary = existing_samples[existing_index]
			var existing_end: Dictionary = existing_samples[existing_index + 1]
			var b0: Vector2 = _to_xz(existing_start["position"])
			var b1: Vector2 = _to_xz(existing_end["position"])
			if not a_bounds.intersects(
					_segment_bounds(b0, b1).grow(BROAD_PHASE_PADDING_M), true):
				continue

			var parameters: Dictionary = _line_intersection_parameters(a0, a1, b0, b1)
			if parameters.is_empty():
				continue

			var candidate_distance: float = lerpf(
				float(candidate_start["distance"]),
				float(candidate_end["distance"]),
				float(parameters["t_a"]))
			var existing_distance: float = lerpf(
				float(existing_start["distance"]),
				float(existing_end["distance"]),
				float(parameters["t_b"]))
			var refined: Dictionary = _refine_intersection(
				candidate_curve,
				existing_curve,
				candidate_length,
				existing_length,
				candidate_distance,
				existing_distance)
			if not bool(refined.get("valid", false)):
				continue

			var candidate_point: Vector3 = refined["point_a"]
			var existing_point: Vector3 = refined["point_b"]
			var vertical_separation: float = absf(candidate_point.y - existing_point.y)
			var is_grade_separated: bool = vertical_separation >= grade_clearance
			var candidate_mapping: Dictionary = CurveMath.distance_to_parameter(
				candidate_curve, float(refined["distance_a_m"]))
			var existing_mapping: Dictionary = CurveMath.distance_to_parameter(
				existing_curve, float(refined["distance_b_m"]))
			var classification: String = "grade_separated_crossing" if is_grade_separated \
				else "same_level_crossing"
			var reason: String = "vertical_clearance_meets_grade_separation" if is_grade_separated \
				else "same_level_centerline_intersection"
			var representative_point := Vector3(
				(candidate_point.x + existing_point.x) * 0.5,
				(candidate_point.y + existing_point.y) * 0.5,
				(candidate_point.z + existing_point.z) * 0.5)

			result.append({
				"kind": "centerline_intersection",
				"classification": classification,
				"reason": reason,
				"is_junction_candidate": not is_grade_separated,
				"is_grade_separated": is_grade_separated,
				"point": representative_point,
				"candidate_point": candidate_point,
				"existing_point": existing_point,
				"candidate_distance_m": float(refined["distance_a_m"]),
				"existing_distance_m": float(refined["distance_b_m"]),
				"candidate_span_index": int(candidate_mapping.get("segment_index", -1)),
				"candidate_t": float(candidate_mapping.get("t", 0.0)),
				"existing_span_index": int(existing_mapping.get("segment_index", -1)),
				"existing_t": float(existing_mapping.get("t", 0.0)),
				"horizontal_residual_m": float(refined["horizontal_residual_m"]),
				"vertical_separation_m": vertical_separation,
				"existing_segment_uid": existing_segment.uid,
				"existing_segment": existing_segment,
			})
	return result


static func _refine_intersection(
		curve_a: Curve3D,
		curve_b: Curve3D,
		length_a: float,
		length_b: float,
		initial_distance_a: float,
		initial_distance_b: float) -> Dictionary:
	var distance_a: float = clampf(initial_distance_a, 0.0, length_a)
	var distance_b: float = clampf(initial_distance_b, 0.0, length_b)
	for _iteration in range(NEWTON_MAX_ITERATIONS):
		var sample_a: Dictionary = CurveMath.sample_at_distance(curve_a, distance_a)
		var sample_b: Dictionary = CurveMath.sample_at_distance(curve_b, distance_b)
		if not bool(sample_a.get("valid", false)) or not bool(sample_b.get("valid", false)):
			return {"valid": false, "reason": "curve_sample_failed"}
		var point_a: Vector3 = sample_a["position"]
		var point_b: Vector3 = sample_b["position"]
		var difference: Vector2 = _to_xz(point_a) - _to_xz(point_b)
		if difference.length() <= 0.0005:
			break

		var tangent_a_value: Vector3 = sample_a["tangent"]
		var tangent_b_value: Vector3 = sample_b["tangent"]
		var tangent_a := Vector2(tangent_a_value.x, tangent_a_value.z)
		var tangent_b := Vector2(tangent_b_value.x, tangent_b_value.z)
		if tangent_a.length_squared() <= 0.00000001 or tangent_b.length_squared() <= 0.00000001:
			break
		var determinant: float = _cross2(tangent_a, tangent_b)
		if absf(determinant) <= PARALLEL_EPSILON:
			break

		var delta_a: float = -_cross2(difference, tangent_b) / determinant
		var delta_b: float = -_cross2(difference, tangent_a) / determinant
		delta_a = clampf(delta_a, -NEWTON_MAX_DISTANCE_STEP_M, NEWTON_MAX_DISTANCE_STEP_M)
		delta_b = clampf(delta_b, -NEWTON_MAX_DISTANCE_STEP_M, NEWTON_MAX_DISTANCE_STEP_M)
		var next_a: float = clampf(distance_a + delta_a, 0.0, length_a)
		var next_b: float = clampf(distance_b + delta_b, 0.0, length_b)
		if absf(next_a - distance_a) + absf(next_b - distance_b) <= 0.000001:
			break
		distance_a = next_a
		distance_b = next_b

	var final_a: Dictionary = CurveMath.sample_at_distance(curve_a, distance_a)
	var final_b: Dictionary = CurveMath.sample_at_distance(curve_b, distance_b)
	if not bool(final_a.get("valid", false)) or not bool(final_b.get("valid", false)):
		return {"valid": false, "reason": "final_curve_sample_failed"}
	var final_point_a: Vector3 = final_a["position"]
	var final_point_b: Vector3 = final_b["position"]
	var residual: float = Vector2(
		final_point_a.x - final_point_b.x,
		final_point_a.z - final_point_b.z).length()
	if residual > INTERSECTION_RESIDUAL_TOLERANCE_M:
		return {"valid": false, "reason": "intersection_refinement_residual_too_large"}
	return {
		"valid": true,
		"point_a": final_point_a,
		"point_b": final_point_b,
		"distance_a_m": distance_a,
		"distance_b_m": distance_b,
		"horizontal_residual_m": residual,
	}


static func _sample_curve(curve: Curve3D, curve_length: float, sample_step: float) -> Array[Dictionary]:
	var samples: Array[Dictionary] = []
	# Baked points are used only to locate candidate chord pairs. Every accepted
	# crossing is refined afterwards against CurveMath's original cubic geometry.
	# Using Curve3D's baked arc map here avoids repeatedly inverting the exact
	# arc-length integral for thousands of coarse search samples.
	var baked_length: float = curve.get_baked_length()
	if baked_length <= 0.0001:
		return samples
	var requested_steps: int = maxi(1, int(ceil(curve_length / sample_step)))
	var steps: int = mini(requested_steps, MAX_SAMPLES_PER_CURVE)
	for sample_index in range(steps + 1):
		var ratio: float = float(sample_index) / float(steps)
		var baked_distance: float = baked_length * ratio
		var approximate_exact_distance: float = curve_length * ratio
		var position: Vector3 = curve.sample_baked(baked_distance)
		samples.append({
			"distance": approximate_exact_distance,
			"position": position,
		})
	return samples


static func _curve_control_bounds_xz(curve: Curve3D) -> Rect2:
	if curve == null or curve.point_count < 2:
		return Rect2()
	var first_point: Vector3 = curve.get_point_position(0)
	var min_x: float = first_point.x
	var max_x: float = first_point.x
	var min_z: float = first_point.z
	var max_z: float = first_point.z
	for span_index in range(curve.point_count - 1):
		var p0: Vector3 = curve.get_point_position(span_index)
		var p1: Vector3 = p0 + curve.get_point_out(span_index)
		var p3: Vector3 = curve.get_point_position(span_index + 1)
		var p2: Vector3 = p3 + curve.get_point_in(span_index + 1)
		var control_points: Array[Vector3] = [p0, p1, p2, p3]
		for control_point: Vector3 in control_points:
			min_x = minf(min_x, control_point.x)
			max_x = maxf(max_x, control_point.x)
			min_z = minf(min_z, control_point.z)
			max_z = maxf(max_z, control_point.z)
	return Rect2(Vector2(min_x, min_z), Vector2(max_x - min_x, max_z - min_z))


static func _line_intersection_parameters(
		a0: Vector2, a1: Vector2, b0: Vector2, b1: Vector2) -> Dictionary:
	var direction_a: Vector2 = a1 - a0
	var direction_b: Vector2 = b1 - b0
	var determinant: float = _cross2(direction_a, direction_b)
	if absf(determinant) <= PARALLEL_EPSILON:
		return {}
	var offset: Vector2 = b0 - a0
	var parameter_a: float = _cross2(offset, direction_b) / determinant
	var parameter_b: float = _cross2(offset, direction_a) / determinant
	if parameter_a < -0.000001 or parameter_a > 1.000001 \
			or parameter_b < -0.000001 or parameter_b > 1.000001:
		return {}
	return {
		"t_a": clampf(parameter_a, 0.0, 1.0),
		"t_b": clampf(parameter_b, 0.0, 1.0),
	}


static func _segment_bounds(start: Vector2, finish: Vector2) -> Rect2:
	var minimum := Vector2(minf(start.x, finish.x), minf(start.y, finish.y))
	var maximum := Vector2(maxf(start.x, finish.x), maxf(start.y, finish.y))
	return Rect2(minimum, maximum - minimum)


static func _contains_duplicate_candidate(
		existing_candidates: Array[Dictionary], candidate: Dictionary) -> bool:
	for existing in existing_candidates:
		var existing_segment_value: Variant = existing.get("existing_segment")
		var candidate_segment_value: Variant = candidate.get("existing_segment")
		if existing_segment_value != candidate_segment_value:
			continue
		if float(existing["candidate_distance_m"]) > float(candidate["candidate_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		if float(candidate["candidate_distance_m"]) > float(existing["candidate_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		if float(existing["existing_distance_m"]) > float(candidate["existing_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		if float(candidate["existing_distance_m"]) > float(existing["existing_distance_m"]) + DEDUPLICATION_TOLERANCE_M:
			continue
		return true
	return false


static func _to_xz(point: Vector3) -> Vector2:
	return Vector2(point.x, point.z)


static func _cross2(a: Vector2, b: Vector2) -> float:
	return a.x * b.y - a.y * b.x


static func _invalid_result(reason: String) -> Dictionary:
	return {
		"valid": false,
		"reason": reason,
		"candidates": [],
		"candidate_count": 0,
		"read_only": true,
	}
