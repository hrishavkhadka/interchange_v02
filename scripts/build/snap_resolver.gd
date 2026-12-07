class_name SnapResolver
extends RefCounted

const NODE_SNAP_RADIUS: float = 3.50
const WAYPOINT_SNAP_RADIUS: float = 0.80
const ANGLE_TOLERANCE_DEG: float = 9.0
const GUIDE_SNAP_RADIUS: float = 1.25
const JUNCTION_SNAP_HEIGHT_TOLERANCE: float = 1.5
const JUNCTION_ATTACHMENT_HEIGHT_TOLERANCE: float = 3.5
const NODE_CENTER_CORE_RADIUS: float = 2.25
const LANE_ENDPOINT_NODE_SNAP_DISTANCE: float = 1.25
const JUNCTION_LANE_ENDPOINT_PATCH_TOLERANCE: float = 2.5
# Road-segment split snapping alone avoids the exact node endpoint. Lane snaps have no such exclusion.
const SEGMENT_ENDPOINT_EXCLUSION: float = 0.45
const LANE_WAYPOINT_ENDPOINT_PRIORITY_DISTANCE: float = 2.0
const JUNCTION_PORT_EXTENT_FACTOR: float = 2.5
const JUNCTION_PORT_EXTENT_MIN: float = 12.0
const JUNCTION_PORT_EXTENT_MAX: float = 80.0
const JUNCTION_FOOTPRINT_AREA_FACTOR: float = 8.0
const JUNCTION_MAX_ASPECT_RATIO: float = 12.0

# Junction-area attachment is tested by endpoint-footprint overlap and a
# prospective width-scaled footprint envelope, not by distance to node center.

static func resolve_position(
		raw: Vector3, ray_origin: Vector3, ray_dir: Vector3,
		settings: BuildSettings, road_type: RoadType,
		approach_origin: Variant = null) -> Dictionary:
	var node_candidate: RoadNode = null
	var node_core_candidate: RoadNode = null
	if settings.snap_node:
		# The green core remains strong, but a lane-connector centerline that is
		# visibly closer to the cursor may win. This makes the actual junction lane
		# paths selectable without sacrificing the node-center target.
		node_core_candidate = _find_snap_node_core_ray(
			ray_origin, ray_dir, raw.y, road_type, approach_origin)
		node_candidate = _find_snap_node_ray(
			ray_origin, ray_dir, raw.y, road_type, approach_origin)

	# Lane-connector arcs are real lane centerlines inside the junction patch.
	# They remain selectable even when disabled for traffic, because disabled arcs
	# are still visible geometric candidates in the junction editor.
	var arc_hit: Variant = null
	if settings.snap_lane:
		arc_hit = RoadOps.find_junction_lane_under_point(raw)
	if arc_hit != null:
		var arc: LaneArc = arc_hit["arc"]
		var choose_arc: bool = node_core_candidate == null
		if node_core_candidate != null:
			var node_distance: float = Vector2(
				raw.x - node_core_candidate.position.x,
				raw.z - node_core_candidate.position.z).length()
			choose_arc = float(arc_hit.get("dist", INF)) + 0.20 < node_distance
		if choose_arc:
			return {
				"point": arc_hit["point"], "kind": "junction_lane",
				"t_segment": null, "target_node": arc.node,
				"target_segment": null, "bake_dist": -1.0, "guide_dir": null,
				"lane_arc": arc,
			}
	if node_core_candidate != null:
		return _node_snap_result(node_core_candidate)

	# Compare lane and road centerline distances. The road centerline wins close
	# ties; an individual lane wins when the cursor is meaningfully closer to its
	# own centreline. This keeps the road centerline easy to acquire between lanes.
	var lane_hit: Variant = null
	if settings.snap_lane:
		lane_hit = RoadOps.find_lane_under_point(raw)
	var segment_hit: Variant = null
	if settings.snap_segment:
		segment_hit = RoadOps.find_segment_under_point(raw)
	if lane_hit != null:
		# A lane endpoint is already connected to its logical RoadNode. Treat a
		# hit at a trimmed junction-lane endpoint as an attachment to that node,
		# rather than splitting the underlying road a few metres before the node.
		# This is also what makes the lane lines at the patch edge usable targets.
		var lane_endpoint_target: Dictionary = _lane_endpoint_node_snap_result(lane_hit, raw)
		if not lane_endpoint_target.is_empty():
			return lane_endpoint_target

	if lane_hit != null and segment_hit != null:
		var lane_distance: float = float(lane_hit.get("dist", INF))
		var segment_distance: float = float(segment_hit.get("dist", INF))
		var lane_value: Variant = lane_hit.get("lane")
		var lane_near_generated_waypoint: bool = false
		if lane_value is Lane:
			var lane: Lane = lane_value
			var from_waypoint: bool = lane.from_node != null and lane.from_node.is_waypoint \
				and not lane.from_node.forced_junction
			var to_waypoint: bool = lane.to_node != null and lane.to_node.is_waypoint \
				and not lane.to_node.forced_junction
			var lane_offset: float = float(lane_hit.get("bake_dist", 0.0))
			var distance_from_lane_end: float = minf(lane_offset, maxf(0.0, lane.length - lane_offset))
			lane_near_generated_waypoint = distance_from_lane_end <= LANE_WAYPOINT_ENDPOINT_PRIORITY_DISTANCE \
				and (from_waypoint or to_waypoint)
		# Lane centerlines remain selectable all the way to waypoint endpoints.
		# Outside that endpoint zone the road centreline wins near ties; when the
		# cursor is close to a waypoint, the lane must not lose to the segment
		# centreline's split exclusion band, which would create a dead zone.
		if lane_near_generated_waypoint or lane_distance + 0.50 < segment_distance:
			return _lane_snap_result(lane_hit)
		return _segment_snap_result(segment_hit)
	if lane_hit != null:
		return _lane_snap_result(lane_hit)

	# Junction-region snapping tests the incoming road's endpoint-side footprint
	# against the current rendered patch. The target keeps the selected logical
	# node while the physical endpoint remains at the cursor as an offset port.
	if settings.snap_junction and road_type != null:
		var junction_node: RoadNode = _find_snap_junction_region(raw, road_type, approach_origin)
		if junction_node != null:
			var port_position := Vector3(raw.x, junction_node.position.y, raw.z)
			return {
				"point": port_position,
				"kind": "junction",
				"t_segment": null,
				"target_node": junction_node,
				"target_segment": null,
				"bake_dist": -1.0,
				"guide_dir": null,
			}

	# A node/waypoint that did not win its priority region can still be selected
	# when no junction, lane or segment target is available.
	if node_candidate != null:
		return _node_snap_result(node_candidate)

	if segment_hit != null:
		var segment: RoadSegment = segment_hit["segment"]
		var segment_point: Vector3 = segment_hit["point"]
		if _point_is_away_from_segment_endpoints(segment, segment_point):
			return _segment_snap_result(segment_hit)

	if settings.snap_guide and road_type != null:
		var guide_hit: Variant = _try_guide_snap(raw, road_type.lane_width, settings.snap_length)
		if guide_hit != null:
			var guide: Dictionary = guide_hit
			return {
				"point": guide["point"], "kind": "guide", "t_segment": null,
				"target_node": null, "target_segment": null,
				"bake_dist": -1.0, "guide_dir": guide["dir"],
			}

	return {
		"point": raw, "kind": "free", "t_segment": null,
		"target_node": null, "target_segment": null,
		"bake_dist": -1.0, "guide_dir": null,
	}


static func _lane_snap_result(lane_hit: Dictionary) -> Dictionary:
	var lane_segment: RoadSegment = lane_hit["segment"]
	return {
		"point": lane_hit["point"], "kind": "lane", "t_segment": lane_segment,
		"target_node": null, "target_segment": lane_segment,
		"bake_dist": float(lane_hit.get("bake_dist", -1.0)), "guide_dir": null,
	}


static func _lane_endpoint_node_snap_result(lane_hit: Dictionary, raw: Vector3) -> Dictionary:
	var lane_value: Variant = lane_hit.get("lane")
	if not (lane_value is Lane):
		return {}
	var lane: Lane = lane_value
	if lane.length < 0.1 or lane.from_node == null or lane.to_node == null:
		return {}

	var raw_bake_distance: float = float(lane_hit.get("bake_dist", -1.0))
	if raw_bake_distance < 0.0:
		return {}
	var bake_distance: float = clampf(raw_bake_distance, 0.0, lane.length)
	var from_distance: float = bake_distance
	var to_distance: float = lane.length - bake_distance
	var target_node: RoadNode = lane.from_node if from_distance <= to_distance else lane.to_node
	var distance_to_endpoint: float = minf(from_distance, to_distance)
	if target_node == null or not RoadGraph.nodes.has(target_node):
		return {}

	var road_type: RoadType = lane.segment.road_type if lane.segment != null else null
	var endpoint_limit: float = LANE_ENDPOINT_NODE_SNAP_DISTANCE
	if road_type != null:
		endpoint_limit = maxf(endpoint_limit, road_type.lane_width * 0.75)
	if distance_to_endpoint > endpoint_limit:
		return {}
	if absf(target_node.position.y - raw.y) > JUNCTION_ATTACHMENT_HEIGHT_TOLERANCE:
		return {}

	var is_junction_target: bool = target_node.segment_ends.size() >= 2 \
		and not _is_generated_waypoint(target_node) and not target_node.is_pass_through()
	if is_junction_target:
		var patch_distance: float = JunctionMesh.distance_to_footprint_xz(
			target_node, Vector2(raw.x, raw.z))
		if patch_distance > JUNCTION_LANE_ENDPOINT_PATCH_TOLERANCE:
			return {}
	else:
		# On an ordinary open endpoint or pass-through waypoint, require a much
		# tighter endpoint hit so interior lane snaps continue to split the road.
		if distance_to_endpoint > LANE_ENDPOINT_NODE_SNAP_DISTANCE:
			return {}

	return {
		"point": lane_hit.get("point", raw),
		"kind": "junction_lane" if is_junction_target else "node",
		"t_segment": null,
		"target_node": target_node,
		"target_segment": null,
		"bake_dist": -1.0,
		"guide_dir": null,
	}


static func _segment_snap_result(segment_hit: Dictionary) -> Dictionary:
	var segment: RoadSegment = segment_hit["segment"]
	return {
		"point": segment_hit["point"], "kind": "segment", "t_segment": segment,
		"target_node": null, "target_segment": segment,
		"bake_dist": float(segment_hit.get("bake_dist", -1.0)),
		"guide_dir": null,
	}


static func _node_snap_result(node: RoadNode) -> Dictionary:
	return {
		"point": node.position,
		"kind": "node",
		"t_segment": null,
		"target_node": node,
		"target_segment": null,
		"bake_dist": -1.0,
		"guide_dir": null,
	}

static func _is_generated_waypoint(node: RoadNode) -> bool:
	# Once an interior waypoint has three or more incident roads it is a real
	# junction, even if its origin flag remains is_waypoint=true. Only degree-one
	# and degree-two unforced generated nodes retain the small waypoint snap radius.
	return node != null and node.is_waypoint and not node.forced_junction \
		and node.segment_ends.size() < 3


static func _point_is_away_from_segment_endpoints(seg: RoadSegment, point: Vector3) -> bool:
	if seg == null:
		return false
	return point.distance_to(seg.get_endpoint_position(true)) > SEGMENT_ENDPOINT_EXCLUSION \
		and point.distance_to(seg.get_endpoint_position(false)) > SEGMENT_ENDPOINT_EXCLUSION

static func _node_snap_within_growth_budget(
		node: RoadNode, road_type: RoadType, approach_origin: Variant) -> bool:
	if node == null or road_type == null:
		return false
	# Ordinary endpoints and generated degree-two waypoints can become new
	# junctions when deliberately selected. They do not yet define an established
	# multi-arm footprint, so the growth budget must not block their node snap.
	if node.segment_ends.size() < 2 or _is_generated_waypoint(node):
		return true
	var node_xz := Vector2(node.position.x, node.position.z)
	return _within_junction_growth_budget(node, node_xz, road_type, approach_origin)


static func _ray_xz_at_height(origin: Vector3, direction: Vector3, height: float) -> Vector2:
	if absf(direction.y) < 0.0001:
		return Vector2(origin.x, origin.z)
	var distance: float = (height - origin.y) / direction.y
	if distance < 0.0:
		return Vector2(origin.x, origin.z)
	var point: Vector3 = origin + direction * distance
	return Vector2(point.x, point.z)


static func _find_snap_node_core_ray(
		origin: Vector3, dir: Vector3, reference_height: float,
		road_type: RoadType, approach_origin: Variant) -> RoadNode:
	var best: RoadNode = null
	var best_distance: float = NODE_CENTER_CORE_RADIUS
	var search_center: Vector2 = _ray_xz_at_height(origin, dir, reference_height)
	var search_bounds := Rect2(search_center - Vector2.ONE * NODE_CENTER_CORE_RADIUS,
		Vector2.ONE * NODE_CENTER_CORE_RADIUS * 2.0)
	for node in RoadOps.query_nodes_in_bounds(search_bounds):
		# Ordinary generated waypoints should not steal an individual lane snap.
		# A promoted/forced waypoint is a real junction and must remain directly
		# selectable in the high-priority center core.
		if node == null or _is_generated_waypoint(node):
			continue
		if absf(node.position.y - reference_height) > JUNCTION_SNAP_HEIGHT_TOLERANCE:
			continue
		var to_node: Vector3 = node.position - origin
		var projection: float = to_node.dot(dir)
		if projection < 0.0:
			continue
		var closest: Vector3 = origin + dir * projection
		var distance: float = closest.distance_to(node.position)
		if distance < best_distance and _node_snap_within_growth_budget(node, road_type, approach_origin):
			best_distance = distance
			best = node
	return best


static func _find_snap_node_ray(
		origin: Vector3, dir: Vector3, reference_height: float,
		road_type: RoadType, approach_origin: Variant) -> RoadNode:
	var best: RoadNode = null
	var best_score: float = INF
	var search_center: Vector2 = _ray_xz_at_height(origin, dir, reference_height)
	var search_radius: float = NODE_SNAP_RADIUS
	var search_bounds := Rect2(search_center - Vector2.ONE * search_radius,
		Vector2.ONE * search_radius * 2.0)
	for node in RoadOps.query_nodes_in_bounds(search_bounds):
		if node == null:
			continue
		if absf(node.position.y - reference_height) > JUNCTION_SNAP_HEIGHT_TOLERANCE:
			continue
		var is_waypoint: bool = _is_generated_waypoint(node)
		var limit: float = WAYPOINT_SNAP_RADIUS if is_waypoint else NODE_SNAP_RADIUS
		var to_node: Vector3 = node.position - origin
		var projection: float = to_node.dot(dir)
		if projection < 0.0:
			continue
		var closest: Vector3 = origin + dir * projection
		var distance: float = closest.distance_to(node.position)
		if distance > limit:
			continue
		if not _node_snap_within_growth_budget(node, road_type, approach_origin):
			continue
		# Prefer the nearest actual target. A tiny tie-break favours a logical
		# junction over an automatically generated waypoint at the same location.
		var score: float = distance + (0.05 if is_waypoint else 0.0)
		if score < best_score:
			best_score = score
			best = node
	return best


static func _find_snap_junction_region(
		raw: Vector3, road_type: RoadType, approach_origin: Variant = null) -> RoadNode:
	var best: RoadNode = null
	var best_overlap_score: float = -INF
	var raw_xz := Vector2(raw.x, raw.z)
	var broad_radius: float = JUNCTION_PORT_EXTENT_MAX + road_type.total_width()
	var search_bounds := Rect2(raw_xz - Vector2.ONE * broad_radius,
		Vector2.ONE * broad_radius * 2.0)
	for node in RoadOps.query_nodes_in_bounds(search_bounds):
		if node == null or node.segment_ends.size() < 2:
			continue
		if _is_generated_waypoint(node) or node.is_pass_through():
			continue
		# Cyan attachment is deliberately more forgiving vertically than a
		# direct node snap: it represents a shallow 3D junction attachment volume,
		# not the visible patch's exact elevation plane.
		if absf(node.position.y - raw.y) > JUNCTION_ATTACHMENT_HEIGHT_TOLERANCE:
			continue
		var cumulative_width: float = _get_cumulative_junction_width(node, road_type)
		var broad_reach: float = clampf(
			cumulative_width * JUNCTION_PORT_EXTENT_FACTOR,
			JUNCTION_PORT_EXTENT_MIN, JUNCTION_PORT_EXTENT_MAX)
		if raw_xz.distance_to(Vector2(node.position.x, node.position.z)) > broad_reach + road_type.total_width():
			continue
		var patch: PackedVector2Array = JunctionMesh.get_footprint_xz(node)
		if patch.size() < 3:
			continue
		# The incoming end-cap/approach footprint must physically overlap the
		# current patch. The candidate is tested against the patch itself, not a
		# fixed-radius circle around the logical node center.
		var overlap_score: float = _junction_endpoint_overlap_score(
			node, raw_xz, road_type, approach_origin, patch)
		if overlap_score <= 0.0:
			continue
		if not _within_junction_growth_budget(node, raw_xz, road_type, approach_origin, patch):
			continue
		if overlap_score > best_overlap_score:
			best_overlap_score = overlap_score
			best = node
	return best


static func _junction_endpoint_overlap_score(
		node: RoadNode, port: Vector2, incoming_type: RoadType, approach_origin: Variant,
		patch: PackedVector2Array = PackedVector2Array()) -> float:
	if patch.is_empty():
		patch = JunctionMesh.get_footprint_xz(node)
	if patch.size() < 3 or incoming_type == null:
		return 0.0
	var half_width: float = incoming_type.total_width() * 0.5
	var approach_dir := Vector2.ZERO
	var approach_distance: float = 0.0
	if approach_origin is Vector3:
		var origin: Vector3 = approach_origin
		var origin_xz := Vector2(origin.x, origin.z)
		approach_dir = port - origin_xz
		approach_distance = approach_dir.length()

	if approach_dir.length_squared() < 0.0001:
		# At the first endpoint, road direction is not yet established. Use a
		# circular endpoint cap, still requiring actual polygon overlap.
		var cap := PackedVector2Array()
		for i in range(20):
			var angle: float = TAU * float(i) / 20.0
			cap.append(port + Vector2(cos(angle), sin(angle)) * half_width)
		var cap_intersections: Array[PackedVector2Array] = Geometry2D.intersect_polygons(cap, patch)
		var cap_area: float = 0.0
		for polygon in cap_intersections:
			cap_area += RoadOps._polygon_area(polygon)
		return cap_area if cap_area > RoadOps.MIN_OVERLAP_AREA else 0.0

	approach_dir = approach_dir.normalized()
	var side := Vector2(-approach_dir.y, approach_dir.x) * half_width
	var cumulative_width: float = _get_cumulative_junction_width(node, incoming_type)
	var max_reach: float = clampf(
		cumulative_width * JUNCTION_PORT_EXTENT_FACTOR,
		JUNCTION_PORT_EXTENT_MIN,
		JUNCTION_PORT_EXTENT_MAX)
	# Test the candidate's full endpoint-side approach corridor up to the same
	# width-based reach enforced by the growth budget. This makes the cyan target
	# follow offset/expanded patches instead of only a short band near node center.
	var approach_length: float = minf(approach_distance, max_reach)
	if approach_length < 0.1:
		return 0.0
	var back: Vector2 = port - approach_dir * approach_length
	var approach_footprint := PackedVector2Array([
		back + side,
		port + side,
		port - side,
		back - side,
	])
	var intersections: Array[PackedVector2Array] = Geometry2D.intersect_polygons(approach_footprint, patch)
	var overlap_area: float = 0.0
	for polygon in intersections:
		overlap_area += RoadOps._polygon_area(polygon)
	return overlap_area if overlap_area > RoadOps.MIN_OVERLAP_AREA else 0.0


static func _get_cumulative_junction_width(node: RoadNode, incoming_road_type: RoadType) -> float:
	if node == null or incoming_road_type == null:
		return 0.0
	var cumulative_width: float = incoming_road_type.total_width()
	for entry in node.segment_ends:
		var connection: Dictionary = entry
		var segment_value: Variant = connection.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		if segment.road_type != null:
			cumulative_width += segment.road_type.total_width()
	return cumulative_width


static func _within_junction_growth_budget(
		node: RoadNode, candidate_port: Vector2,
		incoming_road_type: RoadType, approach_origin: Variant = null,
		existing_footprint: PackedVector2Array = PackedVector2Array()) -> bool:
	if node == null or incoming_road_type == null:
		return false

	# Use cumulative approach width, not root-sum-square width. The same bounded
	# reach is used by endpoint-overlap detection so cyan snapping grows with the
	# actual junction rather than remaining a small node-centred target.
	var cumulative_width: float = _get_cumulative_junction_width(node, incoming_road_type)

	var max_extent: float = clampf(
		cumulative_width * JUNCTION_PORT_EXTENT_FACTOR,
		JUNCTION_PORT_EXTENT_MIN,
		JUNCTION_PORT_EXTENT_MAX)
	var center := Vector2(node.position.x, node.position.z)
	if candidate_port.distance_to(center) + incoming_road_type.total_width() * 0.5 > max_extent:
		return false

	# Predict the actual approach boundary when the cursor is the end of a
	# construction operation. This is more accurate than adding only a circular
	# cap: the tangent-intersection calculation may place the new straight edge
	# noticeably inboard from the physical endpoint.
	var prospective_points := PackedVector2Array()
	if existing_footprint.is_empty():
		existing_footprint = JunctionMesh.get_footprint_xz(node)
	if existing_footprint.size() < 3:
		return false
	for point in existing_footprint:
		prospective_points.append(point)

	var half_width: float = incoming_road_type.total_width() * 0.5
	var candidate_curve: Curve3D = null
	if approach_origin is Vector3:
		var origin: Vector3 = approach_origin
		origin.y = node.position.y
		var endpoint := Vector3(candidate_port.x, node.position.y, candidate_port.y)
		if origin.distance_to(endpoint) > 0.1:
			candidate_curve = Curve3D.new()
			candidate_curve.add_point(origin)
			candidate_curve.add_point(endpoint)

	if candidate_curve != null:
		var length: float = candidate_curve.get_baked_length()
		# Preview-only conservative depth. Do not rebuild every approach's lane
		# curves/tangent intersections on each mouse event; the exact boundary is
		# recalculated once the road is committed and the graph is rebuilt.
		var preview_depth: float = maxf(2.0, half_width + 1.0)
		var depth: float = minf(preview_depth, length * 0.40)
		var end_section: Dictionary = RoadMesh.sample_cross_section(candidate_curve, length, half_width)
		var boundary_section: Dictionary = RoadMesh.sample_cross_section(
			candidate_curve, maxf(0.0, length - depth), half_width)
		prospective_points.append(Vector2(end_section["left"].x, end_section["left"].z))
		prospective_points.append(Vector2(end_section["right"].x, end_section["right"].z))
		prospective_points.append(Vector2(boundary_section["left"].x, boundary_section["left"].z))
		prospective_points.append(Vector2(boundary_section["right"].x, boundary_section["right"].z))
	else:
		# At the first endpoint the road direction is not yet known. Use a
		# conservative endpoint cap; the full extension is checked at the end snap.
		for sample_index in range(20):
			var angle: float = TAU * float(sample_index) / 20.0
			prospective_points.append(candidate_port + Vector2(cos(angle), sin(angle)) * half_width)

	var prospective_hull: PackedVector2Array = Geometry2D.convex_hull(prospective_points)
	if prospective_hull.size() < 3:
		return false

	var max_area: float = JUNCTION_FOOTPRINT_AREA_FACTOR * cumulative_width * cumulative_width
	if RoadOps._polygon_area(prospective_hull) > max_area:
		return false
	var bounds: Rect2 = _polygon_bounds(prospective_hull)
	var max_span: float = clampf(cumulative_width * JUNCTION_PORT_EXTENT_FACTOR, JUNCTION_PORT_EXTENT_MIN, JUNCTION_PORT_EXTENT_MAX)
	if maxf(bounds.size.x, bounds.size.y) > max_span:
		return false
	var min_span: float = maxf(1.0, minf(bounds.size.x, bounds.size.y))
	if maxf(bounds.size.x, bounds.size.y) / min_span > JUNCTION_MAX_ASPECT_RATIO:
		return false
	return true


static func _polygon_bounds(polygon: PackedVector2Array) -> Rect2:
	if polygon.is_empty():
		return Rect2()
	var min_point: Vector2 = polygon[0]
	var max_point: Vector2 = polygon[0]
	for point in polygon:
		min_point.x = minf(min_point.x, point.x)
		min_point.y = minf(min_point.y, point.y)
		max_point.x = maxf(max_point.x, point.x)
		max_point.y = maxf(max_point.y, point.y)
	return Rect2(min_point, max_point - min_point)


static func _try_guide_snap(raw: Vector3, lane_w: float, snap_to_ticks: bool) -> Variant:
	var max_len: float = lane_w * 10.0
	var best_origin := Vector3.ZERO
	var best_dir := Vector3.ZERO
	var best_t: float = 0.0
	var best_dist: float = GUIDE_SNAP_RADIUS
	var found := false

	var guide_search_radius: float = max_len + GUIDE_SNAP_RADIUS
	var guide_bounds := Rect2(
		Vector2(raw.x, raw.z) - Vector2.ONE * guide_search_radius,
		Vector2.ONE * guide_search_radius * 2.0)
	for node in RoadOps.query_nodes_in_bounds(guide_bounds):
		for entry in node.segment_ends:
			var e: Dictionary = entry
			var seg_v: Variant = e["segment"]
			if seg_v == null:
				continue
			var seg: RoadSegment = seg_v
			if seg.road_type == null:
				continue
			var is_start: bool = bool(e["is_start"])
			var endpoint: Vector3 = seg.get_endpoint_position(is_start)
			var inward: Vector3 = seg.get_endpoint_outward_tangent(is_start)
			inward.y = 0.0
			if inward.length_squared() < 0.0001:
				continue
			inward = inward.normalized()
			var outward: Vector3 = -inward
			var perp := Vector3(-outward.z, 0.0, outward.x)

			var dirs: Array[Vector3] = [outward, perp, -perp]
			for dv in dirs:
				var dirv: Vector3 = dv
				var v: Vector3 = raw - endpoint
				v.y = 0.0
				var t: float = v.dot(dirv)
				if t < 0.0:
					continue
				if t > max_len:
					t = max_len
				var pt: Vector3 = endpoint + dirv * t
				var dist: float = Vector2(pt.x - raw.x, pt.z - raw.z).length()
				if dist < best_dist:
					best_dist = dist
					best_origin = endpoint
					best_dir = dirv
					best_t = t
					found = true

	if not found:
		return null

	if snap_to_ticks:
		var snapped_t: float = roundf(best_t / lane_w) * lane_w
		if snapped_t < lane_w * 0.5:
			snapped_t = lane_w
		if snapped_t > max_len:
			snapped_t = max_len
		return { "point": best_origin + best_dir * snapped_t, "dir": best_dir }

	return { "point": best_origin + best_dir * best_t, "dir": best_dir }

static func resolve_direction(
		start: Vector3, end: Vector3, start_t_segment: Variant, start_guide_dir: Variant,
		settings: BuildSettings, start_node_target: RoadNode = null) -> Dictionary:
	var dir: Vector3 = end - start
	dir.y = 0.0
	if dir.length_squared() < 0.01:
		return { "point": end, "kind": "" }
	var length: float = dir.length()
	dir = dir.normalized()

	if settings.snap_angle:
		var ref_v: Variant = _angle_reference(start, start_t_segment, start_guide_dir, dir, start_node_target)
		var ref: Vector3 = ref_v
		var ref_angle: float = atan2(ref.z, ref.x)
		var step: float = deg_to_rad(settings.angle_step_deg)
		var current_angle: float = atan2(dir.z, dir.x)
		var rel: float = current_angle - ref_angle
		var snapped_rel: float = roundf(rel / step) * step
		var snapped_a: float = ref_angle + snapped_rel
		var ad: Vector3 = Vector3(cos(snapped_a), 0.0, sin(snapped_a))
		var dot: float = clampf(dir.dot(ad), -1.0, 1.0)
		var diff: float = rad_to_deg(acos(dot))
		if diff <= ANGLE_TOLERANCE_DEG:
			return { "point": start + ad * length, "kind": "angle" }

	return { "point": end, "kind": "" }

static func _angle_reference(
		start: Vector3, start_t_segment: Variant, start_guide_dir: Variant,
		drag_dir: Vector3, start_node_target: RoadNode) -> Variant:
	if start_t_segment != null:
		var d: Variant = _segment_dir(start_t_segment, start)
		if d != null:
			return d
	if start_guide_dir != null:
		var gd: Vector3 = start_guide_dir
		if gd.length_squared() > 0.5:
			return gd
	# Only an explicitly snapped node may supply a junction-relative angle
	# reference. A nearby node that was not selected must not constrain a free
	# endpoint or bias an offset ramp.
	if start_node_target != null and start_node_target.segment_ends.size() > 0:
		var best: Vector3 = Vector3.ZERO
		var best_dot: float = -2.0
		for entry in start_node_target.segment_ends:
			var e: Dictionary = entry
			var seg: Variant = e.get("segment")
			if not is_instance_valid(seg):
				continue
			var road_segment: RoadSegment = seg
			var direction: Vector3 = road_segment.get_endpoint_outward_tangent(bool(e.get("is_start", false)))
			direction.y = 0.0
			if direction.length_squared() < 0.0001:
				continue
			direction = direction.normalized()
			var dot: float = absf(direction.dot(drag_dir))
			if dot > best_dot:
				best_dot = dot
				best = direction
		if best.length_squared() > 0.5:
			return best
	return Vector3(1.0, 0.0, 0.0)

static func _segment_dir(seg: Variant, near_point: Vector3 = Vector3.INF) -> Variant:
	if not is_instance_valid(seg):
		return null
	var s: RoadSegment = seg
	if s.curve == null or s.curve.point_count < 2:
		return null
	var length: float = s.curve.get_baked_length()
	if length < 0.1:
		return null
	var sample_distance: float = length * 0.5
	if near_point != Vector3.INF:
		var closest: Dictionary = RoadOps._get_closest_point_on_curve(near_point, s.curve, length)
		sample_distance = float(closest.get("bake", sample_distance))
	var before: Vector3 = s.curve.sample_baked(maxf(0.0, sample_distance - 0.25))
	var after: Vector3 = s.curve.sample_baked(minf(length, sample_distance + 0.25))
	var direction: Vector3 = after - before
	direction.y = 0.0
	if direction.length_squared() < 0.0001:
		return null
	return direction.normalized()
