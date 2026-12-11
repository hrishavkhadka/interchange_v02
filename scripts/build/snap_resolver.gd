class_name SnapResolver
extends RefCounted

const NODE_SNAP_RADIUS: float = 4.75
const WAYPOINT_SNAP_RADIUS: float = 4.00
const WAYPOINT_CENTER_CORE_RADIUS: float = 4.00
const ANGLE_TOLERANCE_DEG: float = 9.0
const GUIDE_SNAP_RADIUS: float = 1.25
const JUNCTION_SNAP_HEIGHT_TOLERANCE: float = 3.5
const JUNCTION_ATTACHMENT_HEIGHT_TOLERANCE: float = 3.5
const NODE_CENTER_CORE_RADIUS: float = 4.75
const JUNCTION_CENTER_PRIORITY_RADIUS: float = 3.50
const LANE_ENDPOINT_NODE_SNAP_DISTANCE: float = 1.25
const JUNCTION_LANE_ENDPOINT_PATCH_TOLERANCE: float = 2.5
# Road-segment split snapping alone avoids the exact node endpoint. Lane snaps have no such exclusion.
const SEGMENT_ENDPOINT_EXCLUSION: float = 0.45
const LANE_WAYPOINT_ENDPOINT_PRIORITY_DISTANCE: float = 2.0
const JUNCTION_PORT_EXTENT_FACTOR: float = 2.5
const JUNCTION_PORT_EXTENT_MIN: float = 12.0
const JUNCTION_PORT_EXTENT_MAX: float = 80.0

# Offset junction attachment uses the rendered patch as a shallow 3D volume
# and keeps the selected cursor position as the physical port.

static func resolve_position(
		raw: Vector3, ray_origin: Vector3, ray_dir: Vector3,
		settings: BuildSettings, road_type: RoadType,
		approach_origin: Variant = null,
		excluded_node: RoadNode = null) -> Dictionary:
	var node_candidate: RoadNode = null
	var node_core_candidate: RoadNode = null
	var waypoint_core_candidate: RoadNode = null
	if settings.snap_node:
		node_core_candidate = _find_snap_node_core_ray(ray_origin, ray_dir, raw.y, excluded_node)
		waypoint_core_candidate = _find_snap_waypoint_core_ray(
			ray_origin, ray_dir, raw.y, excluded_node)
		node_candidate = _find_snap_node_ray(ray_origin, ray_dir, raw.y, excluded_node)

	# Keep ordinary generated waypoints selectable, but do not let their broad
	# centre core steal a lane hit that is visibly closer to an actual lane.
	var core_node_candidate: RoadNode = node_core_candidate
	if waypoint_core_candidate != null:
		if core_node_candidate == null:
			core_node_candidate = waypoint_core_candidate
		else:
			var node_core_distance: float = _ray_distance_to_node(
				ray_origin, ray_dir, core_node_candidate)
			var waypoint_core_distance: float = _ray_distance_to_node(
				ray_origin, ray_dir, waypoint_core_candidate)
			if waypoint_core_distance < node_core_distance:
				core_node_candidate = waypoint_core_candidate

	# The centre of a real junction is a stronger target than before, but its
	# priority remains deliberately compact so lane lines in the patch stay usable.
	if core_node_candidate != null and core_node_candidate.segment_ends.size() >= 2 \
			and not core_node_candidate.is_pass_through() \
			and not core_node_candidate.is_pure_waypoint():
		var junction_center_distance: float = Vector2(
			raw.x - core_node_candidate.position.x,
			raw.z - core_node_candidate.position.z).length()
		if junction_center_distance > JUNCTION_CENTER_PRIORITY_RADIUS:
			core_node_candidate = null

	# Actual LaneArc connectors and the cached full approach-lane curves are both
	# valid lane targets inside a junction patch. The full curve preserves the
	# segment's bend between the trimmed simulation endpoint and physical port.
	var arc_hit: Variant = null
	var approach_lane_hit: Variant = null
	if settings.snap_lane:
		arc_hit = RoadOps.find_junction_lane_under_point(raw)
		approach_lane_hit = RoadOps.find_junction_lane_approach_under_point(raw)
	if arc_hit != null:
		var arc_value: Variant = arc_hit.get("arc")
		if arc_value is LaneArc:
			var hit_arc: LaneArc = arc_value
			if hit_arc.node == excluded_node:
				arc_hit = null
	if approach_lane_hit != null and approach_lane_hit.get("node") == excluded_node:
		approach_lane_hit = null
	var junction_lane_hit: Variant = arc_hit
	if approach_lane_hit != null and (arc_hit == null \
			or float(approach_lane_hit.get("dist", INF)) + 0.15 < float(arc_hit.get("dist", INF))):
		junction_lane_hit = approach_lane_hit

	# Physical lane hits on the approach itself must also be resolved before the
	# broad cyan junction volume. Otherwise that volume masks lanes as the cursor
	# gets near the patch, even though the lane is still a valid road target.
	var lane_hit: Variant = null
	var segment_hit: Variant = null
	if settings.snap_lane:
		lane_hit = RoadOps.find_lane_under_point(raw)
	if settings.snap_segment:
		segment_hit = RoadOps.find_segment_under_point(raw)

	# A trimmed lane endpoint belongs to the junction/waypoint node. Preserve the
	# useful boundary snap, except when it is the same node already used by the
	# first endpoint of this road; otherwise short outward arms snap both ends to
	# one junction and are falsely rejected as a same-node loop.
	var suppress_split_near_excluded_junction: bool = false
	if lane_hit != null:
		var lane_endpoint_target: Dictionary = _lane_endpoint_node_snap_result(lane_hit, raw)
		if not lane_endpoint_target.is_empty():
			if lane_endpoint_target.get("target_node") != excluded_node:
				return lane_endpoint_target
			lane_hit = null
			segment_hit = null
			suppress_split_near_excluded_junction = true

	# The untrimmed road centreline continues through the junction patch, and
	# the road slab also extends some distance beyond the visible patch edge.
	# Do not interpret a cursor on one of the start junction's own approaches as
	# a request to split that same approach. Otherwise a short fourth arm is
	# misclassified until its endpoint is dragged past the incident-road capture
	# corridor. More distant splits on the same road remain available.
	if excluded_node != null and road_type != null:
		var excluded_approach_reach: float = clampf(
			maxf(road_type.total_width() * 2.0, 8.0), 8.0, 48.0)
		if lane_hit != null and _is_near_excluded_junction_approach(
				excluded_node, lane_hit.get("segment"), raw, excluded_approach_reach):
			lane_hit = null
			suppress_split_near_excluded_junction = true
		if segment_hit != null and _is_near_excluded_junction_approach(
				excluded_node, segment_hit.get("segment"), raw, excluded_approach_reach):
			segment_hit = null
			suppress_split_near_excluded_junction = true

	var prefer_lane: bool = false
	if lane_hit != null and segment_hit != null:
		var lane_distance: float = float(lane_hit.get("dist", INF))
		var segment_distance: float = float(segment_hit.get("dist", INF))
		var lane_value: Variant = lane_hit.get("lane")
		var lane_near_generated_waypoint: bool = false
		if lane_value is Lane:
			var lane: Lane = lane_value
			var from_waypoint: bool = lane.from_node != null and _is_generated_waypoint(lane.from_node)
			var to_waypoint: bool = lane.to_node != null and _is_generated_waypoint(lane.to_node)
			var lane_offset: float = float(lane_hit.get("bake_dist", 0.0))
			var distance_from_lane_end: float = minf(lane_offset, maxf(0.0, lane.length - lane_offset))
			lane_near_generated_waypoint = distance_from_lane_end <= LANE_WAYPOINT_ENDPOINT_PRIORITY_DISTANCE \
				and (from_waypoint or to_waypoint)
		prefer_lane = lane_near_generated_waypoint or lane_distance + 0.50 < segment_distance
	elif lane_hit != null:
		prefer_lane = true

	# Compare a lane/connector target with the logical centre. At the exact centre
	# the node wins; on a lane line the lane wins as soon as it is clearly closer.
	if junction_lane_hit != null:
		var target_node: RoadNode = null
		if junction_lane_hit.has("arc"):
			var arc: LaneArc = junction_lane_hit["arc"]
			target_node = arc.node
		else:
			target_node = junction_lane_hit.get("node")
		var lane_distance: float = float(junction_lane_hit.get("dist", INF))
		var choose_lane: bool = core_node_candidate == null
		if core_node_candidate != null:
			var node_distance: float = Vector2(
				raw.x - core_node_candidate.position.x,
				raw.z - core_node_candidate.position.z).length()
			choose_lane = lane_distance + 0.35 < node_distance
		if choose_lane and target_node != null and target_node != excluded_node:
			return {
				"point": junction_lane_hit["point"], "kind": "junction_lane",
				"t_segment": null, "target_node": target_node,
				"target_segment": null, "bake_dist": -1.0, "guide_dir": null,
				"lane_arc": junction_lane_hit.get("arc"),
			}

	if prefer_lane:
		return _lane_snap_result(lane_hit)

	if core_node_candidate != null:
		return _node_snap_result(core_node_candidate)

	# Only use the junction's approach-corridor test when the endpoint is not
	# already starting from that same junction. This prevents the corridor that
	# begins inside a patch from capturing every short outward endpoint.
	if settings.snap_junction and road_type != null:
		var junction_node: RoadNode = _find_snap_junction_region(
			raw, road_type, approach_origin, excluded_node)
		if junction_node != null:
			var port_position := Vector3(raw.x, junction_node.position.y, raw.z)
			return {
				"point": port_position, "kind": "junction",
				"t_segment": null, "target_node": junction_node,
				"target_segment": null, "bake_dist": -1.0, "guide_dir": null,
			}

	if node_candidate != null:
		return _node_snap_result(node_candidate)

	if segment_hit != null and not suppress_split_near_excluded_junction:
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


static func _is_near_excluded_junction_approach(
		node: RoadNode, segment_value: Variant, raw: Vector3, max_reach: float) -> bool:
	if node == null or not (segment_value is RoadSegment):
		return false
	var segment: RoadSegment = segment_value
	if segment.curve == null:
		return false
	var node_side_is_start: Variant = null
	for connection in node.segment_ends:
		var entry: Dictionary = connection
		if entry.get("segment") == segment:
			node_side_is_start = bool(entry.get("is_start", false))
			break
	if node_side_is_start == null:
		return false
	var segment_length: float = segment.curve.get_baked_length()
	if segment_length < 0.1:
		return false
	var closest: Dictionary = RoadOps._get_closest_point_on_curve(raw, segment.curve, segment_length)
	var bake_distance: float = float(closest.get("bake", -1.0))
	if bake_distance < 0.0:
		return false
	var distance_from_junction_port: float = bake_distance if bool(node_side_is_start) else segment_length - bake_distance
	return distance_from_junction_port <= max_reach


static func _node_has_segment(node: RoadNode, segment_value: Variant) -> bool:
	if node == null or not (segment_value is RoadSegment):
		return false
	for connection in node.segment_ends:
		var entry: Dictionary = connection
		if entry.get("segment") == segment_value:
			return true
	return false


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
	# Only a node whose two physical ports still meet is a curve-splitting
	# waypoint. Offset two-arm nodes and promoted nodes are selectable as junctions.
	return node != null and node.is_pure_waypoint()


static func _point_is_away_from_segment_endpoints(seg: RoadSegment, point: Vector3) -> bool:
	if seg == null:
		return false
	return point.distance_to(seg.get_endpoint_position(true)) > SEGMENT_ENDPOINT_EXCLUSION \
		and point.distance_to(seg.get_endpoint_position(false)) > SEGMENT_ENDPOINT_EXCLUSION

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
		excluded_node: RoadNode = null) -> RoadNode:
	var best: RoadNode = null
	var best_distance: float = NODE_CENTER_CORE_RADIUS
	var search_center: Vector2 = _ray_xz_at_height(origin, dir, reference_height)
	var search_radius: float = NODE_CENTER_CORE_RADIUS + JUNCTION_SNAP_HEIGHT_TOLERANCE
	var search_bounds := Rect2(search_center - Vector2.ONE * search_radius,
		Vector2.ONE * search_radius * 2.0)
	for node in RoadOps.query_nodes_in_bounds(search_bounds):
		# Ordinary generated waypoints should not steal an individual lane snap.
		# A promoted/forced waypoint is a real junction and must remain directly
		# selectable in the high-priority center core.
		if node == null or node == excluded_node or _is_generated_waypoint(node):
			continue
		if absf(node.position.y - reference_height) > JUNCTION_SNAP_HEIGHT_TOLERANCE:
			continue
		var to_node: Vector3 = node.position - origin
		var projection: float = to_node.dot(dir)
		if projection < 0.0:
			continue
		var closest: Vector3 = origin + dir * projection
		var distance: float = closest.distance_to(node.position)
		if distance < best_distance:
			best_distance = distance
			best = node
	return best


static func _ray_distance_to_node(origin: Vector3, dir: Vector3, node: RoadNode) -> float:
	if node == null:
		return INF
	var to_node: Vector3 = node.position - origin
	var projection: float = to_node.dot(dir)
	if projection < 0.0:
		return INF
	return (origin + dir * projection).distance_to(node.position)


static func _find_snap_waypoint_core_ray(
		origin: Vector3, dir: Vector3, reference_height: float,
		excluded_node: RoadNode = null) -> RoadNode:
	var best: RoadNode = null
	var best_distance: float = WAYPOINT_CENTER_CORE_RADIUS
	var search_center: Vector2 = _ray_xz_at_height(origin, dir, reference_height)
	var search_radius: float = WAYPOINT_CENTER_CORE_RADIUS + JUNCTION_SNAP_HEIGHT_TOLERANCE
	var search_bounds := Rect2(search_center - Vector2.ONE * search_radius,
		Vector2.ONE * search_radius * 2.0)
	for node in RoadOps.query_nodes_in_bounds(search_bounds):
		if node == null or node == excluded_node or not _is_generated_waypoint(node):
			continue
		if absf(node.position.y - reference_height) > JUNCTION_SNAP_HEIGHT_TOLERANCE:
			continue
		var distance: float = _ray_distance_to_node(origin, dir, node)
		if distance < best_distance:
			best_distance = distance
			best = node
	return best


static func _find_snap_node_ray(
		origin: Vector3, dir: Vector3, reference_height: float,
		excluded_node: RoadNode = null) -> RoadNode:
	var best: RoadNode = null
	var best_score: float = INF
	var search_center: Vector2 = _ray_xz_at_height(origin, dir, reference_height)
	var search_radius: float = NODE_SNAP_RADIUS
	var query_radius: float = search_radius + JUNCTION_SNAP_HEIGHT_TOLERANCE
	var search_bounds := Rect2(search_center - Vector2.ONE * query_radius,
		Vector2.ONE * query_radius * 2.0)
	for node in RoadOps.query_nodes_in_bounds(search_bounds):
		if node == null or node == excluded_node:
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
		# Prefer the nearest actual target. A tiny tie-break favours a logical
		# junction over an automatically generated waypoint at the same location.
		var score: float = distance + (0.05 if is_waypoint else 0.0)
		if score < best_score:
			best_score = score
			best = node
	return best


static func _find_snap_junction_region(
		raw: Vector3, road_type: RoadType, approach_origin: Variant = null,
		excluded_node: RoadNode = null) -> RoadNode:
	var best: RoadNode = null
	var best_overlap_score: float = -INF
	var raw_xz := Vector2(raw.x, raw.z)
	var broad_radius: float = JUNCTION_PORT_EXTENT_MAX + road_type.total_width()
	var search_bounds := Rect2(raw_xz - Vector2.ONE * broad_radius,
		Vector2.ONE * broad_radius * 2.0)
	for node in RoadOps.query_nodes_in_bounds(search_bounds):
		if node == null or node == excluded_node or node.segment_ends.size() < 2:
			continue
		if node.is_pure_waypoint() or node.is_pass_through():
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
		# Prefer physical endpoint-volume inclusion. The approach-corridor overlap
		# remains a fallback for endpoints approaching the outer side of the patch.
		# Treat the rendered patch plus roughly half an incoming road width as a
		# shallow attachment volume. A short segment must not need to cross a
		# minimum area of the patch before its endpoint can join the junction.
		# Keep the cursor's XZ position as the physical port (offset connection).
		var patch_distance: float = JunctionMesh.distance_to_footprint_xz(node, raw_xz)
		var endpoint_inside_volume: bool = patch_distance <= maxf(1.0, road_type.total_width() * 0.5)
		var overlap_score: float = _junction_endpoint_overlap_score(
			node, raw_xz, road_type, approach_origin, patch)
		if not endpoint_inside_volume and overlap_score <= 0.0:
			continue
		if not _within_junction_growth_budget(node, raw_xz, road_type):
			continue
		var candidate_score: float = maxf(overlap_score, 0.001) - patch_distance * 0.01
		if candidate_score > best_overlap_score:
			best_overlap_score = candidate_score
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
		incoming_road_type: RoadType) -> bool:
	if node == null or incoming_road_type == null:
		return false
	# Keep offset ports bounded relative to the logical junction, but do not let
	# the length or aspect ratio of the entire incoming road decide whether its
	# endpoint can attach. The endpoint corridor/patch overlap was already tested
	# by _junction_endpoint_overlap_score().
	var cumulative_width: float = _get_cumulative_junction_width(node, incoming_road_type)
	var max_extent: float = clampf(
		cumulative_width * JUNCTION_PORT_EXTENT_FACTOR,
		JUNCTION_PORT_EXTENT_MIN,
		JUNCTION_PORT_EXTENT_MAX)
	var half_width: float = incoming_road_type.total_width() * 0.5
	var center := Vector2(node.position.x, node.position.z)
	return candidate_port.distance_to(center) + half_width <= max_extent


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
