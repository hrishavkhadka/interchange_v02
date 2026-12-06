class_name SnapResolver
extends RefCounted

const NODE_SNAP_RADIUS: float = 1.75
const WAYPOINT_SNAP_RADIUS: float = 0.70
const ANGLE_TOLERANCE_DEG: float = 9.0
const GUIDE_SNAP_RADIUS: float = 1.25
const JUNCTION_SNAP_HEIGHT_TOLERANCE: float = 1.5
const NODE_CENTER_CORE_RADIUS: float = 0.65
const SEGMENT_ENDPOINT_EXCLUSION: float = 0.45

# A cyan junction-region attachment may grow a junction only within a
# width-scaled envelope. The absolute cap prevents repeated attachments from
# creating arbitrarily large/elongated junction regions.
const JUNCTION_PORT_EXTENT_FACTOR: float = 0.90
const JUNCTION_PORT_EXTENT_MIN: float = 6.0
const JUNCTION_PORT_EXTENT_MAX: float = 30.0
const JUNCTION_FOOTPRINT_AREA_FACTOR: float = 1.25

static func resolve_position(raw: Vector3, ray_origin: Vector3, ray_dir: Vector3, settings: BuildSettings, road_type: RoadType) -> Dictionary:
	var node_candidate: RoadNode = null
	if settings.snap_node:
		node_candidate = _find_snap_node_ray(ray_origin, ray_dir, raw.y)
		# The small center core is reserved for an unambiguous green node snap.
		# Outside that core, lane snapping gets priority so a nearby node or
		# waypoint cannot steal a lane target along a junction approach.
		if node_candidate != null:
			var node_center_distance := Vector2(
				node_candidate.position.x - raw.x,
				node_candidate.position.z - raw.z).length()
			if node_center_distance <= NODE_CENTER_CORE_RADIUS:
				return _node_snap_result(node_candidate)

	# Lane targets take priority over broad junction and road-footprint targets.
	# This makes individual lane selection reliable close to junctions/waypoints.
	if settings.snap_lane:
		var lane_hit: Variant = RoadOps.find_lane_under_point(raw)
		if lane_hit != null:
			var lane_segment: RoadSegment = lane_hit["segment"]
			var lane_point: Vector3 = lane_hit["point"]
			if _point_is_away_from_segment_endpoints(lane_segment, lane_point):
				return {
					"point": lane_point, "kind": "lane", "t_segment": lane_segment,
					"target_node": null, "target_segment": lane_segment,
					"bake_dist": -1.0, "guide_dir": null,
				}

	# The junction-region target uses the actual visible junction footprint.
	# There is no fixed-radius offset from the logical node center; the only
	# additional restriction is the width-scaled maximum growth envelope.
	if settings.snap_junction and road_type != null:
		var junction_node: RoadNode = _find_snap_junction_region(raw, road_type)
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

	# A node/waypoint that did not win the tiny center-core test can still be
	# selected when neither a lane nor a junction region is under the cursor.
	if node_candidate != null:
		return _node_snap_result(node_candidate)

	if settings.snap_segment:
		var segment_hit: Variant = RoadOps.find_segment_under_point(raw)
		if segment_hit != null:
			var segment: RoadSegment = segment_hit["segment"]
			var segment_point: Vector3 = segment_hit["point"]
			if _point_is_away_from_segment_endpoints(segment, segment_point):
				return {
					"point": segment_point, "kind": "segment", "t_segment": segment,
					"target_node": null, "target_segment": segment,
					"bake_dist": float(segment_hit.get("bake_dist", -1.0)),
					"guide_dir": null,
				}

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

static func _point_is_away_from_segment_endpoints(seg: RoadSegment, point: Vector3) -> bool:
	if seg == null:
		return false
	return point.distance_to(seg.get_endpoint_position(true)) > SEGMENT_ENDPOINT_EXCLUSION \
		and point.distance_to(seg.get_endpoint_position(false)) > SEGMENT_ENDPOINT_EXCLUSION

static func _find_snap_node_ray(origin: Vector3, dir: Vector3, reference_height: float) -> RoadNode:
	var best: RoadNode = null
	var best_d: float = NODE_SNAP_RADIUS
	for n in RoadGraph.nodes:
		if absf(n.position.y - reference_height) > JUNCTION_SNAP_HEIGHT_TOLERANCE:
			continue
		var limit: float = WAYPOINT_SNAP_RADIUS if n.is_pass_through() else NODE_SNAP_RADIUS
		var to_n: Vector3 = n.position - origin
		var proj: float = to_n.dot(dir)
		if proj < 0.0:
			continue
		var closest: Vector3 = origin + dir * proj
		var d: float = closest.distance_to(n.position)
		if d < minf(best_d, limit):
			best_d = d
			best = n
	return best

static func _find_snap_junction_region(raw: Vector3, road_type: RoadType) -> RoadNode:
	var best: RoadNode = null
	var best_center_distance: float = INF
	var raw_xz := Vector2(raw.x, raw.z)
	for node in RoadGraph.nodes:
		if node == null or node.segment_ends.size() < 2:
			continue
		if node.is_pass_through():
			continue
		if absf(node.position.y - raw.y) > JUNCTION_SNAP_HEIGHT_TOLERANCE:
			continue
		if not JunctionMesh.contains_xz(node, raw_xz, 0.05):
			continue
		if not _within_junction_growth_budget(node, raw_xz, road_type):
			continue
		var center_distance_squared: float = Vector2(node.position.x - raw.x, node.position.z - raw.z).length_squared()
		if center_distance_squared < best_center_distance:
			best_center_distance = center_distance_squared
			best = node
	return best


static func _within_junction_growth_budget(node: RoadNode, candidate_port: Vector2, incoming_road_type: RoadType) -> bool:
	if node == null or incoming_road_type == null:
		return false

	var incoming_width: float = incoming_road_type.total_width()
	var sum_width_squared: float = incoming_width * incoming_width
	for entry in node.segment_ends:
		var connection: Dictionary = entry
		var segment_value: Variant = connection.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		if segment.road_type == null:
			continue
		var width: float = segment.road_type.total_width()
		sum_width_squared += width * width

	# Root-sum-square width scaling grows with the connected approaches, but
	# more slowly than a simple sum. The absolute cap prevents chained cyan
	# attachments from creating indefinitely large junctions.
	var max_extent: float = clampf(
		sqrt(sum_width_squared) * JUNCTION_PORT_EXTENT_FACTOR,
		JUNCTION_PORT_EXTENT_MIN,
		JUNCTION_PORT_EXTENT_MAX)
	var center := Vector2(node.position.x, node.position.z)
	if candidate_port.distance_to(center) + incoming_road_type.total_width() * 0.5 > max_extent:
		return false

	# Also reject further cyan growth when the existing patch itself has already
	# exceeded the width-scaled area budget. Phase 4 will replace this hull-area
	# check with a cap on the final concave junction footprint.
	var footprint: PackedVector2Array = JunctionMesh.get_footprint_xz(node)
	if footprint.size() >= 3:
		var existing_area: float = RoadOps._polygon_area(footprint)
		var max_area: float = JUNCTION_FOOTPRINT_AREA_FACTOR * sum_width_squared
		if existing_area > max_area:
			return false
	return true

static func _try_guide_snap(raw: Vector3, lane_w: float, snap_to_ticks: bool) -> Variant:
	var max_len: float = lane_w * 10.0
	var best_origin := Vector3.ZERO
	var best_dir := Vector3.ZERO
	var best_t: float = 0.0
	var best_dist: float = GUIDE_SNAP_RADIUS
	var found := false

	for node in RoadGraph.nodes:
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
