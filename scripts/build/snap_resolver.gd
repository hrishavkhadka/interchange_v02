class_name SnapResolver
extends RefCounted

const NODE_SNAP_RADIUS: float = 5.0
const WAYPOINT_SNAP_RADIUS: float = 2.0
const ANGLE_TOLERANCE_DEG: float = 9.0
const GUIDE_SNAP_RADIUS: float = 2.5
const JUNCTION_SNAP_HEIGHT_TOLERANCE: float = 1.5
const NODE_CENTER_CORE_RADIUS: float = 1.5

static func resolve_position(raw: Vector3, ray_origin: Vector3, ray_dir: Vector3, settings: BuildSettings, road_type: RoadType) -> Dictionary:
	# A junction-region target is deliberately different from a node target:
	# it keeps the cursor's physical XZ position while retaining the junction's
	# logical RoadNode identity. RoadSegment.curve will store the resulting port
	# offset when the new connection is created.
	if settings.snap_junction:
		var junction_node: RoadNode = _find_snap_junction_region(raw)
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


	# Exact center-node snapping follows junction-region snapping; a small core around the center stays reserved for it.
	if settings.snap_node:
		var n := _find_snap_node_ray(ray_origin, ray_dir, raw.y)
		if n != null:
			return {
				"point": n.position,
				"kind": "node",
				"t_segment": null,
				"target_node": n,
				"target_segment": null,
				"bake_dist": -1.0,
				"guide_dir": null,
			}

	# Road/lane targets are checked after junction regions. Disable Junction area
	# in the snap toolbar when an approach segment must be split inside its patch.
	if settings.snap_lane:
		var l: Variant = RoadOps.find_lane_under_point(raw)
		if l != null:
			var seg: RoadSegment = l["segment"]
			var p: Vector3 = l["point"]
			if _point_is_away_from_segment_endpoints(seg, p):
				return {
					"point": p, "kind": "lane", "t_segment": seg,
					"target_node": null, "target_segment": seg,
					"bake_dist": -1.0, "guide_dir": null,
				}

	if settings.snap_segment:
		var s: Variant = RoadOps.find_segment_under_point(raw)
		if s != null:
			var seg: RoadSegment = s["segment"]
			var p: Vector3 = s["point"]
			if _point_is_away_from_segment_endpoints(seg, p):
				return {
					"point": p, "kind": "segment", "t_segment": seg,
					"target_node": null, "target_segment": seg,
					"bake_dist": float(s.get("bake_dist", -1.0)),
					"guide_dir": null,
				}


	if settings.snap_guide and road_type != null:
		var gp: Variant = _try_guide_snap(raw, road_type.lane_width, settings.snap_length)
		if gp != null:
			var g: Dictionary = gp
			return {
				"point": g["point"], "kind": "guide", "t_segment": null,
				"target_node": null, "target_segment": null,
				"bake_dist": -1.0, "guide_dir": g["dir"],
			}

	return {
		"point": raw, "kind": "free", "t_segment": null,
		"target_node": null, "target_segment": null,
		"bake_dist": -1.0, "guide_dir": null,
	}

static func _point_is_away_from_segment_endpoints(seg: RoadSegment, point: Vector3) -> bool:
	if seg == null:
		return false
	return point.distance_to(seg.get_endpoint_position(true)) > 1.0 \
		and point.distance_to(seg.get_endpoint_position(false)) > 1.0

static func _find_snap_node_ray(origin: Vector3, dir: Vector3, reference_height: float) -> RoadNode:
	var best: RoadNode = null
	var best_d: float = 5.0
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

static func _find_snap_junction_region(raw: Vector3) -> RoadNode:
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
		var center_distance: float = Vector2(node.position.x - raw.x, node.position.z - raw.z).length()
		# Keep the exact logical center distinct from the offset-port area.
		if center_distance < NODE_CENTER_CORE_RADIUS:
			continue
		if not JunctionMesh.contains_xz(node, raw_xz, 0.25):
			continue
		center_distance *= center_distance
		if center_distance < best_center_distance:
			best_center_distance = center_distance
			best = node
	return best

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
