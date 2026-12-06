class_name RoadOps
extends RefCounted

static func find_crossings(start: Vector3, end: Vector3) -> Array:
	var result: Array = []
	var a_start := Vector2(start.x, start.z)
	var a_end := Vector2(end.x, end.z)

	for seg in RoadGraph.segments:
		if seg.start_node == null or seg.end_node == null:
			continue
		var b_start3: Vector3 = seg.start_node.position
		var b_end3: Vector3 = seg.end_node.position

		if _near(b_start3, start) or _near(b_start3, end):
			continue
		if _near(b_end3, start) or _near(b_end3, end):
			continue

		var b_start := Vector2(b_start3.x, b_start3.z)
		var b_end := Vector2(b_end3.x, b_end3.z)

		var hit_raw: Variant = _seg_intersect_2d(a_start, a_end, b_start, b_end)
		if hit_raw == null:
			continue
		var hp: Vector2 = hit_raw
		var p3 := Vector3(hp.x, 0.0, hp.y)
		result.append({
			"point": p3,
			"segment": seg,
			"distance": a_start.distance_to(hp),
		})

	result.sort_custom(func(a, b): return a["distance"] < b["distance"])
	return result

static func find_segment_under_point(pos: Vector3) -> Variant:
	var best_dist := INF
	var best: Variant = null
	for seg in RoadGraph.segments:
		if seg.start_node == null or seg.end_node == null or seg.road_type == null: continue
		var a := seg.start_node.position
		var b := seg.end_node.position
		if absf(a.y - pos.y) > 0.5 or absf(b.y - pos.y) > 0.5: continue
		
		var res := _get_closest_point_on_curve(pos, seg.curve, seg.curve.get_baked_length())
		var flat_dist: float = res["dist"]
		var half_w: float = seg.road_type.total_width() * 0.5
		
		if flat_dist <= half_w and flat_dist < best_dist:
			best_dist = flat_dist
			best = { "segment": seg, "point": res["point"], "bake_dist": res["bake"] }
	return best

static func find_nearest_segment(pos: Vector3, radius: float) -> Variant:
	var best: Variant = null
	var best_dist := radius
	for seg in RoadGraph.segments:
		if seg.start_node == null or seg.end_node == null or seg.road_type == null: continue
		var a := seg.start_node.position
		var b := seg.end_node.position
		if absf(a.y - pos.y) > 0.5 or absf(b.y - pos.y) > 0.5: continue
		
		var res := _get_closest_point_on_curve(pos, seg.curve, seg.curve.get_baked_length())
		var d: float = res["dist"]
		if d < best_dist:
			best_dist = d
			best = { "segment": seg, "point": res["point"], "distance": d, "bake_dist": res["bake"] }
	return best

static func find_lane_under_point(pos: Vector3) -> Variant:
	var best_dist := INF
	var best: Variant = null
	for lane in LaneGraph.lanes:
		if lane.length < 0.1:
			continue
		var res := _get_closest_point_on_curve(pos, lane.curve, lane.length)
		var dist: float = res["dist"]
		var half_w := lane.segment.road_type.lane_width * 0.5
		if dist <= half_w and dist < best_dist:
			best_dist = dist
			best = { "lane": lane, "segment": lane.segment, "point": res["point"] }
	return best

static func is_placement_valid(
		start: Vector3, end: Vector3,
		new_curve: Curve3D,
		new_half_width: float,
		t_segments: Array,
		sharing_nodes: Array) -> bool:
	if start.distance_to(end) < 0.5:
		return false
		
	# Check Grade (slope)
	var dist_xz := Vector2(end.x - start.x, end.z - start.z).length()
	var dy := absf(end.y - start.y)
	if dist_xz > 0.1:
		var grade := dy / dist_xz
		if grade > 0.25: # Max 25% grade
			return false
	
	var new_length := new_curve.get_baked_length()
	var new_steps := maxi(2, int(new_length / 5.0))
	# Only nodes at the actual proposed endpoints define local junction envelopes.
	# t_segments may reference a long road whose far endpoint is nowhere near the
	# new connection, so those distant nodes must not create extra exemptions.
	var local_junction_centers: Array[Vector3] = []
	for shared_node in sharing_nodes:
		if shared_node == null:
			continue
		if shared_node.position.distance_to(start) <= RoadGraph.SNAP_RADIUS or shared_node.position.distance_to(end) <= RoadGraph.SNAP_RADIUS:
			local_junction_centers.append(shared_node.position)
	
	for seg in RoadGraph.segments:
		if seg == null or seg.start_node == null or seg.end_node == null or seg.curve == null or seg.road_type == null:
			continue
		if seg in t_segments: continue
		# Keep connected roads in the collision pass. Their overlap at the node
		# is handled by the small local-junction exemption below; skipping the
		# entire segment here would also hide unrelated crossings farther away.
		
		var b_hw: float = seg.road_type.total_width() * 0.5
		var length := seg.curve.get_baked_length()
		var steps := maxi(2, int(length / 5.0))
		var combined_half_width: float = new_half_width + b_hw - 0.01
		
		for i in range(new_steps):
			var a0 := new_curve.sample_baked((float(i)/new_steps) * new_length)
			var a1 := new_curve.sample_baked((float(i+1)/new_steps) * new_length)
			
			for j in range(steps):
				var b0 := seg.curve.sample_baked((float(j)/steps) * length)
				var b1 := seg.curve.sample_baked((float(j+1)/steps) * length)
				var closest: Dictionary = _seg_seg_closest_points_2d(a0, a1, b0, b1)
				if float(closest["distance"]) >= combined_half_width:
					continue
				
				var height_a: float = lerpf(a0.y, a1.y, float(closest["t_a"]))
				var height_b: float = lerpf(b0.y, b1.y, float(closest["t_b"]))
				if absf(height_a - height_b) >= 5.0:
					continue

				# A nearby waypoint can put the end of another approach inside the
				# footprint of this junction. Treat only the local overlap as part of
				# the same junction region; collisions farther along either road still
				# invalidate placement.
				if _overlap_inside_local_junction(seg, closest, local_junction_centers, new_half_width, b_hw, height_a, height_b):
					continue
				return false
	return true


static func _overlap_inside_local_junction(
		seg: RoadSegment,
		closest: Dictionary,
		junction_centers: Array[Vector3],
		new_half_width: float,
		existing_half_width: float,
		height_a: float,
		height_b: float) -> bool:
	if junction_centers.is_empty():
		return false
	# Both road half-widths contribute to the shared junction footprint.
	var radius: float = new_half_width + existing_half_width + 1.0
	var endpoint_near_center: bool = false
	for center in junction_centers:
		# Only merge geometry belonging to the same elevation layer. A nearby
		# overpass must still respect the normal vertical-clearance rule.
		if absf(height_a - center.y) > 1.5 or absf(height_b - center.y) > 1.5:
			continue
		var center_xz := Vector2(center.x, center.z)
		endpoint_near_center = false
		if seg.start_node != null and seg.start_node.position.distance_to(center) <= radius:
			endpoint_near_center = true
		if seg.end_node != null and seg.end_node.position.distance_to(center) <= radius:
			endpoint_near_center = true
		if not endpoint_near_center:
			continue
		var point_a: Vector2 = closest["point_a"]
		var point_b: Vector2 = closest["point_b"]
		if point_a.distance_to(center_xz) <= radius and point_b.distance_to(center_xz) <= radius:
			return true
	return false


static func _seg_seg_closest_points_2d(a0: Vector3, a1: Vector3, b0: Vector3, b1: Vector3) -> Dictionary:
	var a0_xz := Vector2(a0.x, a0.z)
	var a1_xz := Vector2(a1.x, a1.z)
	var b0_xz := Vector2(b0.x, b0.z)
	var b1_xz := Vector2(b1.x, b1.z)
	var best_t_a: float = 0.0
	var best_t_b: float = 0.0
	var intersection: Variant = _seg_intersect_2d(a0_xz, a1_xz, b0_xz, b1_xz)
	if intersection != null:
		var intersection_point: Vector2 = intersection
		best_t_a = _point_segment_parameter_2d(intersection_point, a0_xz, a1_xz)
		best_t_b = _point_segment_parameter_2d(intersection_point, b0_xz, b1_xz)
	else:
		var candidates: Array[Vector2] = [
			Vector2(0.0, _point_segment_parameter_2d(a0_xz, b0_xz, b1_xz)),
			Vector2(1.0, _point_segment_parameter_2d(a1_xz, b0_xz, b1_xz)),
			Vector2(_point_segment_parameter_2d(b0_xz, a0_xz, a1_xz), 0.0),
			Vector2(_point_segment_parameter_2d(b1_xz, a0_xz, a1_xz), 1.0),
		]
		var best_distance_squared: float = INF
		for candidate in candidates:
			var point_a: Vector2 = a0_xz.lerp(a1_xz, candidate.x)
			var point_b: Vector2 = b0_xz.lerp(b1_xz, candidate.y)
			var distance_squared: float = point_a.distance_squared_to(point_b)
			if distance_squared < best_distance_squared:
				best_distance_squared = distance_squared
				best_t_a = candidate.x
				best_t_b = candidate.y
	var closest_a: Vector2 = a0_xz.lerp(a1_xz, best_t_a)
	var closest_b: Vector2 = b0_xz.lerp(b1_xz, best_t_b)
	return {
		"distance": closest_a.distance_to(closest_b),
		"point_a": closest_a,
		"point_b": closest_b,
		"t_a": best_t_a,
		"t_b": best_t_b,
	}


static func _point_segment_parameter_2d(point: Vector2, start: Vector2, end: Vector2) -> float:
	var direction: Vector2 = end - start
	var length_squared: float = direction.length_squared()
	if length_squared < 0.000001:
		return 0.0
	return clampf((point - start).dot(direction) / length_squared, 0.0, 1.0)

static func _get_closest_point_on_curve(p: Vector3, curve: Curve3D, length: float) -> Dictionary:
	var samples := 16
	var best_d2 := INF
	var best_t := 0.0
	for i in range(samples + 1):
		var t := float(i) / float(samples)
		var q := curve.sample_baked(t * length)
		var d2 := Vector2(q.x - p.x, q.z - p.z).length_squared()
		if d2 < best_d2:
			best_d2 = d2
			best_t = t
	var step := 1.0 / float(samples)
	var lo := maxf(best_t - step, 0.0)
	var hi := minf(best_t + step, 1.0)
	for _i in range(8):
		var m1 := lerpf(lo, hi, 1.0 / 3.0)
		var m2 := lerpf(lo, hi, 2.0 / 3.0)
		var p1 := curve.sample_baked(m1 * length)
		var p2 := curve.sample_baked(m2 * length)
		var d1 := Vector2(p1.x - p.x, p1.z - p.z).length_squared()
		var d2 := Vector2(p2.x - p.x, p2.z - p.z).length_squared()
		if d1 < d2: hi = m2
		else: lo = m1
	var final_t := (lo + hi) * 0.5
	var final_p := curve.sample_baked(final_t * length)
	return { "point": final_p, "dist": sqrt(best_d2), "bake": final_t * length }

static func _seg_seg_min_dist_2d(a0: Vector2, a1: Vector2, b0: Vector2, b1: Vector2) -> float:
	if _seg_intersect_2d(a0, a1, b0, b1) != null:
		return 0.0
	var d1 := _point_seg_dist_2d(a0, b0, b1)
	var d2 := _point_seg_dist_2d(a1, b0, b1)
	var d3 := _point_seg_dist_2d(b0, a0, a1)
	var d4 := _point_seg_dist_2d(b1, a0, a1)
	return min(min(d1, d2), min(d3, d4))

static func _point_seg_dist_2d(p: Vector2, a: Vector2, b: Vector2) -> float:
	var ab := b - a
	var len_sq := ab.length_squared()
	if len_sq < 0.0001:
		return p.distance_to(a)
	var t := clampf((p - a).dot(ab) / len_sq, 0.0, 1.0)
	return p.distance_to(a + ab * t)

static func _near(a: Vector3, b: Vector3, eps: float = 0.01) -> bool:
	return a.distance_to(b) < eps

static func _seg_intersect_2d(p1: Vector2, p2: Vector2, p3: Vector2, p4: Vector2) -> Variant:
	var d1 := p2 - p1
	var d2 := p4 - p3
	var denom := d1.x * d2.y - d1.y * d2.x
	if absf(denom) < 0.0001:
		return null
	var diff := p3 - p1
	var t := (diff.x * d2.y - diff.y * d2.x) / denom
	var u := (diff.x * d1.y - diff.y * d1.x) / denom
	if t < 0.0 or t > 1.0 or u < 0.0 or u > 1.0:
		return null
	return p1 + d1 * t
