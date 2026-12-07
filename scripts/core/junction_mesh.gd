class_name JunctionMesh
extends RefCounted

const JUNCTION_LIFT: float = 0.05
const EXPAND: float = 0.15

# Returns the same expanded XZ footprint used by the visible junction patch.
# Keeping this in one place lets snapping and collision validation use the
# actual junction geometry instead of guessing from RoadNode.position.
static func get_footprint(node: RoadNode) -> Array[Vector3]:
	if node == null or node.segment_ends.size() < 2:
		return []

	var cache_signature: String = _footprint_signature(node)
	if node._junction_footprint_cache_signature == cache_signature:
		return node._junction_footprint_cache.duplicate()

	var points: Array[Vector3] = []
	for entry in node.segment_ends:
		var seg: RoadSegment = entry["segment"]
		if not is_instance_valid(seg) or seg.road_type == null:
			continue
		if seg.curve == null or seg.curve.point_count < 2:
			continue

		var is_start: bool = bool(entry["is_start"])
		var curve_length: float = seg.curve.get_baked_length()
		if curve_length < 0.1:
			continue

		var half_width: float = seg.road_type.total_width() * 0.5
		var inset: float = seg.get_visual_inset_distance(is_start)
		var endpoint_distance: float = 0.0 if is_start else curve_length
		var trimmed_distance: float = inset if is_start else curve_length - inset
		var endpoint_section: Dictionary = RoadMesh.sample_cross_section(
			seg.curve, endpoint_distance, half_width)
		var trimmed_section: Dictionary = RoadMesh.sample_cross_section(
			seg.curve, trimmed_distance, half_width)
		points.append(endpoint_section["left"])
		points.append(endpoint_section["right"])
		points.append(trimmed_section["left"])
		points.append(trimmed_section["right"])

	if points.size() < 3:
		_cache_footprint(node, cache_signature, [])
		return []

	var unique: Array[Vector3] = []
	for p in points:
		var duplicate: bool = false
		for q in unique:
			if p.distance_to(q) < 0.01:
				duplicate = true
				break
		if not duplicate:
			unique.append(p)

	if unique.size() < 3:
		_cache_footprint(node, cache_signature, [])
		return []

	var hull: Array[Vector3] = _convex_hull_xz(unique)
	if hull.size() < 3:
		_cache_footprint(node, cache_signature, [])
		return []

	var centroid := Vector3.ZERO
	for p in hull:
		centroid += p
	centroid /= float(hull.size())

	var expanded: Array[Vector3] = []
	for p in hull:
		var d := p - centroid
		d.y = 0.0
		if d.length_squared() > 0.0001:
			d = d.normalized()
		expanded.append(p + d * EXPAND)
	_cache_footprint(node, cache_signature, expanded)
	return expanded


static func _cache_footprint(node: RoadNode, signature: String, footprint: Array[Vector3]) -> void:
	node._junction_footprint_cache_signature = signature
	node._junction_footprint_cache = footprint.duplicate()
	var xz := PackedVector2Array()
	for point in footprint:
		xz.append(Vector2(point.x, point.z))
	node._junction_footprint_xz_cache = xz


static func _footprint_signature(node: RoadNode) -> String:
	var parts: Array[String] = []
	for entry in node.segment_ends:
		var connection: Dictionary = entry
		var segment_value: Variant = connection.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		if segment.curve == null or segment.road_type == null:
			continue
		var is_start: bool = bool(connection.get("is_start", false))
		var port: Vector3 = segment.get_endpoint_position(is_start)
		var tangent: Vector3 = segment.get_endpoint_outward_tangent(is_start)
		var inset: float = segment.get_visual_inset_distance(is_start)
		var curve_length: float = segment.curve.get_baked_length()
		var boundary_distance: float = inset if is_start else curve_length - inset
		var boundary_center: Vector3 = segment.curve.sample_baked(boundary_distance)
		parts.append("%d:%s:%.3f,%.3f,%.3f:%.3f,%.3f:%.3f:%.3f:%.3f:%.3f,%.3f,%.3f" % [
			segment.get_instance_id(), "S" if is_start else "E",
			port.x, port.y, port.z, tangent.x, tangent.z,
			segment.road_type.total_width(), inset, curve_length,
			boundary_center.x, boundary_center.y, boundary_center.z,
		])
	parts.sort()
	return "|".join(parts)

static func get_footprint_xz(node: RoadNode) -> PackedVector2Array:
	if node == null:
		return PackedVector2Array()
	get_footprint(node)
	return node._junction_footprint_xz_cache.duplicate()

static func contains_xz(node: RoadNode, point: Vector2, edge_tolerance: float = 0.2) -> bool:
	var polygon: PackedVector2Array = get_footprint_xz(node)
	if polygon.size() < 3:
		return false
	if Geometry2D.is_point_in_polygon(point, polygon):
		return true
	for i in range(polygon.size()):
		var a: Vector2 = polygon[i]
		var b: Vector2 = polygon[(i + 1) % polygon.size()]
		var closest: Vector2 = Geometry2D.get_closest_point_to_segment(point, a, b)
		if closest.distance_to(point) <= edge_tolerance:
			return true
	return false


static func distance_to_footprint_xz(node: RoadNode, point: Vector2) -> float:
	var polygon: PackedVector2Array = get_footprint_xz(node)
	if polygon.size() < 3:
		return INF
	if Geometry2D.is_point_in_polygon(point, polygon):
		return 0.0
	var best_distance: float = INF
	for i in range(polygon.size()):
		var closest: Vector2 = Geometry2D.get_closest_point_to_segment(
			point, polygon[i], polygon[(i + 1) % polygon.size()])
		best_distance = minf(best_distance, closest.distance_to(point))
	return best_distance

static func build(node: RoadNode) -> ArrayMesh:
	var hull: Array[Vector3] = get_footprint(node)
	if hull.size() < 3:
		return null

	var centroid := Vector3.ZERO
	for p in hull:
		centroid += p
	centroid /= float(hull.size())
	centroid.y = hull[0].y + JUNCTION_LIFT

	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in hull.size():
		var j := (i + 1) % hull.size()
		var a: Vector3 = hull[i]
		var b: Vector3 = hull[j]
		a.y += JUNCTION_LIFT
		b.y += JUNCTION_LIFT
		_vert(st, centroid, Vector2(0.5, 0.5))
		_vert(st, a, Vector2(0.0, 0.0))
		_vert(st, b, Vector2(1.0, 0.0))
	return st.commit()

static func _vert(st: SurfaceTool, p: Vector3, uv: Vector2) -> void:
	st.set_normal(Vector3.UP)
	st.set_uv(uv)
	st.add_vertex(p)

static func _convex_hull_xz(points: Array[Vector3]) -> Array[Vector3]:
	var pts := points.duplicate()
	pts.sort_custom(func(a: Vector3, b: Vector3) -> bool:
		if absf(a.x - b.x) < 0.0001:
			return a.z < b.z
		return a.x < b.x)

	if pts.size() < 3:
		return pts

	var lower: Array[Vector3] = []
	for p in pts:
		while lower.size() >= 2 and _cross(lower[-2], lower[-1], p) <= 0.0:
			lower.pop_back()
		lower.append(p)

	var upper: Array[Vector3] = []
	for i in range(pts.size() - 1, -1, -1):
		var p: Vector3 = pts[i]
		while upper.size() >= 2 and _cross(upper[-2], upper[-1], p) <= 0.0:
			upper.pop_back()
		upper.append(p)

	lower.pop_back()
	upper.pop_back()
	var result: Array[Vector3] = []
	result.append_array(lower)
	result.append_array(upper)
	return result

static func _cross(o: Vector3, a: Vector3, b: Vector3) -> float:
	return (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x)
