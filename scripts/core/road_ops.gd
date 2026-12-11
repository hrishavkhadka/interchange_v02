class_name RoadOps
extends RefCounted

const MIN_OVERLAP_AREA: float = 0.02
const GRADE_SEPARATION_CLEARANCE: float = 5.0
const JUNCTION_OVERLAP_AREA_FACTOR: float = 8.0
const JUNCTION_OVERLAP_LENGTH_FACTOR: float = 8.0

static var last_placement_rejection_reason: String = ""

const SPATIAL_INDEX_CELL_SIZE: float = 32.0
const JUNCTION_LANE_SNAP_CAPTURE_FACTOR: float = 1.65
const JUNCTION_LANE_APPROACH_CAPTURE_FACTOR: float = 1.50
const JUNCTION_LANE_APPROACH_NODE_SEARCH_RADIUS: float = 88.0
const JUNCTION_LANE_PATCH_TOLERANCE: float = 3.0
const JUNCTION_LANE_CURVE_PATCH_TOLERANCE: float = 1.25
const JUNCTION_LANE_APPROACH_MAX_EXTENT: float = 80.0
static var _spatial_index_valid: bool = false
static var _segment_spatial_grid: Dictionary = {}
static var _lane_spatial_grid: Dictionary = {}
static var _arc_spatial_grid: Dictionary = {}
static var _node_spatial_grid: Dictionary = {}
# Lane curves are trimmed back from junctions for simulation. For editor
# snapping, retain their full, untrimmed source geometry at each endpoint node.
# These cached curves preserve bends through the junction footprint; extending a
# trimmed lane's last tangent as a straight ray loses that curvature.
static var _lane_approach_curves_by_node: Dictionary = {}


static func invalidate_spatial_index() -> void:
	_spatial_index_valid = false
	_segment_spatial_grid.clear()
	_lane_spatial_grid.clear()
	_arc_spatial_grid.clear()
	_node_spatial_grid.clear()
	_lane_approach_curves_by_node.clear()


# Rebuilt once after LaneGraph has rebuilt its lanes/arcs. Cursor queries then
# visit only items in nearby 32 m cells instead of scanning the complete graph.
static func rebuild_spatial_index() -> void:
	invalidate_spatial_index()
	for segment in RoadGraph.segments:
		if not is_instance_valid(segment) or segment.curve == null or segment.road_type == null:
			continue
		var half_width: float = segment.road_type.total_width() * 0.5
		_insert_spatial_item(_segment_spatial_grid, segment, segment.get_cached_bounds_xz(half_width))
	for lane in LaneGraph.lanes:
		if lane == null or lane.curve == null or lane.segment == null or lane.segment.road_type == null:
			continue
		var lane_capture: float = lane.segment.road_type.lane_width
		_insert_spatial_item(_lane_spatial_grid, lane, lane.bounds_xz.grow(lane_capture))
		var full_lane_curve: Curve3D = LaneBuilder.build_lane_curve(
			lane.segment.curve, lane.segment.road_type,
			lane.lane_index, lane.direction, 0.0, 0.0)
		if full_lane_curve == null:
			continue
		var full_lane_length: float = full_lane_curve.get_baked_length()
		if full_lane_length < 0.1:
			continue
		var approach_record: Dictionary = {
			"lane": lane,
			"curve": full_lane_curve,
			"length": full_lane_length,
		}
		for endpoint_node in [lane.from_node, lane.to_node]:
			if endpoint_node == null:
				continue
			var endpoint_id: int = endpoint_node.get_instance_id()
			if not _lane_approach_curves_by_node.has(endpoint_id):
				_lane_approach_curves_by_node[endpoint_id] = []
			_lane_approach_curves_by_node[endpoint_id].append(approach_record)
	for arc in LaneGraph.arcs:
		if arc == null or arc.curve == null or arc.from_lane == null or arc.from_lane.segment == null:
			continue
		var road_type: RoadType = arc.from_lane.segment.road_type
		var arc_capture: float = road_type.lane_width * JUNCTION_LANE_SNAP_CAPTURE_FACTOR if road_type != null else 1.5
		_insert_spatial_item(_arc_spatial_grid, arc, arc.bounds_xz.grow(arc_capture))
	for node in RoadGraph.nodes:
		if node != null:
			var point := Vector2(node.position.x, node.position.z)
			_insert_spatial_item(_node_spatial_grid, node, Rect2(point, Vector2.ZERO))
	_spatial_index_valid = true


static func _ensure_spatial_index() -> void:
	if not _spatial_index_valid:
		rebuild_spatial_index()


static func _insert_spatial_item(grid: Dictionary, item: Variant, bounds: Rect2) -> void:
	var min_x: int = floori(bounds.position.x / SPATIAL_INDEX_CELL_SIZE)
	var min_z: int = floori(bounds.position.y / SPATIAL_INDEX_CELL_SIZE)
	var max_x: int = floori((bounds.position.x + bounds.size.x) / SPATIAL_INDEX_CELL_SIZE)
	var max_z: int = floori((bounds.position.y + bounds.size.y) / SPATIAL_INDEX_CELL_SIZE)
	for cell_x in range(min_x, max_x + 1):
		for cell_z in range(min_z, max_z + 1):
			var key := Vector2i(cell_x, cell_z)
			if not grid.has(key):
				grid[key] = []
			grid[key].append(item)


static func _query_spatial_grid(grid: Dictionary, bounds: Rect2) -> Array:
	var result: Array = []
	var seen: Dictionary = {}
	var min_x: int = floori(bounds.position.x / SPATIAL_INDEX_CELL_SIZE)
	var min_z: int = floori(bounds.position.y / SPATIAL_INDEX_CELL_SIZE)
	var max_x: int = floori((bounds.position.x + bounds.size.x) / SPATIAL_INDEX_CELL_SIZE)
	var max_z: int = floori((bounds.position.y + bounds.size.y) / SPATIAL_INDEX_CELL_SIZE)
	for cell_x in range(min_x, max_x + 1):
		for cell_z in range(min_z, max_z + 1):
			var key := Vector2i(cell_x, cell_z)
			if not grid.has(key):
				continue
			for item in grid[key]:
				if not is_instance_valid(item):
					continue
				var instance_id: int = item.get_instance_id()
				if seen.has(instance_id):
					continue
				seen[instance_id] = true
				result.append(item)
	return result


static func query_segments_in_bounds(bounds: Rect2) -> Array:
	_ensure_spatial_index()
	return _query_spatial_grid(_segment_spatial_grid, bounds)


static func query_lanes_near_point(point: Vector2, radius: float = 0.0) -> Array:
	_ensure_spatial_index()
	return _query_spatial_grid(_lane_spatial_grid, Rect2(point, Vector2.ZERO).grow(maxf(0.0, radius)))


static func query_arcs_near_point(point: Vector2, radius: float = 0.0) -> Array:
	_ensure_spatial_index()
	return _query_spatial_grid(_arc_spatial_grid, Rect2(point, Vector2.ZERO).grow(maxf(0.0, radius)))


static func query_nodes_in_bounds(bounds: Rect2) -> Array:
	_ensure_spatial_index()
	return _query_spatial_grid(_node_spatial_grid, bounds)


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
	for seg in query_segments_in_bounds(Rect2(Vector2(pos.x, pos.z), Vector2.ZERO).grow(5.0)):
		if seg.start_node == null or seg.end_node == null or seg.road_type == null or seg.curve == null: continue
		var centerline_snap_radius: float = minf(
			seg.road_type.total_width() * 0.5, maxf(2.25, seg.road_type.lane_width * 1.35))
		if not seg.get_cached_bounds_xz(centerline_snap_radius).has_point(Vector2(pos.x, pos.z)):
			continue
		# Find the closest XZ point first, then apply the height tolerance. A 3D
		# closest-offset query can choose the wrong road when two grade-separated
		# curves overlap in plan view.
		var closest: Dictionary = _get_closest_point_on_curve(pos, seg.curve, seg.curve.get_baked_length())
		var bake_dist: float = float(closest["bake"])
		var closest_point: Vector3 = closest["point"]
		var flat_dist: float = float(closest["dist"])
		if absf(closest_point.y - pos.y) > 1.5: continue
		# This target captures the road centreline rather than the full road
		# footprint. Its radius is slightly stronger than a lane's tie region;
		# SnapResolver still prefers a lane when the cursor is meaningfully closer
		# to that lane's own centreline.
		if flat_dist <= centerline_snap_radius and flat_dist < best_dist:
			best_dist = flat_dist
			best = { "segment": seg, "point": closest_point, "bake_dist": bake_dist, "dist": flat_dist }
	return best

static func find_nearest_segment(pos: Vector3, radius: float) -> Variant:
	var best: Variant = null
	var best_dist := radius
	for seg in query_segments_in_bounds(Rect2(Vector2(pos.x, pos.z), Vector2.ZERO).grow(radius + 1.0)):
		if seg.start_node == null or seg.end_node == null or seg.road_type == null: continue
		var res := _get_closest_point_on_curve(pos, seg.curve, seg.curve.get_baked_length())
		var d: float = res["dist"]
		var closest_point: Vector3 = res["point"]
		if absf(closest_point.y - pos.y) > 1.5: continue
		if d < best_dist:
			best_dist = d
			best = { "segment": seg, "point": res["point"], "distance": d, "bake_dist": res["bake"] }
	return best

static func find_lane_under_point(pos: Vector3) -> Variant:
	var best_dist := INF
	var best: Variant = null
	for lane in query_lanes_near_point(Vector2(pos.x, pos.z)):
		if lane.length < 0.1 or lane.curve == null or lane.segment == null or lane.segment.road_type == null:
			continue
		# Lane curves are rebuilt only when the graph changes. Their cached AABBs
		# reject almost every distant lane before invoking Curve3D's closest query.
		var lane_capture: float = lane.segment.road_type.lane_width * 1.0
		if not lane.bounds_xz.grow(lane_capture).has_point(Vector2(pos.x, pos.z)):
			continue
		var closest: Dictionary = _get_closest_point_on_curve(pos, lane.curve, lane.length)
		var bake_dist: float = float(closest["bake"])
		var closest_point: Vector3 = closest["point"]
		var dist: float = float(closest["dist"])
		if absf(closest_point.y - pos.y) > 1.5: continue
		# No waypoint or endpoint dead-zone is applied: lane curves are eligible
		# right up to their actual baked endpoints. The finite lateral capture
		# radius only controls how close the cursor must be to a lane centreline.
		if dist <= lane_capture and dist < best_dist:
			best_dist = dist
			best = { "lane": lane, "segment": lane.segment, "point": closest_point,
				"bake_dist": bake_dist, "dist": dist }
	return best


static func find_junction_lane_under_point(pos: Vector3) -> Variant:
	var best_distance: float = INF
	var best: Variant = null
	for arc in query_arcs_near_point(Vector2(pos.x, pos.z)):
		if arc == null or arc.curve == null or arc.length < 0.1:
			continue
		if arc.node == null or arc.from_lane == null or arc.from_lane.segment == null:
			continue
		# Disabled arcs are still real candidate lane-connection centerlines (they
		# are shown dashed in the lane overlay), so they remain valid snap targets.
		var road_type: RoadType = arc.from_lane.segment.road_type
		var capture: float = road_type.lane_width * JUNCTION_LANE_SNAP_CAPTURE_FACTOR if road_type != null else 1.5
		if not arc.bounds_xz.grow(capture).has_point(Vector2(pos.x, pos.z)):
			continue
		var closest: Dictionary = _get_closest_point_on_curve(pos, arc.curve, arc.length)
		var bake_dist: float = float(closest["bake"])
		var closest_point: Vector3 = closest["point"]
		if absf(closest_point.y - pos.y) > 1.5:
			continue
		var distance: float = float(closest["dist"])
		if distance <= capture and distance < best_distance:
			best_distance = distance
			best = {"arc": arc, "point": closest_point, "dist": distance, "bake_dist": bake_dist}
	return best


# The drivable lane curves stop at the calculated junction boundary. Their
# geometric continuation into the junction is nevertheless a useful snap
# target: it lets the builder acquire an approach lane without forcing the
# cursor onto a turn connector or back onto the trimmed boundary endpoint.
# Real LaneArc curves remain separate candidates and win whenever closer.
static func find_junction_lane_approach_under_point(pos: Vector3) -> Variant:
	var best_distance: float = INF
	var best: Variant = null
	var raw_xz := Vector2(pos.x, pos.z)
	var node_search_radius: float = JUNCTION_LANE_APPROACH_NODE_SEARCH_RADIUS
	var node_bounds := Rect2(
		raw_xz - Vector2.ONE * node_search_radius,
		Vector2.ONE * node_search_radius * 2.0)
	for node in query_nodes_in_bounds(node_bounds):
		if node == null or node.segment_ends.size() < 2 \
				or node.is_pure_waypoint() or node.is_pass_through():
			continue
		if JunctionMesh.distance_to_footprint_xz(node, raw_xz) > JUNCTION_LANE_PATCH_TOLERANCE:
			continue
		var approach_records: Array = _lane_approach_curves_by_node.get(node.get_instance_id(), [])
		for record_value in approach_records:
			if not (record_value is Dictionary):
				continue
			var record: Dictionary = record_value
			var lane_value: Variant = record.get("lane")
			var curve_value: Variant = record.get("curve")
			if not (lane_value is Lane) or not (curve_value is Curve3D):
				continue
			var lane: Lane = lane_value
			var full_curve: Curve3D = curve_value
			if lane.segment == null or lane.segment.road_type == null:
				continue
			var full_length: float = float(record.get("length", 0.0))
			if full_length < 0.1:
				continue
			# The untrimmed lane is directed from lane.from_node to lane.to_node.
			# Limit the search to the portion near this junction endpoint, so a
			# curved road that happens to loop back through the patch cannot snap
			# to a distant part of itself.
			var at_lane_start: bool = lane.from_node == node
			var closest: Dictionary = _get_closest_point_on_curve(pos, full_curve, full_length)
			var bake_distance: float = float(closest.get("bake", -1.0))
			if bake_distance < 0.0:
				continue
			var distance_from_node: float = bake_distance if at_lane_start else full_length - bake_distance
			if distance_from_node > JUNCTION_LANE_APPROACH_MAX_EXTENT:
				continue
			var closest_point: Vector3 = closest["point"]
			if absf(closest_point.y - pos.y) > 1.5:
				continue
			# Only the actual portion of the full lane passing through the junction
			# footprint is eligible. This avoids snapping to a nearby approach that
			# runs outside the junction while still covering the whole curved lane
			# between its trimmed simulation endpoint and its physical road port.
			if JunctionMesh.distance_to_footprint_xz(
					node, Vector2(closest_point.x, closest_point.z)) > JUNCTION_LANE_CURVE_PATCH_TOLERANCE:
				continue
			var distance: float = float(closest.get("dist", INF))
			var road_type: RoadType = lane.segment.road_type
			var capture: float = road_type.lane_width * JUNCTION_LANE_APPROACH_CAPTURE_FACTOR
			if distance > capture or distance >= best_distance:
				continue
			best_distance = distance
			best = {
				"node": node,
				"lane": lane,
				"point": closest_point,
				"dist": distance,
			}
	return best

static func is_placement_valid(
		start: Vector3, end: Vector3,
		new_curve: Curve3D,
		new_half_width: float,
		target_segments: Array,
		connection_targets: Array,
		new_road_type: RoadType = null) -> bool:
	last_placement_rejection_reason = ""
	if start.distance_to(end) < 0.5:
		last_placement_rejection_reason = "road is shorter than 0.5 m"
		return false
	if new_curve == null:
		last_placement_rejection_reason = "candidate curve is missing"
		return false

	# Preserve the project's existing maximum-grade rule.
	var dist_xz := Vector2(end.x - start.x, end.z - start.z).length()
	var dy := absf(end.y - start.y)
	if dist_xz > 0.1 and dy / dist_xz > 0.25:
		last_placement_rejection_reason = "grade exceeds 25%"
		return false

	var new_footprint: PackedVector2Array = _curve_footprint(new_curve, new_half_width)
	if new_footprint.size() < 4:
		last_placement_rejection_reason = "candidate road footprint could not be generated"
		return false
	var new_curve_bounds: Rect2 = _curve_bounds_xz(new_curve, new_half_width)

	for seg in query_segments_in_bounds(new_curve_bounds):
		if seg == null or seg.curve == null or seg.road_type == null:
			continue
		var existing_half_width: float = seg.road_type.total_width() * 0.5
		# Cheap baked-point bounds reject distant segments before allocating a
		# sampled footprint polygon or invoking Geometry2D intersection tests.
		var existing_bounds: Rect2 = seg.get_cached_bounds_xz(existing_half_width)
		if not new_curve_bounds.intersects(existing_bounds, true):
			continue
		var existing_footprint: PackedVector2Array = seg.get_cached_footprint_xz()
		if existing_footprint.size() < 4 or not _footprints_bounds_overlap(new_footprint, existing_footprint):
			continue

		var overlap_polygons: Array[PackedVector2Array] = Geometry2D.intersect_polygons(new_footprint, existing_footprint)
		if overlap_polygons.is_empty():
			continue

		var same_level_overlaps: Array[PackedVector2Array] = []
		var total_overlap_area: float = 0.0
		for overlap in overlap_polygons:
			var overlap_area: float = _polygon_area(overlap)
			# Ignore numerical slivers caused by two boundaries merely touching.
			if overlap_area <= MIN_OVERLAP_AREA:
				continue
			if _overlap_is_grade_separated(overlap, new_curve, seg.curve):
				continue
			same_level_overlaps.append(overlap)
			total_overlap_area += overlap_area
		if same_level_overlaps.is_empty():
			continue

		var target_allows_overlap: bool = true
		for overlap in same_level_overlaps:
			if not _overlap_allowed_by_explicit_target(
				overlap, seg, new_curve, new_half_width, existing_half_width,
				target_segments, connection_targets, total_overlap_area, new_road_type):
				target_allows_overlap = false
				break
		if not target_allows_overlap:
			last_placement_rejection_reason = "same-level overlap with segment UID %d (area %.2f m²) is not covered by the selected snap target" % [seg.uid, total_overlap_area]
			return false
	return true


# A moved segment may overlap another segment only near an actual shared
# logical node, within a width-scaled budget measured from both physical ports.
static func segments_overlap_forbidden(seg_a: RoadSegment, seg_b: RoadSegment) -> bool:
	if seg_a == null or seg_b == null or seg_a.curve == null or seg_b.curve == null:
		return false
	if seg_a.road_type == null or seg_b.road_type == null:
		return false

	var half_a: float = seg_a.road_type.total_width() * 0.5
	var half_b: float = seg_b.road_type.total_width() * 0.5
	if not seg_a.get_cached_bounds_xz(half_a).intersects(
			seg_b.get_cached_bounds_xz(half_b), true):
		return false
	var poly_a: PackedVector2Array = seg_a.get_cached_footprint_xz()
	var poly_b: PackedVector2Array = seg_b.get_cached_footprint_xz()
	if poly_a.size() < 4 or poly_b.size() < 4:
		return false
	if not _footprints_bounds_overlap(poly_a, poly_b):
		return false

	var overlaps: Array[PackedVector2Array] = Geometry2D.intersect_polygons(poly_a, poly_b)
	if overlaps.is_empty():
		return false

	var common_nodes: Array[RoadNode] = []
	for node in [seg_a.start_node, seg_a.end_node]:
		if node != null and (node == seg_b.start_node or node == seg_b.end_node):
			common_nodes.append(node)

	var same_level_overlaps: Array[PackedVector2Array] = []
	var total_overlap_area: float = 0.0
	for overlap in overlaps:
		var overlap_area: float = _polygon_area(overlap)
		if overlap_area <= MIN_OVERLAP_AREA:
			continue
		if _overlap_is_grade_separated(overlap, seg_a.curve, seg_b.curve):
			continue
		same_level_overlaps.append(overlap)
		total_overlap_area += overlap_area
	for overlap in same_level_overlaps:
		var allowed: bool = false
		for node in common_nodes:
			var a_is_start: bool = seg_a.start_node == node
			var b_is_start: bool = seg_b.start_node == node
			if _overlap_within_endpoint_budget(
				overlap, seg_a.curve, seg_b.curve, a_is_start, b_is_start,
				half_a, half_b, total_overlap_area):
				allowed = true
				break
		if not allowed:
			return true
	return false


static func _curve_footprint(curve: Curve3D, half_width: float, sample_step: float = 2.0) -> PackedVector2Array:
	var polygon := PackedVector2Array()
	if curve == null or curve.point_count < 2 or half_width <= 0.0:
		return polygon
	var length: float = curve.get_baked_length()
	if length < 0.1:
		return polygon

	var steps: int = maxi(2, int(ceil(length / maxf(0.5, sample_step))))
	var left: Array[Vector2] = []
	var right: Array[Vector2] = []
	for i in range(steps + 1):
		var distance: float = length * float(i) / float(steps)
		var before: Vector3 = curve.sample_baked(maxf(0.0, distance - 0.25))
		var after: Vector3 = curve.sample_baked(minf(length, distance + 0.25))
		var tangent := Vector2(after.x - before.x, after.z - before.z)
		if tangent.length_squared() < 0.000001:
			continue
		tangent = tangent.normalized()
		var normal := Vector2(-tangent.y, tangent.x)
		var center := Vector2(curve.sample_baked(distance).x, curve.sample_baked(distance).z)
		left.append(center + normal * half_width)
		right.append(center - normal * half_width)

	if left.size() < 2 or right.size() < 2:
		return polygon
	for point in left:
		polygon.append(point)
	for i in range(right.size() - 1, -1, -1):
		polygon.append(right[i])
	return polygon


static func _curve_bounds_xz(curve: Curve3D, padding: float = 0.0) -> Rect2:
	if curve == null:
		return Rect2()
	var baked_points: PackedVector3Array = curve.get_baked_points()
	if baked_points.is_empty():
		return Rect2()
	var min_x: float = baked_points[0].x
	var max_x: float = baked_points[0].x
	var min_z: float = baked_points[0].z
	var max_z: float = baked_points[0].z
	for point in baked_points:
		min_x = minf(min_x, point.x)
		max_x = maxf(max_x, point.x)
		min_z = minf(min_z, point.z)
		max_z = maxf(max_z, point.z)
	return Rect2(Vector2(min_x, min_z), Vector2(max_x - min_x, max_z - min_z)).grow(maxf(0.0, padding))


static func _footprints_bounds_overlap(a: PackedVector2Array, b: PackedVector2Array) -> bool:
	if a.is_empty() or b.is_empty():
		return false
	var min_a := a[0]
	var max_a := a[0]
	for point in a:
		min_a.x = minf(min_a.x, point.x)
		min_a.y = minf(min_a.y, point.y)
		max_a.x = maxf(max_a.x, point.x)
		max_a.y = maxf(max_a.y, point.y)
	var min_b := b[0]
	var max_b := b[0]
	for point in b:
		min_b.x = minf(min_b.x, point.x)
		min_b.y = minf(min_b.y, point.y)
		max_b.x = maxf(max_b.x, point.x)
		max_b.y = maxf(max_b.y, point.y)
	return not (max_a.x < min_b.x or max_b.x < min_a.x or max_a.y < min_b.y or max_b.y < min_a.y)


static func _polygon_area(polygon: PackedVector2Array) -> float:
	if polygon.size() < 3:
		return 0.0
	var twice_area: float = 0.0
	for i in range(polygon.size()):
		var a: Vector2 = polygon[i]
		var b: Vector2 = polygon[(i + 1) % polygon.size()]
		twice_area += a.x * b.y - b.x * a.y
	return absf(twice_area) * 0.5


static func _overlap_is_grade_separated(overlap: PackedVector2Array, curve_a: Curve3D, curve_b: Curve3D) -> bool:
	var length_a: float = curve_a.get_baked_length()
	var length_b: float = curve_b.get_baked_length()
	if length_a < 0.1 or length_b < 0.1:
		return false

	# Test every overlap vertex plus the polygon centroid. If any part of the
	# overlapping footprint comes within the 5 m clearance envelope, it is not
	# considered grade-separated.
	var samples: Array[Vector2] = []
	for p in overlap:
		samples.append(p)
	var centroid := Vector2.ZERO
	for p in overlap:
		centroid += p
	centroid /= float(overlap.size())
	samples.append(centroid)

	for p in samples:
		var world_point := Vector3(p.x, 0.0, p.y)
		var on_a: Dictionary = _get_closest_point_on_curve(world_point, curve_a, length_a)
		var on_b: Dictionary = _get_closest_point_on_curve(world_point, curve_b, length_b)
		var point_a: Vector3 = on_a["point"]
		var point_b: Vector3 = on_b["point"]
		if absf(point_a.y - point_b.y) < GRADE_SEPARATION_CLEARANCE:
			return false
	return true


static func _overlap_allowed_by_explicit_target(
		overlap: PackedVector2Array,
		existing_segment: RoadSegment,
		new_curve: Curve3D,
		new_half_width: float,
		existing_half_width: float,
		target_segments: Array,
		connection_targets: Array,
		overlap_area: float,
		new_road_type: RoadType = null) -> bool:
	for target_value in connection_targets:
		if not (target_value is Dictionary):
			continue
		var target: Dictionary = target_value
		var kind: String = str(target.get("kind", "free"))
		var point: Vector3 = target.get("point", Vector3.ZERO)

		if kind in ["node", "junction", "junction_lane"]:
			var node_value: Variant = target.get("node")
			if node_value is RoadNode:
				var node: RoadNode = node_value
				var new_is_start: bool = bool(target.get("is_start", false))
				if _node_has_segment(node, existing_segment) or _segment_is_in_junction_approach_chain(
						node, existing_segment, overlap, new_road_type):
					# Both roads are members of the same logical junction or its
					# immediate generated-waypoint approach chain. Their local overlap
					# may be substantial or nearly parallel; unrelated roads remain
					# subject to normal collision validation.
					return true
				# A new arm can begin inside a junction's current patch and overlap a
				# road whose endpoint is not directly registered to this node (for
				# example, a road already absorbed geometrically by the patch). Permit
				# only the portion of this overlap contained by the selected patch;
				# any overlap extending beyond it still goes through normal validation.
				var junction_footprint: PackedVector2Array = JunctionMesh.get_footprint_xz(node)
				var patch_margin: float = clampf(minf(new_half_width, existing_half_width) * 0.20, 0.35, 1.25)
				if junction_footprint.size() >= 3 and _polygon_inside_or_near(
						overlap, junction_footprint, patch_margin):
					return true
				var waypoint: RoadNode = _find_absorbable_waypoint_for_segment(
						node, existing_segment, new_curve, new_road_type, new_is_start)
				if waypoint != null:
					# The approach is about to be merged into the junction's
					# continuous segment. Its overlap is therefore treated as a
					# junction overlap, not as a collision with a separate road.
					return true

		elif kind in ["segment", "lane"]:
			var target_segment_value: Variant = target.get("segment")
			var target_segment: RoadSegment = target_segment_value if target_segment_value is RoadSegment else null
			if target_segment == null or not target_segments.has(target_segment):
				continue
			var target_bake: float = float(target.get("bake_dist", -1.0))
			if target_bake < 0.0:
				target_bake = float(_get_closest_point_on_curve(
					point, target_segment.curve, target_segment.curve.get_baked_length())["bake"])
			if target_segment == existing_segment:
				if _overlap_inside_segment_split_zone(
					overlap, new_curve, existing_segment.curve, point,
					target_bake, bool(target.get("is_start", false)),
					new_half_width, existing_half_width, overlap_area):
					return true
			else:
				# If this overlap is with the other segment attached to a nearby
				# generated waypoint, allow bounded overlap local to that waypoint.
				# Actual absorption is attempted at commit only when the tangent-based
				# junction depth exceeds 40% of the waypoint approach segment.
				var waypoint: RoadNode = _find_absorbable_waypoint_for_split_target(
					target_segment, target_bake, existing_segment, overlap,
					new_curve, bool(target.get("is_start", false)),
					new_half_width, existing_half_width, new_road_type)
				if waypoint != null:
					return true
	return false


static func _segment_is_in_junction_approach_chain(
		junction_node: RoadNode, target_segment: RoadSegment,
		overlap: PackedVector2Array, incoming_road_type: RoadType) -> bool:
	if junction_node == null or target_segment == null or overlap.size() < 3:
		return false
	if incoming_road_type == null:
		return false
	var cumulative_width: float = incoming_road_type.total_width()
	for connection in junction_node.segment_ends:
		var entry: Dictionary = connection
		var segment_value: Variant = entry.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		if segment.road_type != null:
			cumulative_width += segment.road_type.total_width()
	var max_reach: float = clampf(cumulative_width * 2.5, 12.0, 80.0)
	var overlap_center := Vector2.ZERO
	for point in overlap:
		overlap_center += point
	overlap_center /= float(overlap.size())

	var queue: Array[Dictionary] = []
	for connection in junction_node.segment_ends:
		var entry: Dictionary = connection
		var segment_value: Variant = entry.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		var from_start: bool = bool(entry.get("is_start", false))
		if segment == target_segment:
			return true
		if segment.curve == null or segment.road_type == null:
			continue
		var next_node: RoadNode = segment.end_node if from_start else segment.start_node
		if next_node != null and _is_absorbable_degree_two_waypoint(next_node):
			queue.append({"segment": segment, "from_start": from_start, "distance_before": 0.0})

	var visited: Dictionary = {}
	var safety: int = 0
	while not queue.is_empty() and safety < 64:
		safety += 1
		var item: Dictionary = queue.pop_front()
		var current_value: Variant = item["segment"]
		if not is_instance_valid(current_value):
			continue
		var current: RoadSegment = current_value
		var current_key: int = current.get_instance_id()
		if visited.has(current_key):
			continue
		visited[current_key] = true
		if current.curve == null or current.road_type == null:
			continue
		var from_start: bool = bool(item["from_start"])
		var distance_before: float = float(item["distance_before"])
		var current_length: float = current.curve.get_baked_length()
		if current_length < 0.1:
			continue
		var junction_end: RoadNode = current.end_node if from_start else current.start_node
		if junction_end != null and _is_absorbable_degree_two_waypoint(junction_end):
			var endpoint: RoadNode = current.start_node if from_start else current.end_node
			if not _road_profiles_match_for_absorption(current.road_type, incoming_road_type):
				continue
			if current == target_segment:
				return true
			for adjacent_entry in junction_end.segment_ends:
				var adjacent_data: Dictionary = adjacent_entry
				var adjacent_value: Variant = adjacent_data.get("segment")
				if not is_instance_valid(adjacent_value) or adjacent_value == current:
					continue
				var adjacent: RoadSegment = adjacent_value
				if adjacent.curve == null or adjacent.road_type == null:
					continue
				if not _road_profiles_match_for_absorption(current.road_type, adjacent.road_type):
					continue
				if adjacent == target_segment:
					var adjacent_length: float = adjacent.curve.get_baked_length()
					var hit: Dictionary = _get_closest_point_on_curve(
						Vector3(overlap_center.x, 0.0, overlap_center.y),
						adjacent.curve,
						adjacent_length
					)
					var local_distance: float = float(hit["bake"]) if bool(adjacent_data.get("is_start", false)) else adjacent_length - float(hit["bake"])
					return distance_before + current_length + local_distance <= max_reach + incoming_road_type.total_width()
				queue.append({
					"segment": adjacent,
					"from_start": bool(adjacent_data.get("is_start", false)),
					"distance_before": distance_before + current_length,
				})
	return false


static func _is_absorbable_degree_two_waypoint(node: RoadNode) -> bool:
	if node == null or node.forced_junction or node.segment_ends.size() != 2:
		return false
	if node.is_entry or node.is_exit or not node.map_label.is_empty() or not node.demand.is_empty():
		return false
	# Generated interior nodes are normally marked as waypoints. Splitting a
	# pre-existing curved road can also leave an unmarked degree-two node. It is
	# safe to absorb either kind when both physical ports meet at the logical
	# node position. A shared port offset from that position is an intentional
	# offset junction and must not be flattened into an ordinary road segment.
	return node.physical_ports_match_node_center()


static func _find_absorbable_waypoint_for_split_target(
		target_segment: RoadSegment, split_distance: float, adjacent_segment: RoadSegment,
		overlap: PackedVector2Array, incoming_curve: Curve3D, incoming_is_start: bool,
		new_half_width: float, existing_half_width: float, incoming_road_type: RoadType) -> RoadNode:
	if target_segment == null or adjacent_segment == null or target_segment == adjacent_segment:
		return null
	if target_segment.curve == null or adjacent_segment.curve == null or incoming_curve == null:
		return null
	if not _road_profiles_match_for_absorption(target_segment.road_type, adjacent_segment.road_type):
		return null
	if target_segment.road_type == null or incoming_road_type == null:
		return null
	if overlap.size() < 3:
		return null

	var new_width: float = new_half_width * 2.0
	var existing_width: float = existing_half_width * 2.0
	var max_overlap_area: float = JUNCTION_OVERLAP_AREA_FACTOR * new_width * existing_width
	if _polygon_area(overlap) > max_overlap_area:
		return null

	var target_length: float = target_segment.curve.get_baked_length()
	var adjacent_length: float = adjacent_segment.curve.get_baked_length()
	var incoming_length: float = incoming_curve.get_baked_length()
	if target_length < 0.1 or adjacent_length < 0.1 or incoming_length < 0.1:
		return null
	var clamped_split: float = clampf(split_distance, 0.0, target_length)
	var incoming_endpoint_bake: float = 0.0 if incoming_is_start else incoming_length
	# A generated waypoint may remain between the new split and the outer
	# approach when the 40% patch-depth limit is not exceeded. Footprint overlap
	# with that adjacent approach is still permitted when it is local to this
	# exact waypoint; the actual absorption decision is made transactionally at
	# commit time. A failed grade/collision validation therefore leaves the
	# waypoint in place and the junction boundary clamped rather than rejecting
	# the entire road placement.
	var max_local_reach: float = maxf(new_width, existing_width) * 2.0 + 2.0
	var max_longitudinal: float = JUNCTION_OVERLAP_LENGTH_FACTOR * maxf(new_width, existing_width)
	for waypoint in [target_segment.start_node, target_segment.end_node]:
		if not _is_absorbable_degree_two_waypoint(waypoint):
			continue
		if not (waypoint == adjacent_segment.start_node or waypoint == adjacent_segment.end_node):
			continue
		var target_waypoint_bake: float = 0.0 if target_segment.start_node == waypoint else target_length
		var adjacent_waypoint_bake: float = 0.0 if adjacent_segment.start_node == waypoint else adjacent_length
		var overlap_is_local: bool = true
		for point in overlap:
			var world_point := Vector3(point.x, 0.0, point.y)
			var on_target: Dictionary = _get_closest_point_on_curve(world_point, target_segment.curve, target_length)
			var on_adjacent: Dictionary = _get_closest_point_on_curve(world_point, adjacent_segment.curve, adjacent_length)
			var on_incoming: Dictionary = _get_closest_point_on_curve(world_point, incoming_curve, incoming_length)
			if absf(float(on_target["bake"]) - clamped_split) > max_longitudinal \
					or absf(float(on_target["bake"]) - target_waypoint_bake) > max_local_reach \
					or absf(float(on_adjacent["bake"]) - adjacent_waypoint_bake) > max_local_reach \
					or absf(float(on_incoming["bake"]) - incoming_endpoint_bake) > max_local_reach:
				overlap_is_local = false
				break
		if overlap_is_local:
			return waypoint
	return null


static func get_absorbable_waypoints(
		junction_node: RoadNode, incoming_curve: Curve3D, incoming_is_start: bool,
		incoming_road_type: RoadType, protected_node: RoadNode = null) -> Array[RoadNode]:
	var result: Array[RoadNode] = []
	# A degree-two target can be a pending junction: the incoming road will be
	# its third connection. Do not reject it merely because it is a pass-through
	# waypoint before the new segment is registered.
	if junction_node == null or junction_node.segment_ends.size() < 2 or incoming_curve == null or incoming_road_type == null:
		return result
	# Only direct neighbours can be absorbed in this pass. After each successful
	# merge the junction's incident segment list changes, so the next waypoint in
	# a long split-road chain becomes a direct neighbour on the following pass.
	for connection in junction_node.segment_ends:
		var entry: Dictionary = connection
		var segment_value: Variant = entry.get("segment")
		if not is_instance_valid(segment_value):
			continue
		var segment: RoadSegment = segment_value
		var at_start: bool = bool(entry.get("is_start", false))
		var waypoint: RoadNode = segment.end_node if at_start else segment.start_node
		if is_absorbable_waypoint_for_junction(
				junction_node, waypoint, incoming_curve, incoming_road_type, incoming_is_start, protected_node):
			if not result.has(waypoint):
				result.append(waypoint)
	return result


static func is_absorbable_waypoint_for_junction(
		junction_node: RoadNode, waypoint: RoadNode,
		incoming_curve: Curve3D = null, incoming_road_type: RoadType = null,
		incoming_is_start: bool = false, protected_node: RoadNode = null) -> bool:
	if junction_node == null or waypoint == null or waypoint == junction_node or waypoint == protected_node:
		return false
	if junction_node.segment_ends.size() < 2:
		return false
	# Generated degree-two waypoints and unmarked nodes left by splitting a road
	# are eligible even when deliberately shaped. The physical ports must still
	# meet at the node centre; intentional offset two-arm junctions are protected.
	if not _is_absorbable_degree_two_waypoint(waypoint):
		return false

	var junction_approach: RoadSegment = null
	var approach_is_start: bool = false
	var outer_segment: RoadSegment = null
	for connection in waypoint.segment_ends:
		var entry: Dictionary = connection
		var segment_value: Variant = entry.get("segment")
		if not is_instance_valid(segment_value):
			return false
		var segment: RoadSegment = segment_value
		if segment.curve == null or segment.road_type == null:
			return false
		var at_start: bool = bool(entry.get("is_start", false))
		var other_node: RoadNode = segment.end_node if at_start else segment.start_node
		if other_node == junction_node:
			if junction_approach != null:
				return false
			junction_approach = segment
			approach_is_start = not at_start
		else:
			if outer_segment != null:
				return false
			outer_segment = segment

	if junction_approach == null or outer_segment == null or junction_approach == outer_segment:
		return false
	if not _road_profiles_match_for_absorption(junction_approach.road_type, outer_segment.road_type):
		return false

	# The proposed incoming segment participates as a virtual approach. Absorb
	# only when its tangent-derived desired boundary would exceed the 40% limit
	# on this particular junction-to-waypoint segment.
	if incoming_curve == null or incoming_road_type == null:
		return false
	var boundary_data: Dictionary = JunctionBoundaryCalculator.get_port_data(
		junction_node, junction_approach, approach_is_start,
		incoming_curve, incoming_road_type, incoming_is_start)
	return bool(boundary_data.get("exceeds_limit", false))


static func _road_profiles_match_for_absorption(a: RoadType, b: RoadType) -> bool:
	if a == null or b == null:
		return false
	return a.id == b.id \
		and a.lane_layout_string == b.lane_layout_string \
		and is_equal_approx(a.lane_width, b.lane_width) \
		and is_equal_approx(a.speed_limit_kmh, b.speed_limit_kmh) \
		and is_equal_approx(a.slab_thickness, b.slab_thickness)


static func _find_absorbable_waypoint_for_segment(
		junction_node: RoadNode, segment: RoadSegment,
		incoming_curve: Curve3D = null, incoming_road_type: RoadType = null,
		incoming_is_start: bool = false) -> RoadNode:
	for waypoint in RoadGraph.nodes:
		if not is_absorbable_waypoint_for_junction(
				junction_node, waypoint, incoming_curve, incoming_road_type, incoming_is_start):
			continue
		for entry in waypoint.segment_ends:
			if entry.get("segment") == segment:
				return waypoint
	return null


static func _point_inside_or_near(point: Vector2, polygon: PackedVector2Array, tolerance: float) -> bool:
	if Geometry2D.is_point_in_polygon(point, polygon):
		return true
	for i in range(polygon.size()):
		var closest: Vector2 = Geometry2D.get_closest_point_to_segment(
			point, polygon[i], polygon[(i + 1) % polygon.size()])
		if closest.distance_to(point) <= tolerance:
			return true
	return false


static func _node_has_segment(node: RoadNode, segment: RoadSegment) -> bool:
	if node == null or segment == null:
		return false
	for entry in node.segment_ends:
		if entry.get("segment") == segment:
			return true
	return false


static func _polygon_inside_or_near(inner: PackedVector2Array, outer: PackedVector2Array, tolerance: float) -> bool:
	if inner.size() < 3 or outer.size() < 3:
		return false
	for point in inner:
		if Geometry2D.is_point_in_polygon(point, outer):
			continue
		var near_edge: bool = false
		for i in range(outer.size()):
			var closest: Vector2 = Geometry2D.get_closest_point_to_segment(
				point, outer[i], outer[(i + 1) % outer.size()])
			if closest.distance_to(point) <= tolerance:
				near_edge = true
				break
		if not near_edge:
			return false
	return true


# Allows the physical road footprints to overlap near a genuine shared port.
# The budget depends on road widths and the actual endpoint positions, not on
# segment lengths or the old junction hull. This is important for wide roads
# and offset ports whose overlap can extend beyond the current patch outline.
static func _overlap_within_endpoint_budget(
		overlap: PackedVector2Array,
		curve_a: Curve3D,
		curve_b: Curve3D,
		a_is_start: bool,
		b_is_start: bool,
		half_a: float,
		half_b: float,
		overlap_area: float) -> bool:
	var length_a: float = curve_a.get_baked_length()
	var length_b: float = curve_b.get_baked_length()
	if length_a < 0.1 or length_b < 0.1:
		return false
	var width_a: float = half_a * 2.0
	var width_b: float = half_b * 2.0
	# Segments belonging to the same logical junction may overlap heavily,
	# including parallel approaches. Keep only the width-scaled longitudinal
	# extent limit here; the overall junction footprint budget prevents chaining
	# this into an unbounded paved region.
	var max_longitudinal: float = JUNCTION_OVERLAP_LENGTH_FACTOR * maxf(width_a, width_b)
	var endpoint_a: float = 0.0 if a_is_start else length_a
	var endpoint_b: float = 0.0 if b_is_start else length_b
	for point in overlap:
		var world_point := Vector3(point.x, 0.0, point.y)
		var on_a: Dictionary = _get_closest_point_on_curve(world_point, curve_a, length_a)
		var on_b: Dictionary = _get_closest_point_on_curve(world_point, curve_b, length_b)
		if absf(float(on_a["bake"]) - endpoint_a) > max_longitudinal:
			return false
		if absf(float(on_b["bake"]) - endpoint_b) > max_longitudinal:
			return false
	return true


static func _overlap_inside_segment_split_zone(
		overlap: PackedVector2Array,
		new_curve: Curve3D,
		existing_curve: Curve3D,
		port_position: Vector3,
		target_bake_distance: float,
		is_start: bool,
		new_half_width: float,
		existing_half_width: float,
		overlap_area: float) -> bool:
	var new_length: float = new_curve.get_baked_length()
	var existing_length: float = existing_curve.get_baked_length()
	if new_length < 0.1 or existing_length < 0.1:
		return false
	var new_width: float = new_half_width * 2.0
	var existing_width: float = existing_half_width * 2.0
	# Both budgets scale with road widths, never with segment length. The area
	# budget permits a shallow (~15 degree) merge but rejects long parallel
	# overlaps; the side-length cap prevents an elongated junction region.
	var max_area: float = JUNCTION_OVERLAP_AREA_FACTOR * new_width * existing_width
	var max_longitudinal: float = JUNCTION_OVERLAP_LENGTH_FACTOR * maxf(new_width, existing_width)
	if overlap_area > max_area:
		return false

	var target_bake: float = target_bake_distance
	if target_bake < 0.0:
		target_bake = float(_get_closest_point_on_curve(port_position, existing_curve, existing_length)["bake"])
	var endpoint_bake: float = 0.0 if is_start else new_length

	for p in overlap:
		var world_point := Vector3(p.x, 0.0, p.y)
		var on_new: Dictionary = _get_closest_point_on_curve(world_point, new_curve, new_length)
		var on_existing: Dictionary = _get_closest_point_on_curve(world_point, existing_curve, existing_length)
		if absf(float(on_existing["bake"]) - target_bake) > max_longitudinal:
			return false
		if absf(float(on_new["bake"]) - endpoint_bake) > max_longitudinal:
			return false
	return true


static func is_absorbed_segment_candidate_valid(
		start_node: RoadNode,
		end_node: RoadNode,
		candidate_curve: Curve3D,
		road_type: RoadType,
		ignored_segments: Array,
		incoming_node: RoadNode = null) -> bool:
	if start_node == null or end_node == null or start_node == end_node:
		return false
	if candidate_curve == null or road_type == null:
		return false
	var curve_length: float = candidate_curve.get_baked_length()
	if curve_length < 0.5:
		return false
	var first_point: Vector3 = candidate_curve.sample_baked(0.0)
	var last_point: Vector3 = candidate_curve.sample_baked(curve_length)
	var horizontal_length: float = Vector2(last_point.x - first_point.x, last_point.z - first_point.z).length()
	if horizontal_length > 0.1 and absf(last_point.y - first_point.y) / horizontal_length > 0.25:
		return false

	var candidate_half_width: float = road_type.total_width() * 0.5
	var candidate_bounds: Rect2 = _curve_bounds_xz(candidate_curve, candidate_half_width)
	var candidate_footprint: PackedVector2Array = _curve_footprint(candidate_curve, candidate_half_width)
	if candidate_footprint.size() < 4:
		return false
	for existing in RoadGraph.segments:
		if not is_instance_valid(existing) or ignored_segments.has(existing):
			continue
		if existing.curve == null or existing.road_type == null:
			continue
		var existing_half_width: float = existing.road_type.total_width() * 0.5
		if not candidate_bounds.intersects(existing.get_cached_bounds_xz(existing_half_width), true):
			continue
		var existing_footprint: PackedVector2Array = existing.get_cached_footprint_xz()
		if existing_footprint.size() < 4 or not _footprints_bounds_overlap(candidate_footprint, existing_footprint):
			continue
		var overlaps: Array[PackedVector2Array] = Geometry2D.intersect_polygons(candidate_footprint, existing_footprint)
		for overlap in overlaps:
			var overlap_area: float = _polygon_area(overlap)
			if overlap_area <= MIN_OVERLAP_AREA or _overlap_is_grade_separated(overlap, candidate_curve, existing.curve):
				continue
			var shares_endpoint: bool = existing.start_node == start_node or existing.end_node == start_node \
					or existing.start_node == end_node or existing.end_node == end_node
			if not shares_endpoint:
				return false

	# The merged segment keeps the junction endpoint and the incoming road is
	# intentionally part of that same logical junction. Do not apply a separate
	# pairwise overlap limit to this shared-junction geometry.
	if incoming_node != null and start_node != incoming_node and end_node != incoming_node:
		return false
	return true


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
	# Return the distance for the refined closest point, not the coarse-grid
	# sample retained in best_d2. SnapResolver compares lane/segment/arc distances
	# to decide which target wins, so the coarse value can select the wrong target
	# near adjacent lane centerlines or junction connectors.
	var final_distance_squared := Vector2(final_p.x - p.x, final_p.z - p.z).length_squared()
	return { "point": final_p, "dist": sqrt(final_distance_squared), "bake": final_t * length }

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
