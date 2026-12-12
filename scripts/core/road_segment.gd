class_name RoadSegment
extends Node3D

var uid: int = 0

var road_type: RoadType
var curve: Curve3D
var start_node: RoadNode
var end_node: RoadNode

var _mesh_instance: MeshInstance3D
var _material: StandardMaterial3D
var _base_color: Color = Color(0.22, 0.22, 0.25)
var _hovered: bool = false

var _pillar_root: Node3D

# Spatial data used by cursor snapping and placement validation is expensive to
# rebuild from baked curves every frame. Geometry edits go through setup() or
# rebuild_mesh(), which invalidates this cache; curve identity and road width
# are also checked cheaply in case the resource itself is replaced.
var _spatial_cache_dirty: bool = true
var _spatial_cache_curve_id: int = 0
var _spatial_cache_width: float = -1.0
var _spatial_cache_bounds_xz: Rect2 = Rect2()
var _spatial_cache_footprint_xz: PackedVector2Array = PackedVector2Array()

func setup(rt: RoadType, c: Curve3D) -> void:
	road_type = rt
	curve = c
	_invalidate_spatial_cache()
	_do_rebuild()

func rebuild_mesh() -> void:
	_invalidate_spatial_cache()
	_do_rebuild()


func get_cached_bounds_xz(padding: float = 0.0) -> Rect2:
	_ensure_spatial_cache()
	return _spatial_cache_bounds_xz.grow(maxf(0.0, padding))


func get_cached_footprint_xz() -> PackedVector2Array:
	_ensure_spatial_cache()
	return _spatial_cache_footprint_xz.duplicate()


func _invalidate_spatial_cache() -> void:
	_spatial_cache_dirty = true


func _ensure_spatial_cache() -> void:
	var current_curve_id: int = curve.get_instance_id() if curve != null else 0
	var current_width: float = road_type.total_width() if road_type != null else -1.0
	if not _spatial_cache_dirty and current_curve_id == _spatial_cache_curve_id \
			and is_equal_approx(current_width, _spatial_cache_width):
		return
	_spatial_cache_dirty = false
	_spatial_cache_curve_id = current_curve_id
	_spatial_cache_width = current_width
	_spatial_cache_bounds_xz = Rect2()
	_spatial_cache_footprint_xz = PackedVector2Array()
	if curve == null or road_type == null or curve.point_count < 2:
		return

	var baked_points: PackedVector3Array = curve.get_baked_points()
	if baked_points.is_empty():
		return
	var min_x: float = baked_points[0].x
	var max_x: float = baked_points[0].x
	var min_z: float = baked_points[0].z
	var max_z: float = baked_points[0].z
	for point in baked_points:
		min_x = minf(min_x, point.x)
		max_x = maxf(max_x, point.x)
		min_z = minf(min_z, point.z)
		max_z = maxf(max_z, point.z)
	_spatial_cache_bounds_xz = Rect2(Vector2(min_x, min_z), Vector2(max_x - min_x, max_z - min_z))

	_spatial_cache_footprint_xz = build_footprint_xz(
		curve, current_width, 2.0)


## Builds the same top-down road footprint used by the spatial cache.
## This is shared with read-only geometric interaction detection so candidate
## and existing roads use identical width and cross-section conventions.
static func build_footprint_xz(
		source_curve: Curve3D,
		road_width: float,
		sample_spacing_m: float = 2.0) -> PackedVector2Array:
	var polygon := PackedVector2Array()
	if source_curve == null or source_curve.point_count < 2 or road_width <= 0.0:
		return polygon
	var length: float = source_curve.get_baked_length()
	if length < 0.1:
		return polygon
	var half_width: float = road_width * 0.5
	var spacing: float = maxf(0.1, sample_spacing_m)
	var steps: int = maxi(2, int(ceil(length / spacing)))
	var left: Array[Vector2] = []
	var right: Array[Vector2] = []
	for i in range(steps + 1):
		var distance: float = length * float(i) / float(steps)
		var before: Vector3 = source_curve.sample_baked(maxf(0.0, distance - 0.25))
		var after: Vector3 = source_curve.sample_baked(minf(length, distance + 0.25))
		var tangent := Vector2(after.x - before.x, after.z - before.z)
		if tangent.length_squared() < 0.000001:
			continue
		tangent = tangent.normalized()
		var normal := Vector2(-tangent.y, tangent.x)
		var center_point: Vector3 = source_curve.sample_baked(distance)
		var center := Vector2(center_point.x, center_point.z)
		left.append(center + normal * half_width)
		right.append(center - normal * half_width)
	if left.size() < 2 or right.size() < 2:
		return polygon
	for point in left:
		polygon.append(point)
	for i in range(right.size() - 1, -1, -1):
		polygon.append(right[i])
	return polygon


func length() -> float:
	if curve == null:
		return 0.0
	return curve.get_baked_length()


# Returns the physical endpoint of this segment in the same coordinate space
# used by Curve3D and RoadNode.position. This intentionally does NOT assume
# that the endpoint is located at the logical node center.
func get_endpoint_position(is_start: bool) -> Vector3:
	if curve != null and curve.point_count > 0:
		var point_index: int = 0 if is_start else curve.point_count - 1
		return curve.get_point_position(point_index)

	var endpoint_node: RoadNode = start_node if is_start else end_node
	if endpoint_node != null:
		return endpoint_node.position
	return Vector3.ZERO


# Returns a direction from the physical endpoint INTO this road segment.
# At the start this follows the outgoing Bezier handle; at the end it follows
# the incoming handle back into the segment. The Y component is preserved so
# callers can account for road grade when needed.
func get_endpoint_outward_tangent(is_start: bool) -> Vector3:
	if curve == null or curve.point_count < 2:
		return Vector3.ZERO

	var last_index: int = curve.point_count - 1
	var handle: Vector3 = curve.get_point_out(0) if is_start else curve.get_point_in(last_index)
	if handle.length_squared() > 0.001:
		return handle.normalized()

	# A zero handle is valid for straight segments. Sample a short distance
	# into the curve to obtain the endpoint direction without relying on the
	# logical node-to-node chord (which will cease to be valid for offsets).
	var baked_length: float = curve.get_baked_length()
	if baked_length <= 0.0001:
		return Vector3.ZERO
	var sample_distance: float = minf(0.1, baked_length)
	var sample_distance_from_start: float = sample_distance if is_start else maxf(0.0, baked_length - sample_distance)
	var sample_position: Vector3 = curve.sample_baked(sample_distance_from_start)
	var endpoint_position: Vector3 = get_endpoint_position(is_start)
	var direction: Vector3 = sample_position - endpoint_position
	if direction.length_squared() <= 0.000001:
		return Vector3.ZERO
	return direction.normalized()


# Signed 3D displacement from the logical node center to this segment's
# physical endpoint. Existing roads should report Vector3.ZERO here.
func get_endpoint_offset(is_start: bool) -> Vector3:
	var endpoint_node: RoadNode = start_node if is_start else end_node
	if endpoint_node == null:
		return Vector3.ZERO
	return get_endpoint_position(is_start) - endpoint_node.position


func get_endpoint_alignment_error(is_start: bool) -> float:
	return get_endpoint_offset(is_start).length()


# Distance by which the visible road slab is trimmed back from this physical
# endpoint to make room for its junction patch. Keep this calculation shared
# with JunctionMesh so both meshes meet at the same cross-section.
func get_visual_inset_distance(is_start: bool) -> float:
	if curve == null:
		return 0.0
	var endpoint_node: RoadNode = start_node if is_start else end_node
	if _is_pure_waypoint(endpoint_node) or endpoint_node == null:
		return 0.0
	var boundary_data: Dictionary = JunctionBoundaryCalculator.get_port_data(endpoint_node, self, is_start)
	return float(boundary_data.get("depth", minf(RoadMesh.VISUAL_INSET, curve.get_baked_length() * 0.4)))

func avg_abs_height() -> float:
	if curve == null:
		return 0.0
	var n := 16
	var total := 0.0
	var baked := curve.get_baked_length()
	for i in n:
		var t := float(i) / float(n - 1)
		total += absf(curve.sample_baked(t * baked).y)
	return total / float(n)

func cost() -> float:
	if road_type == null or curve == null:
		return 0.0
	var L := length()
	var lanes := road_type.lane_count()
	var cfg := CostConfig.new()
	var base := L * float(lanes) * cfg.lane_rate
	
	# Add elevation cost multiplier
	var avg_h := avg_abs_height()
	var multiplier := 1.0 + (avg_h * 0.5)
	return base * multiplier

func set_preview_validity(valid: bool) -> void:
	if _material == null:
		return
	if _hovered:
		return
	if valid:
		_material.albedo_color = _base_color
	else:
		_material.albedo_color = Color(0.68, 0.15, 0.15)

func set_hovered(on: bool) -> void:
	_hovered = on
	if _material == null:
		return
	if on:
		_material.albedo_color = Color(0.85, 0.35, 0.15)
	else:
		_material.albedo_color = _base_color

func is_hovered() -> bool:
	return _hovered

func reverse() -> void:
	if curve == null:
		return
	_invalidate_spatial_cache()
	var old_start := start_node
	var old_end := end_node
	var L: float = curve.get_baked_length()
	var samples: int = maxi(8, int(L * 0.5))
	var new_curve := Curve3D.new()
	for i in range(samples + 1):
		var t: float = 1.0 - float(i) / float(samples)
		new_curve.add_point(curve.sample_baked(t * L))
	curve = new_curve
	start_node = old_end
	end_node = old_start
	if old_start != null:
		for e in old_start.segment_ends:
			var ed: Dictionary = e
			if ed["segment"] == self:
				ed["is_start"] = false
				break
	if old_end != null:
		for e in old_end.segment_ends:
			var ed: Dictionary = e
			if ed["segment"] == self:
				ed["is_start"] = true
				break
	_do_rebuild()

func _do_rebuild() -> void:
	_invalidate_spatial_cache()
	_ensure_mesh_instance()
	if road_type == null or curve == null:
		return
	var inset_start: float = get_visual_inset_distance(true)
	var inset_end: float = get_visual_inset_distance(false)
	var mesh := RoadMesh.build_slab(curve, road_type, inset_start, inset_end)
	_mesh_instance.mesh = mesh
	_rebuild_pillars()

static func _is_pure_waypoint(node: RoadNode) -> bool:
	return node != null and node.is_pure_waypoint()

func _ensure_mesh_instance() -> void:
	if _mesh_instance != null:
		return
	_mesh_instance = MeshInstance3D.new()
	_material = StandardMaterial3D.new()
	_material.albedo_color = _base_color
	_material.shading_mode = BaseMaterial3D.SHADING_MODE_PER_PIXEL
	_material.cull_mode = BaseMaterial3D.CULL_DISABLED
	_material.roughness = 0.95
	_mesh_instance.material_override = _material
	add_child(_mesh_instance)

func _rebuild_pillars() -> void:
	if start_node != null:
		_build_node_pillar(start_node)
	if end_node != null:
		_build_node_pillar(end_node)

func _build_node_pillar(node: RoadNode) -> void:
	if node.position.y <= 0.1: return
	if node.pillar_instance != null: return
	
	var mesh_inst = MeshInstance3D.new()
	var box = BoxMesh.new()
	var width = road_type.total_width() * 0.6
	box.size = Vector3(width, node.position.y, width)
	mesh_inst.mesh = box
	
	var mat = StandardMaterial3D.new()
	mat.albedo_color = Color(0.3, 0.3, 0.35)
	mesh_inst.material_override = mat
	
	mesh_inst.position = Vector3(node.position.x, node.position.y * 0.5, node.position.z)
	# Add as a child of the segment instead of the scene root
	add_child(mesh_inst)
	node.pillar_instance = mesh_inst
	
static func clear_node_pillar(node: RoadNode) -> void:
	if node != null and node.pillar_instance != null:
		if is_instance_valid(node.pillar_instance):
			node.pillar_instance.queue_free()
		node.pillar_instance = null
