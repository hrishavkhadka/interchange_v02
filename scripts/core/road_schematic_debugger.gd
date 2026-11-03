class_name RoadSchematicDebugger
extends Node3D

var _debug_root: Node3D
var _sphere_mesh: SphereMesh
var _torus_mesh: TorusMesh

func _ready() -> void:
	_debug_root = Node3D.new()
	add_child(_debug_root)
	
	_sphere_mesh = SphereMesh.new()
	_sphere_mesh.radius = 0.6
	_sphere_mesh.height = 1.2
	
	_torus_mesh = TorusMesh.new()
	_torus_mesh.inner_radius = 0.5
	_torus_mesh.outer_radius = 0.9
	
	RoadGraph.graph_changed.connect(_rebuild)
	call_deferred("_rebuild")

func _rebuild() -> void:
	for c in _debug_root.get_children():
		c.queue_free()
		
	for seg in RoadGraph.segments:
		if not is_instance_valid(seg) or seg.curve == null: continue
		_draw_segment_schematic(seg)

func _draw_segment_schematic(seg: RoadSegment) -> void:
	var curve := seg.curve
	var L := curve.get_baked_length()
	if L < 0.1: return
	
	var hw := seg.road_type.total_width() * 0.5
	var lanes := seg.road_type.lane_count()
	var lane_w := seg.road_type.lane_width
	
	# 1. Draw Sidelines (Orange/Yellow)
	_draw_offset_curve(curve, L, hw, Color(1.0, 0.6, 0.0), 0.2) # Right
	_draw_offset_curve(curve, L, -hw, Color(1.0, 0.6, 0.0), 0.2) # Left
	
	# 2. Draw Road Centerline (Dashed Light Blue)
	_draw_dashed_curve(curve, L, Color(0.4, 0.8, 1.0), 0.15)
	
	# 3. Draw Lane Centerlines (Solid Blue)
	# Start from the rightmost lane and step left
	var current_offset = hw - (lane_w * 0.5)
	for i in range(lanes):
		_draw_offset_curve(curve, L, current_offset, Color(0.0, 0.4, 1.0), 0.1)
		# Draw Lane Nodes (Teal)
		_spawn_sphere(curve.sample_baked(0.0) + _get_right(curve, 0.0) * current_offset, Color(0.0, 1.0, 0.8))
		_spawn_sphere(curve.sample_baked(L) + _get_right(curve, L) * current_offset, Color(0.0, 1.0, 0.8))
		current_offset -= lane_w
		
	# 4. Draw Endlines (Red)
	var start_p := curve.sample_baked(0.0)
	var start_r := _get_right(curve, 0.0)
	_spawn_line(start_p - start_r * hw, start_p + start_r * hw, Color.RED, 0.2)
	
	var end_p := curve.sample_baked(L)
	var end_r := _get_right(curve, L)
	_spawn_line(end_p - end_r * hw, end_p + end_r * hw, Color.RED, 0.2)
	
	# 5. Draw the big Exit Node (Teal Ring) on the right-most lane at the end
	var exit_pos = end_p + end_r * (hw - lane_w * 0.5)
	_spawn_ring(exit_pos, Color(0.0, 1.0, 0.8))

func _get_right(curve: Curve3D, dist: float) -> Vector3:
	var L = curve.get_baked_length()
	var p1 = curve.sample_baked(minf(dist + 0.1, L))
	var p0 = curve.sample_baked(maxf(dist - 0.1, 0.0))
	var t = (p1 - p0).normalized()
	return Vector3.UP.cross(t).normalized()

func _draw_offset_curve(curve: Curve3D, L: float, offset: float, color: Color, thickness: float) -> void:
	var steps = maxi(8, int(L / 2.0))
	var points: Array[Vector3] = []
	for i in range(steps + 1):
		var d = (float(i) / steps) * L
		var p = curve.sample_baked(d)
		points.append(p + _get_right(curve, d) * offset)
	_draw_polyline(points, color, thickness)

func _draw_dashed_curve(curve: Curve3D, L: float, color: Color, thickness: float) -> void:
	var steps = maxi(8, int(L / 1.0))
	for i in range(steps):
		if i % 2 == 0:
			var d0 = (float(i) / steps) * L
			var d1 = (float(i+1) / steps) * L
			var p0 = curve.sample_baked(d0)
			var p1 = curve.sample_baked(d1)
			_spawn_line(p0, p1, color, thickness)

func _draw_polyline(points: Array[Vector3], color: Color, thickness: float) -> void:
	for i in range(points.size() - 1):
		_spawn_line(points[i], points[i+1], color, thickness)

func _spawn_sphere(pos: Vector3, color: Color) -> void:
	var m = MeshInstance3D.new()
	m.mesh = _sphere_mesh
	var mat = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.no_depth_test = true
	m.material_override = mat
	m.position = pos + Vector3(0, 0.2, 0)
	_debug_root.add_child(m)

func _spawn_ring(pos: Vector3, color: Color) -> void:
	var m = MeshInstance3D.new()
	m.mesh = _torus_mesh
	var mat = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.no_depth_test = true
	m.material_override = mat
	m.position = pos + Vector3(0, 0.2, 0)
	_debug_root.add_child(m)

func _spawn_line(from: Vector3, to: Vector3, color: Color, thickness: float) -> void:
	var dist = from.distance_to(to)
	if dist < 0.1: return
	var m = MeshInstance3D.new()
	var cyl = CylinderMesh.new()
	cyl.top_radius = thickness
	cyl.bottom_radius = thickness
	cyl.height = 1.0
	m.mesh = cyl
	var mat = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.no_depth_test = true
	m.material_override = mat
	m.position = (from + to) * 0.5 + Vector3(0, 0.15, 0)
	m.scale = Vector3(1, dist, 1)
	m.transform.basis = Basis.looking_at((to - from).normalized(), Vector3.UP)
	m.rotate_object_local(Vector3.RIGHT, PI / 2.0)
	_debug_root.add_child(m)
