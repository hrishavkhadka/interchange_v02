class_name JunctionDebugger
extends Node3D

const L_EXTRA_DIST: float = 4.0 # The "L" distance added past the intersection

var _debug_meshes: Array[MeshInstance3D] = []

func _ready() -> void:
	RoadGraph.graph_changed.connect(_rebuild_debug)
	# Call once on startup in case roads already exist
	call_deferred("_rebuild_debug")

func _rebuild_debug() -> void:
	for m in _debug_meshes:
		if is_instance_valid(m):
			m.queue_free()
	_debug_meshes.clear()
	
	for node in RoadGraph.nodes:
		var ends: Array = node.segment_ends
		if ends.size() < 2:
			continue
			
		# Draw the node itself (Yellow)
		_spawn_sphere(node.position, Color.YELLOW, 0.6)
		
		# Calculate the angle and trims for all roads at this node
		for e1 in ends:
			var s1: RoadSegment = e1["segment"]
			var is_start1: bool = e1["is_start"]
			if s1 == null or s1.curve == null: continue
			
			# Get the direction of this road pointing AWAY from the node
			var t1: Vector3 = _get_outward_dir(s1, is_start1)
			
			var max_angle: float = 0.0
			for e2 in ends:
				if e1 == e2: continue
				var s2: RoadSegment = e2["segment"]
				var is_start2: bool = e2["is_start"]
				if s2 == null or s2.curve == null: continue
				
				var t2: Vector3 = _get_outward_dir(s2, is_start2)
				var ang: float = t1.angle_to(t2)
				if ang > max_angle:
					max_angle = ang
					
			# Calculate L based on the angle (similar to LaneBuilder)
			var interior_angle: float = PI - max_angle
			if interior_angle < 0.1: interior_angle = 0.1
			if interior_angle > PI - 0.1: interior_angle = PI - 0.1
			
			var factor: float = 1.0 / tan(interior_angle * 0.5) + 1.5
			factor = clampf(factor, 1.5, 5.0)
			
			var hw: float = s1.road_type.total_width() * 0.5
			var L: float = factor * hw
			
			# Draw the red trim line along s1
			_draw_trim_line(s1, is_start1, L, hw, Color.RED)

func _get_outward_dir(seg: RoadSegment, is_start: bool) -> Vector3:
	var L := seg.curve.get_baked_length()
	if L < 0.1: return Vector3.ZERO
	var t: Vector3
	if is_start:
		t = seg.curve.sample_baked(minf(0.1, L)) - seg.curve.sample_baked(0.0)
	else:
		t = seg.curve.sample_baked(L) - seg.curve.sample_baked(maxf(0.0, L - 0.1))
	t.y = 0.0
	t = t.normalized()
	return -t if is_start else t

func _draw_trim_line(seg: RoadSegment, is_start: bool, L: float, hw: float, color: Color) -> void:
	var curve_len := seg.curve.get_baked_length()
	var dist := L if is_start else curve_len - L
	if dist < 0.0 or dist > curve_len: return
	
	var p := seg.curve.sample_baked(dist)
	var p_next := seg.curve.sample_baked(minf(dist + 0.1, curve_len))
	var p_prev := seg.curve.sample_baked(maxf(dist - 0.1, 0.0))
	
	var dir := (p_next - p_prev).normalized()
	var right := Vector3.UP.cross(dir).normalized()
	
	var left_pt := p - right * hw
	var right_pt := p + right * hw
	
	_spawn_line(left_pt, right_pt, color, 0.2)
	_spawn_sphere(left_pt, color, 0.3)
	_spawn_sphere(right_pt, color, 0.3)

func _spawn_sphere(pos: Vector3, color: Color, radius: float) -> void:
	var mesh_inst = MeshInstance3D.new()
	var sphere = SphereMesh.new()
	sphere.radius = radius
	sphere.height = radius * 2.0
	mesh_inst.mesh = sphere
	var mat = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.no_depth_test = true # Make sure it draws on top of roads
	mesh_inst.material_override = mat
	mesh_inst.position = pos + Vector3(0, 0.5, 0) # Lift slightly so it's visible
	add_child(mesh_inst)
	_debug_meshes.append(mesh_inst)

func _spawn_line(from: Vector3, to: Vector3, color: Color, thickness: float) -> void:
	var dist = from.distance_to(to)
	if dist < 0.1: return
	var mesh_inst = MeshInstance3D.new()
	var cyl = CylinderMesh.new()
	cyl.top_radius = thickness
	cyl.bottom_radius = thickness
	cyl.height = 1.0
	mesh_inst.mesh = cyl
	var mat = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.no_depth_test = true # Make sure it draws on top of roads
	mesh_inst.material_override = mat
	
	mesh_inst.position = (from + to) * 0.5 + Vector3(0, 0.5, 0)
	mesh_inst.scale = Vector3(1, dist, 1)
	mesh_inst.transform.basis = Basis.looking_at((to - from).normalized(), Vector3.UP)
	mesh_inst.rotate_object_local(Vector3.RIGHT, PI / 2.0)
	add_child(mesh_inst)
	_debug_meshes.append(mesh_inst)
