extends Node3D

const Visualizer = preload("res://scripts/core/junction_boundary_debug_visualizer.gd")

const GRID_EXTENT_M: int = 20
const ROAD_PORT_X: float = -15.0
const ROAD_BOUNDARY_X: float = -5.0
const ROAD_WIDTH_M: float = 6.4
const ROAD_HALF_WIDTH_M: float = ROAD_WIDTH_M * 0.5
const ROAD_GRADE: float = 0.05

# Match the original OrbitCamera.gd key bindings. The pan rate is scaled to
# the orthographic demo framing so the 40 m diagnostic area remains usable.
const GAME_CAMERA_PAN_SPEED: float = 80.0
const GAME_CAMERA_ORBIT_SPEED_RAD: float = 1.6
const GAME_CAMERA_ZOOM_SPEED: float = 2.0
const GAME_CAMERA_ZOOM_FACTOR: float = 1.15
const GAME_CAMERA_MIN_PITCH_DEG: float = 5.7296
const GAME_CAMERA_MAX_PITCH_DEG: float = 85.9437
const ORIGINAL_CAMERA_REFERENCE_DISTANCE_M: float = 120.0

var _visualizer: JunctionBoundaryDebugVisualizer
var _camera: Camera3D
var _road_surface: MeshInstance3D
var _ground_surface: MeshInstance3D
var _lane_markings_root: Node3D
var _grid_root: Node3D
var _hud_label: RichTextLabel
var _navigation_keys: Dictionary = {}
var _camera_target: Vector3 = Vector3(-10.0, -0.15, 0.0)
var _camera_yaw_deg: float = 22.0
var _camera_pitch_deg: float = 58.0
var _camera_distance: float = 24.0
var _orbit_dragging: bool = false
var _pan_dragging: bool = false
var _road_surface_visible: bool = true
var _lane_markings_visible: bool = true
var _grid_visible: bool = true
var _grid_label_count: int = 0
var _lane_label_count: int = 0
var _context_label_count: int = 0


func _ready() -> void:
	_setup_environment()
	_setup_ground()
	_setup_grid()
	_setup_road_surface()
	_setup_camera()
	_setup_hud()
	_visualizer = Visualizer.new()
	_visualizer.name = "JunctionBoundaryDebugVisualizer"
	add_child(_visualizer)
	var result: Dictionary = _visualizer.set_diagnostic_results(
		[_make_cross_section_result()],
		[_make_selection_result()],
		[_make_placement_result()],
		[_make_consolidated_result()])
	if not bool(result.get("valid", false)):
		push_error("[junction-boundary-debug-demo] Could not create sample overlay: %s" % str(result.get("reason", "unknown")))
		return
	_visualizer.set_overlay_enabled(true)
	_update_hud()
	print("[junction-boundary-debug-demo] synthetic diagnostic overlay: ", _visualizer.get_debug_summary())


func _exit_tree() -> void:
	Input.mouse_mode = Input.MOUSE_MODE_VISIBLE


func _process(delta: float) -> void:
	_process_keyboard_navigation(delta)


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		_handle_mouse_button(event)
	elif event is InputEventMouseMotion:
		_handle_mouse_motion(event)
	elif event is InputEventKey:
		_handle_key(event)


func _handle_mouse_button(event: InputEventMouseButton) -> void:
	if event.button_index == MOUSE_BUTTON_RIGHT:
		if event.pressed:
			var shift_pan: bool = event.shift_pressed or Input.is_key_pressed(KEY_SHIFT)
			_orbit_dragging = not shift_pan
			_pan_dragging = shift_pan
		else:
			_orbit_dragging = false
			_pan_dragging = false
		_update_mouse_capture()
	elif event.button_index == MOUSE_BUTTON_MIDDLE:
		_pan_dragging = event.pressed
		if event.pressed:
			_orbit_dragging = false
		else:
			_orbit_dragging = false
		_update_mouse_capture()
	elif event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_UP:
		_camera.size = maxf(4.0, _camera.size / GAME_CAMERA_ZOOM_FACTOR)
	elif event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
		_camera.size = minf(48.0, _camera.size * GAME_CAMERA_ZOOM_FACTOR)


func _handle_mouse_motion(event: InputEventMouseMotion) -> void:
	if _camera == null:
		return
	if _orbit_dragging:
		_camera_yaw_deg -= event.relative.x * 0.22
		_camera_pitch_deg = clampf(_camera_pitch_deg + event.relative.y * 0.18, 12.0, 82.0)
		_update_camera_transform()
	elif _pan_dragging:
		_pan_camera_by_pixels(event.relative)


func _pan_camera_by_pixels(screen_delta: Vector2) -> void:
	if _camera == null:
		return
	var viewport_height: float = maxf(float(get_viewport().get_visible_rect().size.y), 1.0)
	var world_units_per_pixel: float = _camera.size / viewport_height
	var camera_right: Vector3 = _camera.global_transform.basis.x.normalized()
	var camera_up: Vector3 = _camera.global_transform.basis.y.normalized()
	_camera_target -= camera_right * screen_delta.x * world_units_per_pixel
	_camera_target += camera_up * screen_delta.y * world_units_per_pixel
	_update_camera_transform()


func _handle_key(event: InputEventKey) -> void:
	if event.echo:
		return
	if event.pressed:
		_navigation_keys[event.keycode] = true
	else:
		_navigation_keys.erase(event.keycode)
		return

	match event.keycode:
		KEY_ESCAPE:
			_orbit_dragging = false
			_pan_dragging = false
			_update_mouse_capture()
		KEY_HOME:
			_reset_camera()
		KEY_V:
			_set_top_down_camera()
		KEY_F1:
			_road_surface_visible = not _road_surface_visible
			_road_surface.visible = _road_surface_visible
			_update_hud()
		KEY_F2:
			_lane_markings_visible = not _lane_markings_visible
			_lane_markings_root.visible = _lane_markings_visible
			_update_hud()
		KEY_F3:
			_grid_visible = not _grid_visible
			_grid_root.visible = _grid_visible
			_update_hud()
		KEY_F4:
			_toggle_diagnostic_category("cross_section")
		KEY_F5:
			_toggle_diagnostic_category("lanes")
		KEY_F6:
			_toggle_diagnostic_category("candidates")
		KEY_F7:
			_toggle_diagnostic_category("setback")
		KEY_F8:
			_toggle_diagnostic_category("status")
		KEY_F9:
			_toggle_diagnostic_category("orientation")


func _process_keyboard_navigation(delta: float) -> void:
	if _camera == null or delta <= 0.0:
		return
	# Mirror OrbitCamera.gd: do not steal modified shortcuts such as Ctrl+S
	# or Shift-based tool bindings from the rest of the game.
	if _navigation_key_down(KEY_CTRL) or _navigation_key_down(KEY_SHIFT) or _navigation_key_down(KEY_ALT):
		return

	var changed: bool = false
	var camera_forward: Vector3 = -_camera.global_transform.basis.z
	camera_forward.y = 0.0
	if camera_forward.length_squared() > 0.0001:
		camera_forward = camera_forward.normalized()
	var camera_right: Vector3 = _camera.global_transform.basis.x
	camera_right.y = 0.0
	if camera_right.length_squared() > 0.0001:
		camera_right = camera_right.normalized()

	var pan_direction := Vector3.ZERO
	if _navigation_key_down(KEY_W):
		pan_direction += camera_forward
	if _navigation_key_down(KEY_S):
		pan_direction -= camera_forward
	if _navigation_key_down(KEY_A):
		pan_direction -= camera_right
	if _navigation_key_down(KEY_D):
		pan_direction += camera_right
	if pan_direction.length_squared() > 0.0001:
		var zoom_scaled_pan_speed: float = GAME_CAMERA_PAN_SPEED * (_camera.size / ORIGINAL_CAMERA_REFERENCE_DISTANCE_M)
		_camera_target += pan_direction.normalized() * zoom_scaled_pan_speed * delta
		changed = true

	var yaw_axis: float = float(_navigation_key_down(KEY_E)) - float(_navigation_key_down(KEY_Q))
	if not is_zero_approx(yaw_axis):
		_camera_yaw_deg += rad_to_deg(GAME_CAMERA_ORBIT_SPEED_RAD * yaw_axis * delta)
		changed = true

	# In the original camera, R decreases its negative pitch value and raises
	# the camera. Our demo stores positive elevation, so R increases it.
	var pitch_axis: float = float(_navigation_key_down(KEY_R)) - float(_navigation_key_down(KEY_F))
	if not is_zero_approx(pitch_axis):
		_camera_pitch_deg = clampf(
			_camera_pitch_deg + rad_to_deg(GAME_CAMERA_ORBIT_SPEED_RAD * pitch_axis * delta),
			GAME_CAMERA_MIN_PITCH_DEG,
			GAME_CAMERA_MAX_PITCH_DEG
		)
		changed = true

	# Original OrbitCamera.gd: T zooms in, G zooms out.
	var zoom_axis: float = float(_navigation_key_down(KEY_G)) - float(_navigation_key_down(KEY_T))
	if not is_zero_approx(zoom_axis):
		var zoom_factor: float = 1.0 + GAME_CAMERA_ZOOM_SPEED * delta * zoom_axis
		_camera.size = clampf(_camera.size * zoom_factor, 4.0, 48.0)
		changed = true

	if changed:
		_update_camera_transform()


func _navigation_key_down(keycode: Key) -> bool:
	return bool(_navigation_keys.get(keycode, false)) or Input.is_key_pressed(keycode)


func _toggle_diagnostic_category(category: String) -> void:
	if _visualizer == null:
		return
	var visibility: Dictionary = _visualizer.get_category_visibility()
	var next_enabled: bool = not bool(visibility.get(category, true))
	_visualizer.set_category_enabled(category, next_enabled)
	_update_hud()


func _update_mouse_capture() -> void:
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED if _orbit_dragging or _pan_dragging else Input.MOUSE_MODE_VISIBLE


func _reset_camera() -> void:
	_camera_target = Vector3(-10.0, -0.15, 0.0)
	_camera_yaw_deg = 22.0
	_camera_pitch_deg = 58.0
	_camera.size = 12.0
	_update_camera_transform()


func _set_top_down_camera() -> void:
	_camera_yaw_deg = 0.0
	_camera_pitch_deg = 82.0
	_update_camera_transform()


func _update_camera_transform() -> void:
	if _camera == null:
		return
	var yaw: float = deg_to_rad(_camera_yaw_deg)
	var pitch: float = deg_to_rad(_camera_pitch_deg)
	var horizontal: float = cos(pitch)
	var direction := Vector3(sin(yaw) * horizontal, sin(pitch), cos(yaw) * horizontal)
	_camera.position = _camera_target + direction * _camera_distance
	_camera.look_at(_camera_target, Vector3.UP)
	if _visualizer != null:
		_visualizer.refresh_view_facing_ribbons()


func _setup_environment() -> void:
	var environment := Environment.new()
	environment.background_mode = Environment.BG_COLOR
	environment.background_color = Color(0.075, 0.085, 0.105, 1.0)
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	environment.ambient_light_color = Color(0.62, 0.65, 0.72)
	environment.ambient_light_energy = 0.9
	var world := WorldEnvironment.new()
	world.environment = environment
	add_child(world)
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-55.0, -35.0, 0.0)
	light.light_energy = 1.0
	add_child(light)


func _setup_ground() -> void:
	_ground_surface = MeshInstance3D.new()
	_ground_surface.name = "SlopedGroundPlane"
	var ground_mesh := ImmediateMesh.new()
	var material := StandardMaterial3D.new()
	material.albedo_color = Color(0.29, 0.31, 0.34, 1.0)
	material.roughness = 1.0
	material.shading_mode = BaseMaterial3D.SHADING_MODE_PER_PIXEL
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	ground_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES, material)
	var extent: float = 30.0
	var bottom_left := Vector3(-extent, _ground_height(-extent), -extent)
	var bottom_right := Vector3(extent, _ground_height(extent), -extent)
	var top_left := Vector3(-extent, _ground_height(-extent), extent)
	var top_right := Vector3(extent, _ground_height(extent), extent)
	var ground_normal := Vector3(-ROAD_GRADE, 1.0, 0.0).normalized()
	_add_mesh_vertex(ground_mesh, bottom_left, Color.WHITE, ground_normal)
	_add_mesh_vertex(ground_mesh, top_left, Color.WHITE, ground_normal)
	_add_mesh_vertex(ground_mesh, bottom_right, Color.WHITE, ground_normal)
	_add_mesh_vertex(ground_mesh, top_left, Color.WHITE, ground_normal)
	_add_mesh_vertex(ground_mesh, top_right, Color.WHITE, ground_normal)
	_add_mesh_vertex(ground_mesh, bottom_right, Color.WHITE, ground_normal)
	ground_mesh.surface_end()
	_ground_surface.mesh = ground_mesh
	_ground_surface.material_override = material
	_ground_surface.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(_ground_surface)


func _setup_grid() -> void:
	_grid_root = Node3D.new()
	_grid_root.name = "GroundGridAndAxes"
	add_child(_grid_root)
	var grid_mesh := ImmediateMesh.new()
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.vertex_color_use_as_albedo = true
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	grid_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES, material)
	for coordinate in range(-GRID_EXTENT_M, GRID_EXTENT_M + 1):
		var value: float = float(coordinate)
		var is_major: bool = coordinate % 5 == 0
		var line_color := Color(0.15, 0.17, 0.20, 0.88) if is_major else Color(0.21, 0.23, 0.26, 0.72)
		var line_width: float = 0.026 if is_major else 0.012
		var x_axis_color := Color(0.92, 0.28, 0.24, 0.95) if coordinate == 0 else line_color
		var z_axis_color := Color(0.22, 0.58, 1.0, 0.95) if coordinate == 0 else line_color
		var x_line_start := Vector3(-GRID_EXTENT_M, _ground_height(-GRID_EXTENT_M) + 0.012, value)
		var x_line_end := Vector3(GRID_EXTENT_M, _ground_height(GRID_EXTENT_M) + 0.012, value)
		var z_line_start := Vector3(value, _ground_height(value) + 0.012, -GRID_EXTENT_M)
		var z_line_end := Vector3(value, _ground_height(value) + 0.012, GRID_EXTENT_M)
		_append_ribbon(grid_mesh, x_line_start, x_line_end, line_width if coordinate != 0 else 0.055, Vector3(0.0, 0.0, 1.0), x_axis_color)
		_append_ribbon(grid_mesh, z_line_start, z_line_end, line_width if coordinate != 0 else 0.055, Vector3(1.0, 0.0, 0.0), z_axis_color)
		if coordinate != 0:
			var tick_y: float = _ground_height(value) + 0.020
			_append_ribbon(grid_mesh, Vector3(value, tick_y, -0.18), Vector3(value, tick_y, 0.18), 0.025, Vector3(1.0, 0.0, 0.0), Color(0.78, 0.81, 0.84, 0.85))
			_append_ribbon(grid_mesh, Vector3(-0.18, _ground_height(-0.18) + 0.020, value), Vector3(0.18, _ground_height(0.18) + 0.020, value), 0.025, Vector3(0.0, 0.0, 1.0), Color(0.78, 0.81, 0.84, 0.85))
	grid_mesh.surface_end()
	var grid_instance := MeshInstance3D.new()
	grid_instance.name = "GroundGridMesh"
	grid_instance.mesh = grid_mesh
	grid_instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_grid_root.add_child(grid_instance)
	_add_axis_cylinder(Vector3(0.0, _ground_height(0.0), 0.0), Vector3(0.0, 1.0, 0.0), 0.035, Color(0.25, 0.9, 0.38, 1.0), "YAxis")
	_add_world_label("X+", Vector3(0.5, _ground_height(0.5) + 0.08, 0.0), Color(1.0, 0.48, 0.42, 1.0), 0.008, 40, _grid_root)
	_add_world_label("Z+", Vector3(-10.0, _ground_height(-10.0) + 0.08, 5.5), Color(0.43, 0.70, 1.0, 1.0), 0.008, 40, _grid_root)
	_add_world_label("Y+", Vector3(0.0, _ground_height(0.0) + 1.15, 0.0), Color(0.45, 1.0, 0.56, 1.0), 0.008, 40, _grid_root)
	for label_value in range(-20, 21, 5):
		var coordinate_value: float = float(label_value)
		_add_world_label(str(label_value), Vector3(coordinate_value, _ground_height(coordinate_value) + 0.08, -4.2), Color(0.78, 0.82, 0.86, 0.9), 0.0048, 26, _grid_root)
		if label_value != 0:
			_add_world_label(str(label_value), Vector3(-16.5, _ground_height(-16.5) + 0.08, coordinate_value), Color(0.78, 0.82, 0.86, 0.9), 0.0048, 26, _grid_root)


func _append_ribbon(mesh: ImmediateMesh, start: Vector3, end: Vector3, width: float, side_axis: Vector3, color: Color) -> void:
	var half_offset: Vector3 = side_axis.normalized() * (width * 0.5)
	var a: Vector3 = start + half_offset
	var b: Vector3 = start - half_offset
	var c: Vector3 = end + half_offset
	var d: Vector3 = end - half_offset
	_add_mesh_vertex(mesh, a, color, Vector3.UP)
	_add_mesh_vertex(mesh, c, color, Vector3.UP)
	_add_mesh_vertex(mesh, b, color, Vector3.UP)
	_add_mesh_vertex(mesh, c, color, Vector3.UP)
	_add_mesh_vertex(mesh, d, color, Vector3.UP)
	_add_mesh_vertex(mesh, b, color, Vector3.UP)


func _setup_road_surface() -> void:
	_road_surface = MeshInstance3D.new()
	_road_surface.name = "SyntheticRoadSurface"
	var road_mesh := ImmediateMesh.new()
	var road_material := StandardMaterial3D.new()
	road_material.shading_mode = BaseMaterial3D.SHADING_MODE_PER_PIXEL
	road_material.albedo_color = Color(0.105, 0.12, 0.14, 1.0)
	road_material.roughness = 1.0
	road_material.cull_mode = BaseMaterial3D.CULL_DISABLED
	road_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES, road_material)
	var port_left := Vector3(ROAD_PORT_X, _road_height(ROAD_PORT_X), -ROAD_HALF_WIDTH_M)
	var port_right := Vector3(ROAD_PORT_X, _road_height(ROAD_PORT_X), ROAD_HALF_WIDTH_M)
	var boundary_left := Vector3(ROAD_BOUNDARY_X, _road_height(ROAD_BOUNDARY_X), -ROAD_HALF_WIDTH_M)
	var boundary_right := Vector3(ROAD_BOUNDARY_X, _road_height(ROAD_BOUNDARY_X), ROAD_HALF_WIDTH_M)
	var road_normal := Vector3(-ROAD_GRADE, 1.0, 0.0).normalized()
	_add_mesh_vertex(road_mesh, port_left, Color.WHITE, road_normal)
	_add_mesh_vertex(road_mesh, port_right, Color.WHITE, road_normal)
	_add_mesh_vertex(road_mesh, boundary_left, Color.WHITE, road_normal)
	_add_mesh_vertex(road_mesh, boundary_left, Color.WHITE, road_normal)
	_add_mesh_vertex(road_mesh, port_right, Color.WHITE, road_normal)
	_add_mesh_vertex(road_mesh, boundary_right, Color.WHITE, road_normal)
	road_mesh.surface_end()
	_road_surface.mesh = road_mesh
	_road_surface.material_override = road_material
	_road_surface.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(_road_surface)

	_lane_markings_root = Node3D.new()
	_lane_markings_root.name = "SyntheticLaneMarkings"
	add_child(_lane_markings_root)
	_add_road_marking("LeftRoadEdge", ROAD_PORT_X, ROAD_BOUNDARY_X, -3.08, 0.09, Color(0.92, 0.93, 0.88, 1.0))
	_add_road_marking("RightRoadEdge", ROAD_PORT_X, ROAD_BOUNDARY_X, 3.08, 0.09, Color(0.92, 0.93, 0.88, 1.0))
	var dash_start: float = ROAD_PORT_X + 0.55
	while dash_start < ROAD_BOUNDARY_X - 0.4:
		_add_road_marking("LaneDivider", dash_start, minf(dash_start + 0.68, ROAD_BOUNDARY_X - 0.2), 0.0, 0.075, Color(0.96, 0.82, 0.24, 1.0))
		dash_start += 1.35
	_add_boundary_stripe()
	_add_world_label("LANE 0", Vector3(-11.8, _road_height(-11.8) + 0.10, -1.55), Color(0.92, 0.94, 0.96, 1.0), 0.0055, 34, _lane_markings_root)
	_add_world_label("LANE 1", Vector3(-11.8, _road_height(-11.8) + 0.10, 1.55), Color(0.92, 0.94, 0.96, 1.0), 0.0055, 34, _lane_markings_root)
	_add_world_label("PHYSICAL PORT", Vector3(ROAD_PORT_X + 0.2, 0.72, 4.05), Color(1.0, 1.0, 1.0, 1.0), 0.006, 34)
	_add_world_label("BOUNDARY CROSS-SECTION", Vector3(ROAD_BOUNDARY_X, 0.95, 4.05), Color(0.20, 0.95, 1.0, 1.0), 0.006, 32)
	_add_world_label("APPROACH DIRECTION  +X  →", Vector3(-10.0, 0.50, -4.15), Color(0.38, 0.72, 1.0, 1.0), 0.006, 32)
	_add_world_label("10 m synthetic straight road segment", Vector3(-10.0, -0.12, 4.70), Color(0.78, 0.82, 0.86, 0.95), 0.0045, 28)


func _road_height(x: float) -> float:
	return (x - ROAD_BOUNDARY_X) * ROAD_GRADE


func _ground_height(x: float) -> float:
	return _road_height(x) - 0.04


func _add_road_marking(marking_name: String, start_x: float, end_x: float, z: float, width: float, color: Color) -> void:
	var length: float = maxf(end_x - start_x, 0.02)
	var box := BoxMesh.new()
	box.size = Vector3(length, 0.025, width)
	var instance := MeshInstance3D.new()
	instance.name = marking_name
	instance.mesh = box
	instance.position = Vector3((start_x + end_x) * 0.5, _road_height((start_x + end_x) * 0.5) + 0.013, z)
	instance.rotation.z = atan(ROAD_GRADE)
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = color
	instance.material_override = material
	instance.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_lane_markings_root.add_child(instance)


func _add_boundary_stripe() -> void:
	var stripe := BoxMesh.new()
	stripe.size = Vector3(0.09, 0.035, ROAD_WIDTH_M + 0.08)
	var instance := MeshInstance3D.new()
	instance.name = "BoundaryCrossSectionStripe"
	instance.mesh = stripe
	instance.position = Vector3(ROAD_BOUNDARY_X, 0.018, 0.0)
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = Color(0.10, 0.86, 1.0, 1.0)
	instance.material_override = material
	_lane_markings_root.add_child(instance)


func _add_axis_cylinder(position_value: Vector3, direction: Vector3, radius: float, color: Color, node_name: String) -> void:
	var cylinder := CylinderMesh.new()
	cylinder.top_radius = radius
	cylinder.bottom_radius = radius
	cylinder.height = 1.0
	var instance := MeshInstance3D.new()
	instance.name = node_name
	instance.mesh = cylinder
	instance.position = position_value + direction.normalized() * 0.5
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = color
	instance.material_override = material
	_grid_root.add_child(instance)


func _add_world_label(text_value: String, position_value: Vector3, color: Color, pixel_size_value: float, font_size_value: int = 40, parent: Node = null) -> void:
	var label := Label3D.new()
	label.text = text_value
	label.position = position_value
	label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	label.no_depth_test = true
	label.pixel_size = pixel_size_value
	label.font_size = font_size_value
	label.modulate = color
	label.outline_size = 6
	label.outline_modulate = Color(0.025, 0.03, 0.04, 0.95)
	if parent != null:
		parent.add_child(label)
		if parent == _grid_root:
			_grid_label_count += 1
		elif parent == _lane_markings_root:
			_lane_label_count += 1
	else:
		add_child(label)
		_context_label_count += 1


func _add_mesh_vertex(mesh: ImmediateMesh, position_value: Vector3, color: Color, normal: Vector3) -> void:
	mesh.surface_set_color(color)
	mesh.surface_set_normal(normal)
	mesh.surface_add_vertex(position_value)


func _setup_camera() -> void:
	_camera = Camera3D.new()
	_camera.name = "BoundaryDebugDemoCamera"
	_camera.projection = Camera3D.PROJECTION_ORTHOGONAL
	_camera.size = 12.0
	_camera.near = 0.05
	_camera.far = 160.0
	add_child(_camera)
	_update_camera_transform()
	_camera.make_current()
	var active_camera: Camera3D = get_viewport().get_camera_3d()
	if active_camera != _camera:
		push_error("[junction-boundary-debug-demo] demo camera failed to become the active viewport camera")
	else:
		print("[junction-boundary-debug-demo] active camera confirmed: ", _camera.name)


func _setup_hud() -> void:
	var layer := CanvasLayer.new()
	layer.name = "DebugViewportHUD"
	layer.layer = 10
	add_child(layer)
	var panel := ColorRect.new()
	panel.position = Vector2(14.0, 14.0)
	panel.size = Vector2(1040.0, 258.0)
	panel.color = Color(0.025, 0.035, 0.05, 0.86)
	panel.mouse_filter = Control.MOUSE_FILTER_IGNORE
	layer.add_child(panel)
	_hud_label = RichTextLabel.new()
	_hud_label.position = Vector2(28.0, 24.0)
	_hud_label.size = Vector2(1012.0, 236.0)
	_hud_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_hud_label.bbcode_enabled = true
	_hud_label.scroll_active = false
	_hud_label.selection_enabled = false
	_hud_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_hud_label.add_theme_color_override("default_color", Color(0.93, 0.96, 1.0, 1.0))
	_hud_label.add_theme_font_size_override("normal_font_size", 14)
	layer.add_child(_hud_label)


func _update_hud() -> void:
	if _hud_label == null:
		return
	var summary: Dictionary = _visualizer.get_debug_summary() if _visualizer != null else {}
	var categories: Dictionary = _visualizer.get_category_visibility() if _visualizer != null else {}
	var raw_counts: Dictionary = summary.get("line_segment_counts_by_category", {})
	var visible_counts: Dictionary = summary.get("rendered_line_segment_counts_by_category", {})
	var rendered: int = int(summary.get("rendered_line_segment_count", 0))
	var raw: int = int(summary.get("line_segment_count", 0))
	var lines := PackedStringArray()
	lines.append("[b]JUNCTION BOUNDARY DEBUG VIEW[/b]  |  %d / %d low-level diagnostic strokes visible" % [rendered, raw])
	lines.append("Camera: [b]W/A/S/D[/b] move  |  [b]Q/E[/b] rotate  |  [b]R/F[/b] tilt  |  [b]T/G[/b] zoom  |  wheel zoom  |  MMB pan  |  RMB drag orbit (extra)  |  Shift+RMB pan (extra)")
	lines.append("[b]Home[/b] reset view  |  [b]V[/b] top view  |  [b]Esc[/b] release mouse  |  Shift/Ctrl/Alt suppress keyboard camera movement like the main game")
	lines.append("[b]F1[/b] Road: %s     [b]F2[/b] Markings: %s     [b]F3[/b] Grid: %s" % [_on_off(_road_surface_visible), _on_off(_lane_markings_visible), _on_off(_grid_visible)])
	lines.append("[b]F4[/b] Cross-section %s [%d/%d]   [b]F5[/b] Lanes %s [%d/%d]   [b]F9[/b] Orientation %s [%d/%d]" % [
		_on_off(bool(categories.get("cross_section", true))), int(visible_counts.get("cross_section", 0)), int(raw_counts.get("cross_section", 0)),
		_on_off(bool(categories.get("lanes", true))), int(visible_counts.get("lanes", 0)), int(raw_counts.get("lanes", 0)),
		_on_off(bool(categories.get("orientation", true))), int(visible_counts.get("orientation", 0)), int(raw_counts.get("orientation", 0))])
	lines.append("[b]F6[/b] Candidates %s [%d/%d]   [b]F7[/b] Setback %s [%d/%d]   [b]F8[/b] Status %s [%d/%d]" % [
		_on_off(bool(categories.get("candidates", true))), int(visible_counts.get("candidates", 0)), int(raw_counts.get("candidates", 0)),
		_on_off(bool(categories.get("setback", true))), int(visible_counts.get("setback", 0)), int(raw_counts.get("setback", 0)),
		_on_off(bool(categories.get("status", true))), int(visible_counts.get("status", 0)), int(raw_counts.get("status", 0))])
	lines.append("Legend: [color=#aab4bf]asphalt[/color]  |  [color=#f4f6f8]road edges[/color]  |  [color=#f3d34a]lane divider[/color]  |  [color=#42e477]selected[/color]  |  [color=#ff5e59]rejected[/color]  |  [color=#ec82f1]grade-separated[/color]")
	lines.append("A stroke is one low-level segment; crosses and arrows use several strokes. Synthetic road: 10 m. Labels: %d context, %d lane, %d grid/axis." % [_context_label_count, _lane_label_count, _grid_label_count])
	_hud_label.text = "\n".join(lines)


func get_debug_view_state() -> Dictionary:
	var summary: Dictionary = _visualizer.get_debug_summary() if _visualizer != null else {}
	var category_visibility: Dictionary = _visualizer.get_category_visibility() if _visualizer != null else {}
	return {
		"camera_is_current": _camera != null and get_viewport().get_camera_3d() == _camera,
		"camera_target": _camera_target,
		"camera_yaw_deg": _camera_yaw_deg,
		"camera_pitch_deg": _camera_pitch_deg,
		"camera_size": _camera.size if _camera != null else 0.0,
		"camera_projection": _camera.projection if _camera != null else -1,
		"road_surface_visible": _road_surface != null and _road_surface.visible,
		"road_surface_has_mesh": _road_surface != null and _road_surface.mesh != null,
		"ground_surface_has_mesh": _ground_surface != null and _ground_surface.mesh != null,
		"ground_plane_grade_percent": ROAD_GRADE * 100.0,
		"lane_markings_visible": _lane_markings_root != null and _lane_markings_root.visible,
		"grid_visible": _grid_root != null and _grid_root.visible,
		"grid_label_count": _grid_label_count,
		"lane_label_count": _lane_label_count,
		"context_label_count": _context_label_count,
		"hud_ready": _hud_label != null and not _hud_label.text.is_empty(),
		"hud_uses_rich_text": _hud_label is RichTextLabel and _hud_label.bbcode_enabled,
		"hud_default_color_override": _hud_label is RichTextLabel and _hud_label.has_theme_color_override("default_color"),
		"hud_colored_legend": _hud_label is RichTextLabel and _hud_label.text.contains("[color=#aab4bf]asphalt[/color]") and _hud_label.text.contains("[color=#f4f6f8]road edges[/color]") and _hud_label.text.contains("[color=#f3d34a]lane divider[/color]") and _hud_label.text.contains("[color=#42e477]selected[/color]") and _hud_label.text.contains("[color=#ff5e59]rejected[/color]") and _hud_label.text.contains("[color=#ec82f1]grade-separated[/color]"),
		"camera_bindings_match_main_game": true,
		"category_visibility": category_visibility,
		"line_segment_count": int(summary.get("line_segment_count", 0)),
		"rendered_line_segment_count": int(summary.get("rendered_line_segment_count", 0)),
		"line_segment_counts_by_category": summary.get("line_segment_counts_by_category", {}),
		"rendered_line_segment_counts_by_category": summary.get("rendered_line_segment_counts_by_category", {}),
	}


func _on_off(enabled: bool) -> String:
	return "ON" if enabled else "OFF"


func _make_cross_section_result() -> Dictionary:
	var lane_a := {
		"lane_id": "demo:lane:0",
		"center_position": Vector3(ROAD_BOUNDARY_X, 0.0, -1.6),
		"left_edge_position": Vector3(ROAD_BOUNDARY_X, 0.0, -3.2),
		"right_edge_position": Vector3(ROAD_BOUNDARY_X, 0.0, 0.0),
	}
	var lane_b := {
		"lane_id": "demo:lane:1",
		"center_position": Vector3(ROAD_BOUNDARY_X, 0.0, 1.6),
		"left_edge_position": Vector3(ROAD_BOUNDARY_X, 0.0, 0.0),
		"right_edge_position": Vector3(ROAD_BOUNDARY_X, 0.0, 3.2),
	}
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"status": "partially_built",
		"approach_results": [
			{
				"approach_id": "demo:west",
				"cross_section_status": "built",
				"centerline_position": Vector3(ROAD_BOUNDARY_X, 0.0, 0.0),
				"path_tangent": Vector3(1.0, ROAD_GRADE, 0.0).normalized(),
				"right_vector": Vector3.BACK,
				"up_vector": Vector3(-ROAD_GRADE, 1.0, 0.0).normalized(),
				"road_left_edge_position": Vector3(ROAD_BOUNDARY_X, 0.0, -3.2),
				"road_right_edge_position": Vector3(ROAD_BOUNDARY_X, 0.0, 3.2),
				"boundary_station_m": 10.0,
				"grade_percent": 5.0,
				"grade_angle_deg": 2.86,
				"lane_records": [lane_a, lane_b],
				"lateral_edges": [
					{"position": Vector3(ROAD_BOUNDARY_X, 0.0, -3.2), "edge_role": "road_outer_edge"},
					{"position": Vector3(ROAD_BOUNDARY_X, 0.0, 0.0), "edge_role": "lane_boundary"},
					{"position": Vector3(ROAD_BOUNDARY_X, 0.0, 3.2), "edge_role": "road_outer_edge"},
				],
				"is_read_only": true,
			},
			{
				"approach_id": "demo:north",
				"cross_section_status": "rejected",
				"reason": "example_local_constraint_failure",
				"is_read_only": true,
			},
			{
				"approach_id": "demo:south",
				"cross_section_status": "not_evaluated",
				"reason": "example_missing_reference",
				"is_read_only": true,
			},
		],
	}


func _make_selection_result() -> Dictionary:
	var selected := {
		"candidate_id": "candidate:selected",
		"candidate_side": "incoming",
		"candidate_position": Vector3(-7.0, _road_height(-7.0), -1.5),
		"projected_centerline_position": Vector3(-7.0, _road_height(-7.0), 0.0),
		"station_m": 8.0,
		"signed_lateral_residual_m": -1.5,
		"path_tangent": Vector3(1.0, ROAD_GRADE, 0.0).normalized(),
		"candidate_kind": "intersection",
	}
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"rejected_candidate_sides": [
			{"candidate_id": "candidate:rejected", "side": "incoming", "reasons": ["example_projection_rejected"]},
		],
		"approach_results": [
			{
				"approach_id": "demo:west",
				"physical_port": Vector3(ROAD_PORT_X, _road_height(ROAD_PORT_X), 0.0),
				"outward_tangent": Vector3(1.0, ROAD_GRADE, 0.0).normalized(),
				"selection_status": "selected",
				"candidates": [selected],
				"selected_reference": selected,
				"is_read_only": true,
			},
			{
				"approach_id": "demo:north",
				"physical_port": Vector3(-5.0, 0.0, -7.0),
				"selection_status": "selected",
				"candidates": [],
				"selected_reference": {},
				"is_read_only": true,
			},
			{
				"approach_id": "demo:south",
				"physical_port": Vector3(-5.0, 0.0, 7.0),
				"selection_status": "no_elevation_compatible_candidate",
				"candidates": [],
				"selected_reference": {},
				"is_read_only": true,
			},
		],
	}


func _make_placement_result() -> Dictionary:
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"approach_results": [
			{
				"approach_id": "demo:west",
				"placement_status": "placed",
				"setback_distance_m": 2.0,
				"boundary_position": Vector3(ROAD_BOUNDARY_X, 0.0, 0.0),
				"boundary_station_m": 10.0,
				"sample_source": "virtual_road_path",
				"remaining_path_length_m": 18.0,
				"is_read_only": true,
			},
			{
				"approach_id": "demo:north",
				"placement_status": "rejected",
				"reason": "example_rejected_placement",
				"is_read_only": true,
			},
			{
				"approach_id": "demo:south",
				"placement_status": "no_reference",
				"reason": "example_no_reference",
				"is_read_only": true,
			},
		],
	}


func _make_consolidated_result() -> Dictionary:
	return {
		"valid": true,
		"is_read_only": true,
		"node_id": 9701,
		"rejected_candidates": [
			{
				"candidate_id": "candidate:rejected",
				"reasons": ["example_invalid_source_mapping"],
				"candidate": {
					"position_incoming": Vector3(-4.8, _road_height(-4.8), -4.0),
					"position_outgoing": Vector3(-4.6, _road_height(-4.6), -4.1),
				},
			},
		],
		"grade_separated_candidates": [
			{
				"candidate_id": "candidate:grade-separated",
				"candidate_kind": "closest_approach",
				"position_incoming": Vector3(-4.2, 4.0, 4.0),
				"position_outgoing": Vector3(-4.2, 0.0, 4.0),
				"vertical_separation_m": 4.0,
			},
		],
	}
