extends SceneTree

const DemoScene = preload("res://scenes/test_junction_boundary_debug_visualizer.tscn")

var _failures: int = 0
var _demo: Node


func _initialize() -> void:
	call_deferred("_run")


func _run() -> void:
	_demo = DemoScene.instantiate()
	root.add_child(_demo)
	await process_frame
	_test_demo_creates_a_recognizable_road_view()
	_test_category_stroke_counts_account_for_total()
	_test_middle_mouse_pans_the_camera()
	_test_shift_right_mouse_also_pans_the_camera()
	_test_wasd_moves_in_the_same_camera_relative_directions_as_main_game()
	_test_qe_rotate_and_rf_tilt_match_main_game_bindings()
	_test_tg_zoom_matches_main_game_bindings()
	_test_shift_ctrl_alt_suppress_keyboard_camera_navigation()
	_test_right_mouse_orbits_the_camera_as_an_extra_control()
	_test_mouse_wheel_zoom_and_home_reset()
	_test_top_down_view_can_be_selected_with_v()
	_test_function_keys_toggle_visual_layers_without_stealing_road_type_keys()
	_test_legend_uses_coloured_rich_text()
	_demo.queue_free()
	await process_frame
	Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
	if _failures == 0:
		print("[junction_boundary_debug_viewport_demo] PASS: all tests passed")
		quit(0)
	else:
		push_error("[junction_boundary_debug_viewport_demo] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _test_demo_creates_a_recognizable_road_view() -> void:
	var state: Dictionary = _get_state()
	_expect(bool(state.get("camera_is_current", false)), "demo camera becomes the active viewport camera")
	_expect(bool(state.get("road_surface_has_mesh", false)), "demo includes a filled synthetic road surface")
	_expect(bool(state.get("ground_surface_has_mesh", false)), "demo includes a continuous sloped ground reference plane")
	_expect(is_equal_approx(float(state.get("ground_plane_grade_percent", 0.0)), 5.0), "ground reference shares the demo road's five-percent grade")
	_expect(bool(state.get("road_surface_visible", false)), "road surface is visible by default")
	_expect(bool(state.get("lane_markings_visible", false)), "lane markings are visible by default")
	_expect(bool(state.get("grid_visible", false)), "ground grid and axes are visible by default")
	_expect(bool(state.get("hud_ready", false)), "navigation and visibility controls are shown in the HUD")
	_expect(bool(state.get("camera_bindings_match_main_game", false)), "demo declares parity with the original main-game camera bindings")
	_expect(int(state.get("line_segment_count", 0)) > 20, "diagnostic strokes are loaded behind the recognizable road context")
	_expect(int(state.get("lane_label_count", 0)) >= 2, "both lane labels are present in the road context")
	_expect(int(state.get("context_label_count", 0)) >= 4, "port, boundary and direction labels are present")
	_expect(int(state.get("camera_projection", -1)) == Camera3D.PROJECTION_ORTHOGONAL, "demo starts in orthographic projection")
	_expect(is_equal_approx(float(state.get("camera_size", 0.0)), 12.0), "initial camera framing starts at the closer default zoom")
	_expect(is_equal_approx(float(state.get("camera_pitch_deg", 0.0)), 58.0), "initial camera framing uses the clearer three-quarter angle")
	var raw_by_category: Dictionary = state.get("line_segment_counts_by_category", {})
	var category_total: int = 0
	for count_value in raw_by_category.values():
		category_total += int(count_value)
	_expect(category_total == int(state.get("line_segment_count", -1)), "per-category stroke counts explain the total low-level stroke count")


func _test_category_stroke_counts_account_for_total() -> void:
	var state: Dictionary = _get_state()
	var counts: Dictionary = state.get("line_segment_counts_by_category", {})
	var total: int = 0
	for count_value in counts.values():
		total += int(count_value)
	_expect(total == int(state.get("line_segment_count", -1)), "category diagnostics account for every stored stroke")
	var rendered_counts: Dictionary = state.get("rendered_line_segment_counts_by_category", {})
	var rendered_total: int = 0
	for count_value in rendered_counts.values():
		rendered_total += int(count_value)
	_expect(rendered_total == int(state.get("rendered_line_segment_count", -1)), "visible category diagnostics account for every rendered stroke")


func _test_middle_mouse_pans_the_camera() -> void:
	var before: Dictionary = _get_state()
	var target_before: Vector3 = before.get("camera_target", Vector3.ZERO)
	var press := InputEventMouseButton.new()
	press.button_index = MOUSE_BUTTON_MIDDLE
	press.pressed = true
	_demo.call("_handle_mouse_button", press)
	var motion := InputEventMouseMotion.new()
	motion.relative = Vector2(72.0, 24.0)
	_demo.call("_handle_mouse_motion", motion)
	var release := InputEventMouseButton.new()
	release.button_index = MOUSE_BUTTON_MIDDLE
	release.pressed = false
	_demo.call("_handle_mouse_button", release)
	var after: Dictionary = _get_state()
	var target_after: Vector3 = after.get("camera_target", Vector3.ZERO)
	_expect(target_after.distance_to(target_before) > 0.05, "middle-mouse drag changes the camera target (pan)")


func _test_shift_right_mouse_also_pans_the_camera() -> void:
	var before: Dictionary = _get_state()
	var target_before: Vector3 = before.get("camera_target", Vector3.ZERO)
	var press := InputEventMouseButton.new()
	press.button_index = MOUSE_BUTTON_RIGHT
	press.pressed = true
	press.shift_pressed = true
	_demo.call("_handle_mouse_button", press)
	var motion := InputEventMouseMotion.new()
	motion.relative = Vector2(38.0, -16.0)
	_demo.call("_handle_mouse_motion", motion)
	var release := InputEventMouseButton.new()
	release.button_index = MOUSE_BUTTON_RIGHT
	release.pressed = false
	_demo.call("_handle_mouse_button", release)
	var target_after: Vector3 = _get_state().get("camera_target", Vector3.ZERO)
	_expect(target_after.distance_to(target_before) > 0.05, "Shift+right-mouse drag pans as an alternative to middle mouse")


func _test_wasd_moves_in_the_same_camera_relative_directions_as_main_game() -> void:
	var camera: Camera3D = _demo.get_node("BoundaryDebugDemoCamera") as Camera3D
	var camera_forward: Vector3 = -camera.global_transform.basis.z
	camera_forward.y = 0.0
	camera_forward = camera_forward.normalized()
	var camera_right: Vector3 = camera.global_transform.basis.x
	camera_right.y = 0.0
	camera_right = camera_right.normalized()
	_expect_keyboard_move(KEY_W, camera_forward, "W moves forward along camera view direction")
	_expect_keyboard_move(KEY_S, -camera_forward, "S moves backward opposite camera view direction")
	_expect_keyboard_move(KEY_A, -camera_right, "A moves left opposite camera right vector")
	_expect_keyboard_move(KEY_D, camera_right, "D moves right along camera right vector")


func _expect_keyboard_move(keycode: Key, expected_direction: Vector3, description: String) -> void:
	var before: Vector3 = _get_state().get("camera_target", Vector3.ZERO)
	_send_key(keycode, true)
	_demo.call("_process_keyboard_navigation", 0.25)
	_send_key(keycode, false)
	var after: Vector3 = _get_state().get("camera_target", Vector3.ZERO)
	var movement: Vector3 = after - before
	_expect(movement.length() > 0.05, description + " (movement occurs)")
	if movement.length() > 0.0001:
		_expect(movement.normalized().dot(expected_direction) > 0.99, description + " (direction is correct)")


func _test_qe_rotate_and_rf_tilt_match_main_game_bindings() -> void:
	var before: Dictionary = _get_state()
	var yaw_before: float = float(before.get("camera_yaw_deg", 0.0))
	var pitch_before: float = float(before.get("camera_pitch_deg", 0.0))
	_send_key(KEY_Q, true)
	_demo.call("_process_keyboard_navigation", 0.1)
	_send_key(KEY_Q, false)
	var after_q: Dictionary = _get_state()
	_expect(float(after_q.get("camera_yaw_deg", 0.0)) < yaw_before, "Q rotates camera left (decreases yaw)")
	_send_key(KEY_E, true)
	_demo.call("_process_keyboard_navigation", 0.1)
	_send_key(KEY_E, false)
	var after_e: Dictionary = _get_state()
	_expect(is_equal_approx(float(after_e.get("camera_yaw_deg", 0.0)), yaw_before), "E rotates camera right and reverses Q")
	_send_key(KEY_R, true)
	_demo.call("_process_keyboard_navigation", 0.1)
	_send_key(KEY_R, false)
	var after_r: Dictionary = _get_state()
	_expect(float(after_r.get("camera_pitch_deg", 0.0)) > pitch_before, "R raises the camera angle, matching original OrbitCamera")
	_send_key(KEY_F, true)
	_demo.call("_process_keyboard_navigation", 0.1)
	_send_key(KEY_F, false)
	var after_f: Dictionary = _get_state()
	_expect(is_equal_approx(float(after_f.get("camera_pitch_deg", 0.0)), pitch_before), "F lowers the camera angle and reverses R")


func _test_tg_zoom_matches_main_game_bindings() -> void:
	var size_before: float = float(_get_state().get("camera_size", 0.0))
	_send_key(KEY_T, true)
	_demo.call("_process_keyboard_navigation", 0.1)
	_send_key(KEY_T, false)
	var size_after_t: float = float(_get_state().get("camera_size", 0.0))
	_expect(size_after_t < size_before, "T zooms in, matching original OrbitCamera")
	_send_key(KEY_G, true)
	_demo.call("_process_keyboard_navigation", 0.1)
	_send_key(KEY_G, false)
	_expect(float(_get_state().get("camera_size", 0.0)) > size_after_t, "G zooms out, matching original OrbitCamera")


func _test_shift_ctrl_alt_suppress_keyboard_camera_navigation() -> void:
	var modifier_keys: Array[Key] = [KEY_SHIFT, KEY_CTRL, KEY_ALT]
	for modifier in modifier_keys:
		var before: Vector3 = _get_state().get("camera_target", Vector3.ZERO)
		_send_key(modifier, true)
		_send_key(KEY_W, true)
		_demo.call("_process_keyboard_navigation", 0.25)
		_send_key(KEY_W, false)
		_send_key(modifier, false)
		var after: Vector3 = _get_state().get("camera_target", Vector3.ZERO)
		_expect(after.is_equal_approx(before), "modifier %d prevents camera movement so modified shortcuts remain available" % int(modifier))


func _send_key(keycode: Key, pressed: bool) -> void:
	var key_event := InputEventKey.new()
	key_event.pressed = pressed
	key_event.keycode = keycode
	_demo.call("_handle_key", key_event)


func _test_right_mouse_orbits_the_camera_as_an_extra_control() -> void:
	var before: Dictionary = _get_state()
	var yaw_before: float = float(before.get("camera_yaw_deg", 0.0))
	var pitch_before: float = float(before.get("camera_pitch_deg", 0.0))
	var press := InputEventMouseButton.new()
	press.button_index = MOUSE_BUTTON_RIGHT
	press.pressed = true
	_demo.call("_handle_mouse_button", press)
	var motion := InputEventMouseMotion.new()
	motion.relative = Vector2(55.0, -28.0)
	_demo.call("_handle_mouse_motion", motion)
	var release := InputEventMouseButton.new()
	release.button_index = MOUSE_BUTTON_RIGHT
	release.pressed = false
	_demo.call("_handle_mouse_button", release)
	var after: Dictionary = _get_state()
	_expect(not is_equal_approx(float(after.get("camera_yaw_deg", 0.0)), yaw_before), "right-mouse drag changes camera yaw (orbit)")
	_expect(not is_equal_approx(float(after.get("camera_pitch_deg", 0.0)), pitch_before), "right-mouse drag changes camera pitch (orbit)")


func _test_mouse_wheel_zoom_and_home_reset() -> void:
	var before: Dictionary = _get_state()
	var size_before: float = float(before.get("camera_size", 0.0))
	var wheel := InputEventMouseButton.new()
	wheel.button_index = MOUSE_BUTTON_WHEEL_UP
	wheel.pressed = true
	_demo.call("_handle_mouse_button", wheel)
	var zoomed: Dictionary = _get_state()
	_expect(float(zoomed.get("camera_size", 0.0)) < size_before, "mouse wheel zooms the orthographic view in")
	var reset := InputEventKey.new()
	reset.pressed = true
	reset.keycode = KEY_HOME
	_demo.call("_handle_key", reset)
	var restored: Dictionary = _get_state()
	_expect(is_equal_approx(float(restored.get("camera_size", 0.0)), 12.0), "Home restores the default camera zoom")
	_expect(is_equal_approx(float(restored.get("camera_yaw_deg", 0.0)), 22.0), "Home restores the default camera yaw")
	_expect(is_equal_approx(float(restored.get("camera_pitch_deg", 0.0)), 58.0), "Home restores the default camera pitch")


func _test_top_down_view_can_be_selected_with_v() -> void:
	_send_key(KEY_V, true)
	_send_key(KEY_V, false)
	var state: Dictionary = _get_state()
	_expect(is_equal_approx(float(state.get("camera_yaw_deg", -1.0)), 0.0), "V aligns the camera with the top-down orientation")
	_expect(is_equal_approx(float(state.get("camera_pitch_deg", 0.0)), 82.0), "top-down camera remains slightly tilted to avoid a singular up vector")


func _test_function_keys_toggle_visual_layers_without_stealing_road_type_keys() -> void:
	var road_toggle := InputEventKey.new()
	road_toggle.pressed = true
	road_toggle.keycode = KEY_F1
	_demo.call("_handle_key", road_toggle)
	_expect(not bool(_get_state().get("road_surface_visible", true)), "F1 hides the road surface")
	_demo.call("_handle_key", road_toggle)
	_expect(bool(_get_state().get("road_surface_visible", false)), "F1 restores the road surface")
	var number_key := InputEventKey.new()
	number_key.pressed = true
	number_key.keycode = KEY_1
	_demo.call("_handle_key", number_key)
	_expect(bool(_get_state().get("road_surface_visible", false)), "number keys remain free for main-game road-type bindings")
	var cross_section_toggle := InputEventKey.new()
	cross_section_toggle.pressed = true
	cross_section_toggle.keycode = KEY_F4
	_demo.call("_handle_key", cross_section_toggle)
	var state: Dictionary = _get_state()
	var visibility: Dictionary = state.get("category_visibility", {})
	_expect(not bool(visibility.get("cross_section", true)), "F4 toggles cross-section diagnostics independently")


func _test_legend_uses_coloured_rich_text() -> void:
	var state: Dictionary = _get_state()
	_expect(bool(state.get("hud_uses_rich_text", false)), "legend uses a RichTextLabel with BBCode enabled")
	_expect(bool(state.get("hud_default_color_override", false)), "RichTextLabel default text colour is installed through a theme override")
	_expect(bool(state.get("hud_colored_legend", false)), "all diagnostic colour names are rendered in their corresponding colours")


func _get_state() -> Dictionary:
	if not is_instance_valid(_demo):
		return {}
	return _demo.call("get_debug_view_state")


func _expect(condition: bool, description: String) -> void:
	if condition:
		print("[PASS] ", description)
	else:
		_failures += 1
		push_error("[FAIL] " + description)
