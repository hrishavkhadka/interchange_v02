extends SceneTree

const OrbitCameraScript = preload("res://scripts/camera/orbit_camera.gd")

var _failures: int = 0


func _initialize() -> void:
	call_deferred("_run")


func _run() -> void:
	var rig: Node3D = OrbitCameraScript.new() as Node3D
	rig.name = "OrbitCameraTestRig"
	var camera := Camera3D.new()
	camera.name = "Camera3D"
	camera.current = true
	rig.add_child(camera)
	root.add_child(rig)
	await process_frame

	var bounds := AABB(Vector3(-20.0, -3.0, -12.0), Vector3(40.0, 10.0, 24.0))
	var expected_center: Vector3 = bounds.position + bounds.size * 0.5
	var result: Dictionary = rig.call("focus_on_bounds", bounds, 1.25)
	_expect(bool(result.get("valid", false)), "valid world bounds are accepted for camera framing")
	_expect(Vector3(result.get("bounds_center", Vector3.ZERO)).distance_to(expected_center) < 0.001,
		"camera focus target is the centre of the supplied bounds")
	_expect(float(result.get("applied_distance", 0.0)) >= float(rig.get("min_distance")),
		"fitted perspective camera respects minimum orbit distance")
	_expect(camera.global_position.distance_to(expected_center) > 1.0,
		"camera is moved away from the focused network bounds")

	var empty_result: Dictionary = rig.call("focus_on_bounds", AABB())
	_expect(not bool(empty_result.get("valid", false)), "empty bounds are rejected")
	var bad_padding_result: Dictionary = rig.call("focus_on_bounds", bounds, 0.5)
	_expect(not bool(bad_padding_result.get("valid", false)), "padding below one is rejected")
	var invalid_bounds := AABB(Vector3(NAN, 0.0, 0.0), Vector3.ONE)
	var invalid_bounds_result: Dictionary = rig.call("focus_on_bounds", invalid_bounds)
	_expect(not bool(invalid_bounds_result.get("valid", false)), "non-finite bounds are rejected")

	var original_max_distance: float = float(rig.get("max_distance"))
	var large_bounds := AABB(Vector3(-800.0, -20.0, -600.0), Vector3(1600.0, 40.0, 1200.0))
	var large_result: Dictionary = rig.call("focus_on_bounds", large_bounds, 1.25)
	_expect(bool(large_result.get("valid", false)), "large real-map bounds are accepted for framing")
	_expect(float(large_result.get("required_distance", 0.0)) > float(rig.get("max_distance")),
		"large-map test bounds exceed the normal gameplay zoom-out limit")
	_expect(bool(large_result.get("distance_limit_expanded", false)),
		"diagnostic framing expands its runtime zoom-out allowance when required")
	_expect(float(large_result.get("applied_distance", 0.0)) >= float(large_result.get("required_distance", INF)) - 0.001,
		"large-map diagnostic bounds fit without being clipped by the gameplay zoom limit")
	_expect(not bool(large_result.get("distance_was_clamped", true)),
		"large-map fit reports no remaining camera-distance clamp")
	_expect(float(large_result.get("effective_max_distance", 0.0)) >= float(large_result.get("required_distance", INF)),
		"camera retains enough zoom-out range for later manual adjustments")
	_expect(is_equal_approx(float(rig.get("max_distance")), original_max_distance),
		"diagnostic fit does not change the exported gameplay zoom-out setting")

	rig.queue_free()
	await process_frame
	if _failures == 0:
		print("[orbit_camera_focus_bounds] PASS: all tests passed")
		quit(0)
	else:
		push_error("[orbit_camera_focus_bounds] FAIL: %d test(s) failed" % _failures)
		quit(1)


func _expect(condition: bool, label: String) -> void:
	if condition:
		print("[PASS] ", label)
	else:
		_failures += 1
		push_error("[FAIL] " + label)
