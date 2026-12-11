class_name RoadBuilder
extends Node3D

signal cost_changed(total_cost: float)
signal road_type_changed(index: int, name: String)

enum Mode { POINTER = 0, ROAD = 1, DEMOLISH = 2, REVERSE = 3, UPDATE = 4, MOVE = 7 }
enum BuildStage { NONE, STRAIGHT_END, CURVE_MID, CURVE_END, SCURVE_MID1, SCURVE_MID2, SCURVE_END }

const WAYPOINT_SPACING_LANES: float = 30.0
const DEMOLISH_PICK_RADIUS: float = 3.5
const WAYPOINT_ABSORB_RADIUS: float = 5.0
const MOVE_PORT_HANDLE_MIN_OFFSET: float = 3.0
const MOVE_PORT_HANDLE_MAX_OFFSET: float = 8.0
const MOVE_PORT_HANDLE_WIDTH_FACTOR: float = 0.45
const MOVE_HANDLE_PICK_RADIUS: float = 1.75
const MOVE_NODE_PICK_RADIUS: float = 1.5
const MOVE_VERTICAL_CLEARANCE: float = 5.0

const ROAD_TYPE_DEFS := [
	{ "id": "f",        "name": "1-lane one-way",  "layout": "F" },
	{ "id": "ff",       "name": "2-lane one-way",  "layout": "FF" },
	{ "id": "fff",      "name": "3-lane one-way",  "layout": "FFF" },
	{ "id": "ffff",     "name": "4-lane one-way",  "layout": "FFFF" },
	{ "id": "fffff",    "name": "5-lane one-way",  "layout": "FFFFF" },
	{ "id": "ffffff",   "name": "6-lane one-way",  "layout": "FFFFFF" },
	{ "id": "fb",       "name": "1+1 two-way",     "layout": "FB" },
	{ "id": "ffb",      "name": "2+1",             "layout": "FFB" },
	{ "id": "fffb",     "name": "3+1",             "layout": "FFFB" },
	{ "id": "ffffb",    "name": "4+1",             "layout": "FFFFB" },
	{ "id": "ffbb",     "name": "2+2",             "layout": "FFBB" },
	{ "id": "fffbb",    "name": "3+2",             "layout": "FFFBB" },
	{ "id": "ffffbb",   "name": "4+2",             "layout": "FFFFBB" },
	{ "id": "fffbbb",   "name": "3+3",             "layout": "FFFBBB" },
	{ "id": "ffffbbb",  "name": "4+3",             "layout": "FFFFBBB" },
	{ "id": "fffffbb",  "name": "5+2",             "layout": "FFFFFBB" },
]

@export var road_type: RoadType
@export var level_half_size: float = 150.0

var settings: BuildSettings = BuildSettings.new()
var mode: int = Mode.ROAD

var _stage: BuildStage = BuildStage.NONE
var _p_start := Vector3.ZERO
var _p_end := Vector3.ZERO
var _p_mid1 := Vector3.ZERO
var _p_mid2 := Vector3.ZERO
var _start_t_segment: Variant = null
var _start_snap_target: Dictionary = {}
var _end_snap_target: Dictionary = {}
var _start_guide_dir: Variant = null
var _end_t_segment: Variant = null

var _preview: RoadSegment
var _segments: Array[RoadSegment] = []
var _snap_indicator: SnapIndicator
var _start_indicator: SnapIndicator
var _guidelines: Guidelines

var _hovered_segment: RoadSegment = null

var _move_selected_node: RoadNode = null
var _move_selected_segment: RoadSegment = null
var _move_is_dragging: bool = false
var _move_drag_target: String = "" # "node", "endpoint", "handle", "segment"
var _move_drag_segment: RoadSegment = null
var _move_drag_node_side: bool = false # true if start, false if end
var _move_drag_start_mouse: Vector3 = Vector3.ZERO
var _move_drag_start_node_pos: Vector3 = Vector3.ZERO
var _move_drag_start_endpoint_pos: Vector3 = Vector3.ZERO
var _move_drag_start_handles: Dictionary = {}
var _move_drag_start_segment_offset: float = 0.0
var _move_drag_handle_cursor_offset: Vector3 = Vector3.ZERO
var _move_drag_handle_start_vector: Vector3 = Vector3.ZERO
var _move_alt_enabled: bool = false
var _move_alt_node: RoadNode = null
var _move_alt_start_handles: Array[Dictionary] = []
var _move_alt_start_active_handle: Vector3 = Vector3.ZERO

var _move_backup_curves: Dictionary = {}
var _move_backup_nodes: Dictionary = {}
var _move_gizmos: Array[MeshInstance3D] = []

var _current_elevation: float = 0.0

@onready var _preview_root: Node3D = $PreviewRoot
@onready var _segments_root: Node3D = $SegmentsRoot

func _ready() -> void:
	_snap_indicator = SnapIndicator.new()
	_snap_indicator.name = "SnapIndicator"
	add_child(_snap_indicator)
	_start_indicator = SnapIndicator.new()
	_start_indicator.name = "StartIndicator"
	add_child(_start_indicator)
	_guidelines = Guidelines.new()
	_guidelines.name = "Guidelines"
	add_child(_guidelines)

func set_road_type_index(i: int) -> void:
	if i < 0 or i >= ROAD_TYPE_DEFS.size():
		return
	var d: Dictionary = ROAD_TYPE_DEFS[i]
	var rt := RoadType.new()
	rt.id = d["id"]
	rt.display_name = d["name"]
	rt.lane_layout_string = d["layout"]
	rt.lane_width = 3.2
	rt.speed_limit_kmh = 50.0
	road_type = rt
	road_type_changed.emit(i, d["name"])

func set_mode(m: int) -> void:
	if m == mode:
		return
	if _stage != BuildStage.NONE:
		_cancel()
	_exit_hover_mode()
	mode = m
	if mode != Mode.ROAD:
		if _snap_indicator != null: _snap_indicator.hide_indicator()
		if _start_indicator != null: _start_indicator.hide_indicator()
		if _guidelines != null: _guidelines.clear()
	if mode == Mode.MOVE:
		_move_is_dragging = false
		_move_selected_node = null
		_move_selected_segment = null
		_update_move_gizmos()
	else:
		_clear_move_gizmos()

func _process(_dt: float) -> void:
	if not GameState.is_build(): return
	if mode == Mode.ROAD:
		if _stage != BuildStage.NONE: _update()
		else: _update_hover()
	elif mode == Mode.MOVE:
		if not _move_is_dragging: _move_hover()
	elif mode in [Mode.DEMOLISH, Mode.REVERSE, Mode.UPDATE]:
		_demolish_hover()

func _unhandled_input(event: InputEvent) -> void:
	if not GameState.is_build(): return
	
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT:
			if mb.pressed:
				if mode == Mode.ROAD: _handle_left_click()
				elif mode == Mode.DEMOLISH: _demolish_click()
				elif mode == Mode.REVERSE: _reverse_click()
				elif mode == Mode.UPDATE: _update_click()
				elif mode == Mode.MOVE: _move_click_pressed()
			else:
				if mode == Mode.MOVE: _move_click_released()
		elif mb.button_index == MOUSE_BUTTON_RIGHT and mb.pressed:
			if mode == Mode.MOVE:
				_move_selected_node = null
				_move_selected_segment = null
				_update_move_gizmos()
			elif _stage != BuildStage.NONE:
				_cancel()
	elif event is InputEventMouseMotion and mode == Mode.MOVE and _move_is_dragging:
		_move_drag_update()
	elif event is InputEventKey:
		var ke := event as InputEventKey
		if ke.pressed:
			var step := settings.elevation_step
			if ke.keycode == KEY_PAGEUP or (ke.keycode == KEY_W and ke.shift_pressed):
				_current_elevation += step
				_update_elevation_display()
			elif ke.keycode == KEY_PAGEDOWN or (ke.keycode == KEY_S and ke.shift_pressed):
				_current_elevation -= step
				_update_elevation_display()
			elif ke.keycode == KEY_ESCAPE:
				if mode == Mode.MOVE:
					_move_selected_node = null
					_move_selected_segment = null
					_update_move_gizmos()
				elif _stage != BuildStage.NONE:
					_cancel()

func _handle_left_click() -> void:
	if _stage == BuildStage.NONE:
		_start_drag()
	elif _stage == BuildStage.STRAIGHT_END:
		_click_end_straight()
	elif _stage == BuildStage.CURVE_MID:
		_click_curve_mid()
	elif _stage == BuildStage.CURVE_END:
		_click_curve_end()
	elif _stage == BuildStage.SCURVE_MID1:
		_click_scurve_mid1()
	elif _stage == BuildStage.SCURVE_MID2:
		_click_scurve_mid2()
	elif _stage == BuildStage.SCURVE_END:
		_commit_scurve_preview()

func total_cost() -> float:
	var t := 0.0
	for s in RoadGraph.segments:
		if is_instance_valid(s): t += s.cost()
	return t

# ---------------------------------------------------------------- states

func _start_drag() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var ray := _get_mouse_ray()
	var r := SnapResolver.resolve_position(hit_raw, ray["origin"], ray["dir"], settings, road_type)
	
	_p_start = r["point"]
	var kind: String = r["kind"]
	if kind == "free" or kind == "guide":
		_p_start.y = _current_elevation
	else:
		_current_elevation = _p_start.y
		_update_elevation_display()
		
	_start_t_segment = r["t_segment"]
	_start_snap_target = _make_snap_target(r)
	_start_guide_dir = r["guide_dir"] if r.has("guide_dir") else null
	_end_t_segment = null
	_end_snap_target.clear()
	
	if settings.road_shape == BuildSettings.RoadShape.STRAIGHT:
		_stage = BuildStage.STRAIGHT_END
	elif settings.road_shape == BuildSettings.RoadShape.CURVE:
		_stage = BuildStage.CURVE_MID
	else:
		_stage = BuildStage.SCURVE_MID1
		
	_start_indicator.show_at(_p_start, _snap_color_for_kind(kind))
	_preview = RoadSegment.new()
	_preview_root.add_child(_preview)
	_preview.visible = false

func _click_end_straight() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var r := _resolve_end(hit_raw, _p_start, _start_t_segment, _start_guide_dir, true)
	_p_end = r["point"]
	_end_t_segment = r["t_segment"]
	_end_snap_target = r["snap_target"]

	if _p_start.distance_to(_p_end) < road_type.lane_width: return

	var curve := _two_point_curve(_p_start, _p_end)
	if not _is_placement_valid(_p_start, _p_end, _start_t_segment, _end_t_segment, curve, _start_snap_target, _end_snap_target):
		_report_placement_rejection()
		return

	_stage = BuildStage.NONE
	_destroy_preview()
	_snap_indicator.hide_indicator()
	_start_indicator.hide_indicator()
	_guidelines.clear()

	var half_width: float = road_type.total_width() * 0.5
	RoadGraph.begin_batch()
	var start_node: RoadNode = _materialize_endpoint(_p_start, _start_snap_target)
	var end_node: RoadNode = _materialize_endpoint(_p_end, _end_snap_target)
	_start_t_segment = null
	_start_guide_dir = null
	if start_node == null or end_node == null or start_node == end_node:
		RoadGraph.end_batch()
		_start_snap_target.clear()
		_end_snap_target.clear()
		return
	_absorb_target_waypoints(start_node, _start_snap_target, curve, true, half_width, end_node)
	_absorb_target_waypoints(end_node, _end_snap_target, curve, false, half_width, start_node)
	_promote_target_waypoint_to_junction(start_node)
	_promote_target_waypoint_to_junction(end_node)
	_start_snap_target.clear()
	_end_snap_target.clear()
	_create_straight_chain_with_ports(start_node, end_node, road_type, _p_start, _p_end)
	RoadGraph.end_batch()
	cost_changed.emit(total_cost())

func _click_curve_mid() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var hit: Vector3 = hit_raw
	var r := _resolve_end(hit, _p_start, _start_t_segment, _start_guide_dir, true)
	_p_mid1 = r["point"]
	_p_mid1.y = _current_elevation
	
	if _p_start.distance_to(_p_mid1) < road_type.lane_width: return
	_stage = BuildStage.CURVE_END

func _click_curve_end() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var r := _resolve_end(hit_raw, _p_mid1, null, null, true)
	_p_end = r["point"]
	_p_end.y = _current_elevation
	_end_t_segment = r["t_segment"]
	_end_snap_target = r["snap_target"]
	
	if _p_start.distance_to(_p_end) < road_type.lane_width: return
	
	var curve := _build_c_curve(_p_start, _p_mid1, _p_end)
	if not _is_placement_valid(_p_start, _p_end, _start_t_segment, _end_t_segment, curve, _start_snap_target, _end_snap_target):
		_report_placement_rejection()
		return
	_commit_curve_data(curve, _p_start, _p_end, false, _start_snap_target, _end_snap_target)

func _click_scurve_mid1() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var hit: Vector3 = hit_raw
	var r := _resolve_end(hit, _p_start, _start_t_segment, _start_guide_dir, true)
	_p_mid1 = r["point"]
	_p_mid1.y = _current_elevation
	_stage = BuildStage.SCURVE_MID2

func _click_scurve_mid2() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var hit: Vector3 = hit_raw
	var r := _resolve_end(hit, _p_mid1, null, null, true)
	_p_mid2 = r["point"]
	_p_mid2.y = _current_elevation
	_stage = BuildStage.SCURVE_END

func _commit_scurve_preview() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var r := _resolve_end(hit_raw, _p_mid2, null, null, true)
	_p_end = r["point"]
	_p_end.y = _current_elevation
	_end_t_segment = r["t_segment"]
	_end_snap_target = r["snap_target"]
	
	if _p_start.distance_to(_p_end) < road_type.lane_width: return
	
	var curve := _build_s_curve(_p_start, _p_mid1, _p_mid2, _p_end)
	if not _is_placement_valid(_p_start, _p_end, _start_t_segment, _end_t_segment, curve, _start_snap_target, _end_snap_target):
		_report_placement_rejection()
		return
	_commit_curve_data(curve, _p_start, _p_end, true, _start_snap_target, _end_snap_target)

func _commit_curve_data(curve: Curve3D, start_pos: Vector3, end_pos: Vector3, is_s_curve: bool, start_target: Dictionary, end_target: Dictionary) -> void:
	_stage = BuildStage.NONE
	_destroy_preview()
	_snap_indicator.hide_indicator()
	_start_indicator.hide_indicator()
	_guidelines.clear()

	var half_width: float = road_type.total_width() * 0.5
	RoadGraph.begin_batch()
	var start_node: RoadNode = _materialize_endpoint(start_pos, start_target)
	var end_node: RoadNode = _materialize_endpoint(end_pos, end_target)
	_start_t_segment = null
	_end_t_segment = null
	_start_guide_dir = null
	if start_node == null or end_node == null or start_node == end_node:
		RoadGraph.end_batch()
		_start_snap_target.clear()
		_end_snap_target.clear()
		return
	_absorb_target_waypoints(start_node, start_target, curve, true, half_width, end_node)
	_absorb_target_waypoints(end_node, end_target, curve, false, half_width, start_node)
	_promote_target_waypoint_to_junction(start_node)
	_promote_target_waypoint_to_junction(end_node)
	_start_snap_target.clear()
	_end_snap_target.clear()

	# Keep the physical curve endpoints exactly where the user placed them.
	# The logical endpoint nodes may be elsewhere inside the junction region;
	# the difference is the segment's persistent port offset.
	if is_s_curve:
		curve = _build_s_curve(start_pos, _p_mid1, _p_mid2, end_pos)
	else:
		curve = _build_c_curve(start_pos, _p_mid1, end_pos)

	# Use true cubic arc length for subdivision. Curve3D's baked length is a
	# rendering approximation and can put a split node slightly off the exact
	# De Casteljau sub-curve endpoint.
	var length: float = CurveMath.get_arc_length(curve)
	var target_step: float = road_type.lane_width * 16.0
	var count: int = maxi(1, int(round(length / target_step)))
	var actual_step: float = length / float(count)

	if count == 1:
		_create_segment_with_curve(start_node, end_node, road_type, curve)
	else:
		# Prepare every exact piece before changing the segment chain. If a slice
		# fails validation, keep the original full curve as one segment rather than
		# leaving a partially-created road network.
		var curve_parts: Array[Curve3D] = []
		for i in range(1, count + 1):
			var part_start: float = float(i - 1) * actual_step
			var part_end: float = length if i == count else float(i) * actual_step
			var part_curve: Curve3D = CurveMath.slice(curve, part_start, part_end)
			if part_curve.point_count < 2:
				curve_parts.clear()
				break
			curve_parts.append(part_curve)

		if curve_parts.size() != count:
			push_error("[road_builder] Exact subdivision failed; retaining the unsplit curve")
			_create_segment_with_curve(start_node, end_node, road_type, curve)
		else:
			var prev_node: RoadNode = start_node
			for part_index in range(curve_parts.size()):
				var part_curve: Curve3D = curve_parts[part_index]
				if part_index == curve_parts.size() - 1:
					_create_segment_with_curve(prev_node, end_node, road_type, part_curve)
				else:
					# The graph waypoint is taken from the exact sliced endpoint, not
					# Curve3D.sample_baked(), so the node and road geometry coincide.
					var pos: Vector3 = part_curve.get_point_position(part_curve.point_count - 1)
					var mid: RoadNode = RoadGraph.get_or_create(pos, true, true)
					_create_segment_with_curve(prev_node, mid, road_type, part_curve)
					prev_node = mid

	RoadGraph.end_batch()
	cost_changed.emit(total_cost())
	_cleanup_degenerate_segments()

func _update() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null: return
	var hit: Vector3 = hit_raw
	_update_guidelines(hit)
	
	if _stage == BuildStage.STRAIGHT_END:
		var final := _resolve_end(hit, _p_start, _start_t_segment, _start_guide_dir)
		var preview_end: Vector3 = final["point"]
		if _p_start.distance_to(preview_end) < road_type.lane_width:
			_preview.visible = false
			_snap_indicator.hide_indicator()
			return
		_preview.visible = true
		_preview.setup(road_type, _two_point_curve(_p_start, preview_end))
		_validate_preview(_p_start, preview_end, _start_t_segment, final["t_segment"], final["snap_target"])
		_snap_indicator.show_at(preview_end, _snap_color_for_kind(final["kind"]))
		
	elif _stage == BuildStage.CURVE_MID:
		var final := _resolve_end(hit, _p_start, _start_t_segment, _start_guide_dir)
		var preview_mid: Vector3 = final["point"]
		if _p_start.distance_to(preview_mid) < road_type.lane_width:
			_preview.visible = false
			_snap_indicator.hide_indicator()
			return
		_preview.visible = true
		_preview.setup(road_type, _two_point_curve(_p_start, preview_mid))
		_validate_preview(_p_start, preview_mid, _start_t_segment, final["t_segment"])
		_snap_indicator.show_at(preview_mid, _snap_color_for_kind(final["kind"]))
		
	elif _stage == BuildStage.CURVE_END:
		var final := _resolve_end(hit, _p_mid1, null, null)
		var preview_end: Vector3 = final["point"]
		if _p_start.distance_to(preview_end) < road_type.lane_width:
			_preview.visible = false
			_snap_indicator.hide_indicator()
			return
		_preview.visible = true
		_preview.setup(road_type, _build_c_curve(_p_start, _p_mid1, preview_end))
		_validate_preview(_p_start, preview_end, _start_t_segment, final["t_segment"], final["snap_target"])
		_snap_indicator.show_at(preview_end, _snap_color_for_kind(final["kind"]))
		
	elif _stage == BuildStage.SCURVE_MID1:
		var final := _resolve_end(hit, _p_start, _start_t_segment, _start_guide_dir)
		var preview_end: Vector3 = final["point"]
		if _p_start.distance_to(preview_end) < road_type.lane_width:
			_preview.visible = false
			_snap_indicator.hide_indicator()
			return
		_preview.visible = true
		_preview.setup(road_type, _two_point_curve(_p_start, preview_end))
		_validate_preview(_p_start, preview_end, _start_t_segment, final["t_segment"])
		_snap_indicator.show_at(preview_end, _snap_color_for_kind(final["kind"]))

	elif _stage == BuildStage.SCURVE_MID2:
		var final := _resolve_end(hit, _p_mid1, null, null)
		_p_mid2 = final["point"]
		var curve := _build_s_curve(_p_start, _p_mid1, _p_mid2, _p_mid2)
		_preview.visible = true
		_preview.setup(road_type, curve)
		_validate_preview(_p_start, _p_mid2, _start_t_segment, null, {})
		_snap_indicator.show_at(_p_mid2, _snap_color_for_kind(final["kind"]))

	elif _stage == BuildStage.SCURVE_END:
		var final := _resolve_end(hit, _p_mid2, null, null)
		var preview_end: Vector3 = final["point"]
		if _p_start.distance_to(preview_end) < road_type.lane_width:
			_preview.visible = false
			_snap_indicator.hide_indicator()
			return
		_p_end = preview_end
		var curve := _build_s_curve(_p_start, _p_mid1, _p_mid2, _p_end)
		_preview.visible = true
		_preview.setup(road_type, curve)
		_validate_preview(_p_start, _p_end, _start_t_segment, final["t_segment"], final["snap_target"])
		_snap_indicator.show_at(_p_end, _snap_color_for_kind(final["kind"]))

func _validate_preview(start: Vector3, end: Vector3, t_start: Variant, t_end: Variant, end_target: Dictionary = {}) -> void:
	if _preview == null or _preview.curve == null:
		return
	var valid: bool = _is_placement_valid(start, end, t_start, t_end, _preview.curve, _start_snap_target, end_target)
	_preview.set_preview_validity(valid)

func _cancel() -> void:
	_stage = BuildStage.NONE
	_start_t_segment = null
	_end_t_segment = null
	_start_guide_dir = null
	_start_snap_target.clear()
	_end_snap_target.clear()
	_destroy_preview()
	if _snap_indicator != null: _snap_indicator.hide_indicator()
	if _start_indicator != null: _start_indicator.hide_indicator()
	if _guidelines != null: _guidelines.clear()

# ---------------------------------------------------------------- math

func _build_c_curve(p0: Vector3, p1: Vector3, p2: Vector3) -> Curve3D:
	# p0 = P (start), p1 = Q (mid-click), p2 = R (end)
	var c := Curve3D.new()
	
	# J falls on the PQ line. K falls on the QR line.
	var t := 0.55228475
	var j := p0.lerp(p1, t) 
	var k := p2.lerp(p1, t)
	
	# The curve starts at P, pulled towards J.
	# The curve ends at R, pulled from K.
	c.add_point(p0, Vector3.ZERO, j - p0)
	c.add_point(p2, k - p2, Vector3.ZERO)
	return c

func _build_s_curve(p0: Vector3, p1: Vector3, p2: Vector3, p3: Vector3) -> Curve3D:
	var c := Curve3D.new()
	c.add_point(p0, Vector3.ZERO, p1 - p0)
	c.add_point(p3, p2 - p3, Vector3.ZERO)
	return c

# ---------------------------------------------------------------- utils

func _update_guidelines(cursor: Vector3) -> void:
	if _guidelines == null:
		return
	if settings != null and settings.snap_guide:
		_guidelines.update(cursor, road_type)
	else:
		_guidelines.clear()

func _update_hover() -> void:
	var hit_raw: Variant = _ground_hit(_current_elevation)
	if hit_raw == null:
		if _snap_indicator != null: _snap_indicator.hide_indicator()
		if _guidelines != null: _guidelines.clear()
		return
	var hit: Vector3 = hit_raw
	_update_guidelines(hit)
	
	var ray := _get_mouse_ray()
	var r := SnapResolver.resolve_position(hit, ray["origin"], ray["dir"], settings, road_type)
	var kind: String = r["kind"]
	var rp: Vector3 = r["point"]
	
	_snap_indicator.show_at(rp, _snap_color_for_kind(kind))

func _snap_color_for_kind(kind: String) -> Color:
	match kind:
		"node":
			return Color(0.25, 1.0, 0.35)
		"lane":
			# Lane and segment snaps both represent a road-surface attachment.
			# Keep one colour to avoid an apparent snap-mode flicker while moving
			# between trimmed lane geometry and the underlying road centerline.
			return Color(1.0, 0.55, 0.2)
		"junction":
			return Color(0.2, 0.85, 1.0)
		"junction_lane":
			return Color(0.12, 0.95, 0.88)
		"segment":
			return Color(1.0, 0.55, 0.2)
		_:
			return Color(1.0, 0.78, 0.20)

func _exit_hover_mode() -> void:
	if _hovered_segment != null and is_instance_valid(_hovered_segment):
		_hovered_segment.set_hovered(false)
	_hovered_segment = null

func _demolish_hover() -> void:
	var seg := _find_segment_under_cursor()
	if seg == _hovered_segment: return
	if _hovered_segment != null and is_instance_valid(_hovered_segment):
		_hovered_segment.set_hovered(false)
	_hovered_segment = seg
	if _hovered_segment != null:
		_hovered_segment.set_hovered(true)

func _demolish_click() -> void:
	var seg := _find_segment_under_cursor()
	if seg == null: return
	if _segment_is_protected(seg): return
	if _hovered_segment == seg: _hovered_segment = null
	_remove_segment_and_cleanup(seg)
	cost_changed.emit(total_cost())

func _segment_is_protected(seg: RoadSegment) -> bool:
	if seg.start_node != null and (seg.start_node.is_entry or seg.start_node.is_exit): return true
	if seg.end_node != null and (seg.end_node.is_entry or seg.end_node.is_exit): return true
	return false

func _reverse_click() -> void:
	var seg := _find_segment_under_cursor()
	if seg == null: return
	seg.reverse()
	RoadGraph.graph_changed.emit()
	_rebuild_neighbours(seg.start_node, seg)
	_rebuild_neighbours(seg.end_node, seg)

func _update_click() -> void:
	var seg := _find_segment_under_cursor()
	if seg == null: return
	if road_type == null or seg.road_type == null: return
	if seg.road_type.lane_layout_string == road_type.lane_layout_string \
			and is_equal_approx(seg.road_type.lane_width, road_type.lane_width) \
			and is_equal_approx(seg.road_type.speed_limit_kmh, road_type.speed_limit_kmh):
		return
	seg.setup(road_type, seg.curve)
	_clear_node_arc_overrides(seg.start_node)
	_clear_node_arc_overrides(seg.end_node)
	RoadGraph.graph_changed.emit()
	_rebuild_neighbours(seg.start_node, seg)
	_rebuild_neighbours(seg.end_node, seg)
	cost_changed.emit(total_cost())

func _clear_node_arc_overrides(node: RoadNode) -> void:
	if node == null: return
	ArcOverrides.clear_node_overrides(node)

func _find_segment_under_cursor() -> RoadSegment:
	var hit_raw: Variant = _ground_hit()
	if hit_raw == null: return null
	var hit: Vector3 = hit_raw
	var best: RoadSegment = null
	var best_dist: float = DEMOLISH_PICK_RADIUS
	for s in RoadGraph.segments:
		if not is_instance_valid(s): continue
		if s.curve == null or s.road_type == null: continue
		
		var length: float = s.curve.get_baked_length()
		
		# If length is extremely small, just use the node position
		if length < 0.1:
			if s.start_node != null:
				var d: float = Vector2(s.start_node.position.x - hit.x, s.start_node.position.z - hit.z).length()
				if d < best_dist:
					best_dist = d
					best = s
			continue
			
		var samples: int = maxi(2, int(length * 0.5))
		for i in range(samples + 1):
			var t: float = float(i) / float(samples)
			var p: Vector3 = s.curve.sample_baked(t * length)
			var d: float = Vector2(p.x - hit.x, p.z - hit.z).length()
			if d < best_dist:
				best_dist = d
				best = s
	return best

func _remove_segment_and_cleanup(seg: RoadSegment) -> void:
	if not is_instance_valid(seg): return
	var sn := seg.start_node
	var en := seg.end_node
	# Demote before unregister_segment() emits graph_changed, so LaneGraph and
	# JunctionRenderer rebuild against the final degree-two topology.
	_demote_automatic_junction_if_reduced(sn, seg)
	_demote_automatic_junction_if_reduced(en, seg)
	_detach_and_remove(seg)
	var removed_any: bool = false
	if _cleanup_node(sn): removed_any = true
	if _cleanup_node(en): removed_any = true
	if removed_any: RoadGraph.graph_changed.emit()

func _demote_automatic_junction_if_reduced(node: RoadNode, removed_segment: RoadSegment) -> void:
	if node == null or not node.auto_promoted_to_junction:
		return
	var remaining_connections: int = 0
	for entry in node.segment_ends:
		var connection: Dictionary = entry
		if connection.get("segment") != removed_segment:
			remaining_connections += 1
	if remaining_connections > 2:
		return
	node.forced_junction = false
	node.auto_promoted_to_junction = false

func _cleanup_node(node: RoadNode) -> bool:
	if node == null: return false
	if node.segment_ends.size() > 0: return false
	RoadSegment.clear_node_pillar(node)
	RoadGraph.nodes.erase(node)
	return true

func _resolve_end(raw: Vector3, origin: Vector3, origin_t_seg: Variant, origin_guide: Variant = null, adopt_snap_elevation: bool = false) -> Dictionary:
	var ray := _get_mouse_ray()
	var pos_r: Dictionary = SnapResolver.resolve_position(raw, ray["origin"], ray["dir"], settings, road_type, origin)
	var kind: String = str(pos_r["kind"])
	var pos: Vector3 = pos_r["point"]
	var t_seg: Variant = pos_r.get("t_segment")
	var dir_kind: String = ""
	if kind == "free":
		var start_node_target: RoadNode = null
		var start_node_value: Variant = _start_snap_target.get("node")
		if start_node_value is RoadNode:
			start_node_target = start_node_value
		# Turning Guideline off also disables a guide direction captured earlier
		# in the current road-building operation.
		var active_guide: Variant = origin_guide if settings.snap_guide else null
		var dir_r := SnapResolver.resolve_direction(
			origin, pos, origin_t_seg, active_guide, settings, start_node_target)
		pos = dir_r["point"]
		dir_kind = dir_r["kind"]

	if kind == "free" or kind == "guide":
		pos.y = _current_elevation
	elif adopt_snap_elevation:
		_current_elevation = pos.y
		_update_elevation_display()

	var snap_target: Dictionary = _make_snap_target(pos_r, adopt_snap_elevation)
	snap_target["point"] = pos
	return { "point": pos, "kind": kind, "t_segment": t_seg, "direction_kind": dir_kind, "snap_target": snap_target }

func _make_snap_target(result: Dictionary, capture_split_snapshot: bool = false) -> Dictionary:
	var segment_value: Variant = result.get("target_segment", result.get("t_segment"))
	var segment_start: RoadNode = null
	var segment_end: RoadNode = null
	var segment_road_type: RoadType = null
	var segment_curve_snapshot: Curve3D = null
	if segment_value is RoadSegment:
		segment_start = segment_value.start_node
		segment_end = segment_value.end_node
		segment_road_type = segment_value.road_type
		# Preview resolution runs every mouse frame. Duplicating an entire Curve3D
		# there creates substantial allocation churn as the network grows. Capture
		# the snapshot only on an actual click, when it is needed to split safely if
		# the opposite endpoint also targets this same original segment.
		if capture_split_snapshot and segment_value.curve != null:
			segment_curve_snapshot = segment_value.curve.duplicate() as Curve3D
	return {
		"kind": str(result.get("kind", "free")),
		"node": result.get("target_node"),
		"segment": segment_value,
		"segment_start_node": segment_start,
		"segment_end_node": segment_end,
		"segment_road_type": segment_road_type,
		"segment_curve_snapshot": segment_curve_snapshot,
		"point": result.get("point", Vector3.ZERO),
		"bake_dist": float(result.get("bake_dist", -1.0)),
	}

func _materialize_endpoint(pos: Vector3, target: Dictionary) -> RoadNode:
	var kind: String = str(target.get("kind", "free"))
	if kind in ["node", "junction", "junction_lane"]:
		var node_value: Variant = target.get("node")
		if node_value is RoadNode and RoadGraph.nodes.has(node_value):
			return node_value
		# An explicit target that disappeared after preview must fail safely; it
		# must never degrade into an unrelated free endpoint.
		return null

	if kind in ["segment", "lane"]:
		var segment_value: Variant = target.get("segment")
		var target_segment: RoadSegment = segment_value if segment_value is RoadSegment else null
		if not is_instance_valid(target_segment) or not RoadGraph.segments.has(target_segment):
			# The opposite endpoint may already have split the selected original
			# segment. Reacquire only a replacement that still touches one of the
			# original endpoint nodes; never fall back to an arbitrary nearby road.
			target_segment = _find_split_replacement_segment(target, pos)
		if is_instance_valid(target_segment):
			# Split the exact selected segment first. Waypoint removal is deferred
			# until the new junction boundary is calculated and exceeds that
			# approach's 40% extension limit; do not absorb merely by proximity.
			var split_node: RoadNode = _split_existing_segment(target_segment, pos)
			if split_node != null:
				return split_node
			# Only reuse an endpoint that belongs to the explicitly selected
			# segment. Do not attach to an unrelated nearby node.
			if target_segment.start_node != null and target_segment.get_endpoint_position(true).distance_to(pos) <= 0.25:
				return target_segment.start_node
			if target_segment.end_node != null and target_segment.get_endpoint_position(false).distance_to(pos) <= 0.25:
				return target_segment.end_node
		return null

	# Free ground and guideline endpoints must not be silently merged into
	# unrelated nodes merely because they are within RoadGraph.SNAP_RADIUS.
	return RoadGraph.get_or_create(pos, false, true)

func _find_split_replacement_segment(target: Dictionary, pos: Vector3) -> RoadSegment:
	var original_type_value: Variant = target.get("segment_road_type")
	var original_type: RoadType = original_type_value if original_type_value is RoadType else null
	var original_curve_value: Variant = target.get("segment_curve_snapshot")
	var original_curve: Curve3D = original_curve_value if original_curve_value is Curve3D else null
	if original_curve == null or original_curve.get_baked_length() < 0.1:
		return null
	var original_start: Variant = target.get("segment_start_node")
	var original_end: Variant = target.get("segment_end_node")
	var best_segment: RoadSegment = null
	var best_score: float = INF
	for candidate in RoadGraph.segments:
		if not is_instance_valid(candidate) or candidate.curve == null or candidate.road_type == null:
			continue
		if original_type != null and candidate.road_type != original_type:
			continue
		if not _curve_matches_original_at_target(candidate.curve, original_curve, pos):
			continue
		var closest: Dictionary = RoadOps._get_closest_point_on_curve(
			pos, candidate.curve, candidate.curve.get_baked_length())
		var score: float = float(closest.get("dist", INF))
		var shares_original_endpoint: bool = candidate.start_node == original_start \
			or candidate.end_node == original_start \
			or candidate.start_node == original_end \
			or candidate.end_node == original_end
		if not shares_original_endpoint:
			score += 0.25
		if score < best_score:
			best_score = score
			best_segment = candidate
	if best_segment == null or best_score > maxf(1.0, best_segment.road_type.total_width() * 0.5):
		return null
	return best_segment


func _curve_matches_original_at_target(candidate: Curve3D, original: Curve3D, target_point: Vector3) -> bool:
	if candidate == null or original == null:
		return false
	var candidate_length: float = candidate.get_baked_length()
	var original_length: float = original.get_baked_length()
	if candidate_length < 0.1 or original_length < 0.1:
		return false
	var candidate_hit: Dictionary = RoadOps._get_closest_point_on_curve(target_point, candidate, candidate_length)
	var original_hit: Dictionary = RoadOps._get_closest_point_on_curve(target_point, original, original_length)
	var candidate_point: Vector3 = candidate_hit["point"]
	var original_point: Vector3 = original_hit["point"]
	if Vector2(candidate_point.x - original_point.x, candidate_point.z - original_point.z).length() > 0.35:
		return false
	if absf(candidate_point.y - original_point.y) > 0.35:
		return false
	var candidate_bake: float = float(candidate_hit["bake"])
	var original_bake: float = float(original_hit["bake"])
	var candidate_before: Vector3 = candidate.sample_baked(maxf(0.0, candidate_bake - 0.25))
	var candidate_after: Vector3 = candidate.sample_baked(minf(candidate_length, candidate_bake + 0.25))
	var original_before: Vector3 = original.sample_baked(maxf(0.0, original_bake - 0.25))
	var original_after: Vector3 = original.sample_baked(minf(original_length, original_bake + 0.25))
	var candidate_tangent: Vector3 = candidate_after - candidate_before
	var original_tangent: Vector3 = original_after - original_before
	candidate_tangent.y = 0.0
	original_tangent.y = 0.0
	if candidate_tangent.length_squared() < 0.0001 or original_tangent.length_squared() < 0.0001:
		return false
	return absf(candidate_tangent.normalized().dot(original_tangent.normalized())) >= 0.97


func _absorb_target_waypoints(
		junction_node: RoadNode, target: Dictionary, incoming_curve: Curve3D,
		incoming_is_start: bool, incoming_half_width: float,
		protected_node: RoadNode = null) -> void:
	var kind: String = str(target.get("kind", "free"))
	if not (kind in ["node", "junction", "junction_lane", "segment", "lane"]):
		return
	if junction_node == null or junction_node.segment_ends.size() < 2 or incoming_curve == null:
		return
	_absorb_waypoints_into_junction(junction_node, incoming_curve, incoming_is_start, incoming_half_width, protected_node)


func _absorb_waypoints_into_junction(
		junction_node: RoadNode, incoming_curve: Curve3D, incoming_is_start: bool,
		incoming_half_width: float, protected_node: RoadNode = null) -> void:
	if junction_node == null or junction_node.segment_ends.size() < 2 or incoming_curve == null:
		return

	# Re-evaluate after each successful merge. One waypoint can become a new
	# junction approach to the next waypoint in a generated chain.
	var safety: int = 0
	# Each successful merge removes one node, so the starting node count is a
	# strict upper bound even while the graph is being mutated.
	var max_absorptions: int = maxi(1, RoadGraph.nodes.size())
	while safety < max_absorptions:
		safety += 1
		var candidates: Array[RoadNode] = RoadOps.get_absorbable_waypoints(
			junction_node, incoming_curve, incoming_is_start, road_type, protected_node)
		if candidates.is_empty():
			break
		var absorbed_any: bool = false
		for waypoint in candidates:
			if not RoadOps.is_absorbable_waypoint_for_junction(
					junction_node, waypoint, incoming_curve, road_type, incoming_is_start, protected_node):
				continue
			if _absorb_waypoint(waypoint, incoming_curve, junction_node, incoming_is_start, incoming_half_width) != null:
				absorbed_any = true
				break
		if not absorbed_any:
			break


func _promote_target_waypoint_to_junction(node: RoadNode) -> void:
	# A generated waypoint explicitly selected as the endpoint becomes a real
	# logical junction once the incoming road is attached. This also keeps the
	# renderer and lane builder from treating it as a mere curve control point.
	if node != null and node.is_waypoint and not node.forced_junction:
		node.forced_junction = true
		node.auto_promoted_to_junction = true


func _create_straight_chain_with_ports(start_node: RoadNode, end_node: RoadNode, rt: RoadType, start_port: Vector3, end_port: Vector3) -> void:
	if start_node == null or end_node == null or start_node == end_node:
		return
	var delta: Vector3 = end_port - start_port
	var length: float = delta.length()
	if length < 0.1:
		return
	var step: float = rt.lane_width * WAYPOINT_SPACING_LANES
	var count: int = maxi(1, int(ceil(length / step)))
	var previous_node: RoadNode = start_node
	var previous_port: Vector3 = start_port
	for i in range(1, count + 1):
		var next_port: Vector3 = end_port if i == count else start_port.lerp(end_port, float(i) / float(count))
		var next_node: RoadNode = end_node if i == count else RoadGraph.get_or_create(next_port, true, true)
		_create_segment_with_curve(previous_node, next_node, rt, _two_point_curve(previous_port, next_port))
		previous_node = next_node
		previous_port = next_port

func _destroy_preview() -> void:
	if _preview != null:
		_preview.queue_free()
		_preview = null

func _two_point_curve(a: Vector3, b: Vector3) -> Curve3D:
	var c := Curve3D.new()
	c.add_point(a)
	c.add_point(b)
	return c

func _road_profiles_match(a: RoadType, b: RoadType) -> bool:
	if a == null or b == null:
		return false
	return a.id == b.id \
		and a.lane_layout_string == b.lane_layout_string \
		and is_equal_approx(a.lane_width, b.lane_width) \
		and is_equal_approx(a.speed_limit_kmh, b.speed_limit_kmh) \
		and is_equal_approx(a.slab_thickness, b.slab_thickness)

func _absorb_waypoint(
		w: RoadNode,
		incoming_curve: Curve3D = null,
		incoming_node: RoadNode = null,
		incoming_is_start: bool = false,
		incoming_half_width: float = 0.0) -> RoadSegment:
	if not RoadOps._is_absorbable_degree_two_waypoint(w):
		return null
	var seg_a: RoadSegment = w.segment_ends[0]["segment"]
	var seg_b: RoadSegment = w.segment_ends[1]["segment"]
	if not is_instance_valid(seg_a) or not is_instance_valid(seg_b):
		return null
	if seg_a.curve == null or seg_b.curve == null or not _road_profiles_match(seg_a.road_type, seg_b.road_type):
		return null

	var a_is_start: bool = bool(w.segment_ends[0]["is_start"])
	var other_a: RoadNode = seg_a.end_node if a_is_start else seg_a.start_node
	var b_is_start: bool = bool(w.segment_ends[1]["is_start"])
	var other_b: RoadNode = seg_b.end_node if b_is_start else seg_b.start_node
	if other_a == null or other_b == null or other_a == other_b:
		return null

	var a_outer_port: Vector3 = seg_a.get_endpoint_position(not a_is_start)
	var b_outer_port: Vector3 = seg_b.get_endpoint_position(not b_is_start)
	# Join the two source curves at the absorbed node without flattening them.
	# Reversing a Curve3D requires swapping and negating its in/out handles.
	# This keeps both cubic spans (including their elevation profiles) intact.
	var merged_curve: Curve3D = _merge_curves_through_waypoint(
		seg_a.curve, a_is_start, seg_b.curve, not b_is_start)
	if merged_curve == null:
		return null
	if merged_curve.get_point_position(0).distance_to(a_outer_port) > 0.01 \
			or merged_curve.get_point_position(merged_curve.point_count - 1).distance_to(b_outer_port) > 0.01:
		return null
	var road_profile: RoadType = seg_a.road_type

	if not RoadOps.is_absorbed_segment_candidate_valid(
		other_a, other_b, merged_curve, road_profile, [seg_a, seg_b], incoming_node):
		return null

	# Clear node-owned support pillars before removing their parent segments.
	# The merged segment rebuilds endpoint supports from the validated new
	# geometry; an absorbed intermediate waypoint no longer owns a pillar.
	RoadSegment.clear_node_pillar(w)
	RoadSegment.clear_node_pillar(other_a)
	RoadSegment.clear_node_pillar(other_b)

	# Batch graph mutations so lane/junction systems never rebuild against a
	# temporarily disconnected topology. All validation has already succeeded.
	RoadGraph.begin_batch()
	_detach_and_remove(seg_a)
	_detach_and_remove(seg_b)
	w.segment_ends.clear()
	RoadGraph.nodes.erase(w)
	var merged_segment: RoadSegment = _create_segment_with_curve(
		other_a, other_b, road_profile, merged_curve)
	RoadGraph.end_batch()
	return merged_segment

func _merge_curves_through_waypoint(
		curve_a: Curve3D, reverse_a: bool, curve_b: Curve3D, reverse_b: bool) -> Curve3D:
	if curve_a == null or curve_b == null or curve_a.point_count < 2 or curve_b.point_count < 2:
		return null
	var merged := Curve3D.new()
	merged.bake_interval = minf(curve_a.bake_interval, curve_b.bake_interval)
	if not _append_oriented_curve(merged, curve_a, reverse_a):
		return null
	if not _append_oriented_curve(merged, curve_b, reverse_b):
		return null
	return merged if merged.point_count >= 3 else null

func _append_oriented_curve(target: Curve3D, source: Curve3D, reverse: bool) -> bool:
	if target == null or source == null or source.point_count < 2:
		return false
	var count: int = source.point_count
	for i in range(count):
		var source_index: int = count - 1 - i if reverse else i
		var position: Vector3 = source.get_point_position(source_index)
		var in_handle: Vector3 = source.get_point_in(source_index)
		var out_handle: Vector3 = source.get_point_out(source_index)
		if reverse:
			in_handle = -source.get_point_out(source_index)
			out_handle = -source.get_point_in(source_index)

		if target.point_count == 0:
			target.add_point(position, in_handle, out_handle)
		elif i == 0:
			var join_index: int = target.point_count - 1
			if target.get_point_position(join_index).distance_to(position) > 0.10:
				return false
			# Preserve the incoming handle from the first curve and take the
			# outgoing handle from the second curve at the shared waypoint.
			target.set_point_out(join_index, out_handle)
		else:
			target.add_point(position, in_handle, out_handle)
	return true

func _segment_has_curve(seg: RoadSegment) -> bool:
	if seg.curve == null or seg.curve.point_count < 2: return false
	var n := seg.curve.point_count - 1
	return seg.curve.get_point_out(0).length_squared() > 0.001 \
		or seg.curve.get_point_in(n).length_squared() > 0.001

func _get_segment_handles(seg: RoadSegment, from_node: RoadNode, to_node: RoadNode) -> Dictionary:
	var c := seg.curve
	var n := c.point_count - 1
	if from_node == seg.start_node:
		return {
			"from_out": c.get_point_out(0),
			"to_in": c.get_point_in(n),
		}
	else:
		return {
			"from_out": -c.get_point_in(n),
			"to_in": -c.get_point_out(0),
		}

func _create_chain(start_node: RoadNode, end_node: RoadNode, rt: RoadType) -> void:
	if start_node == end_node: return
	var dir: Vector3 = end_node.position - start_node.position
	var length: float = dir.length()
	if length < 0.1: return
	dir = dir.normalized()
	var step: float = rt.lane_width * WAYPOINT_SPACING_LANES
	var count: int = maxi(1, int(ceil(length / step)))
	if count == 1:
		_create_segment(start_node, end_node, rt)
		return
	var prev: RoadNode = start_node
	for i in range(1, count + 1):
		if i == count:
			_create_segment(prev, end_node, rt)
		else:
			var pos: Vector3 = start_node.position + dir * (length * float(i) / float(count))
			var mid := RoadGraph.get_or_create_waypoint(pos)
			_create_segment(prev, mid, rt)
			prev = mid

func _create_segment(start_node: RoadNode, end_node: RoadNode, rt: RoadType) -> RoadSegment:
	if start_node == end_node: return null
	var seg := RoadSegment.new()
	seg.start_node = start_node
	seg.end_node = end_node
	# Register both physical connections before setup() builds the mesh so the
	# new segment receives its final per-port junction insets on the first build.
	start_node.add_segment_end(seg, true)
	end_node.add_segment_end(seg, false)
	seg.setup(rt, _two_point_curve(start_node.position, end_node.position))
	_segments_root.add_child(seg)
	_segments.append(seg)
	RoadGraph.register_segment(seg)
	_rebuild_neighbours(start_node, seg)
	_rebuild_neighbours(end_node, seg)
	return seg

func _create_segment_with_curve(start_node: RoadNode, end_node: RoadNode, rt: RoadType, c: Curve3D) -> RoadSegment:
	if start_node == end_node: return null
	var seg := RoadSegment.new()
	seg.start_node = start_node
	seg.end_node = end_node
	start_node.add_segment_end(seg, true)
	end_node.add_segment_end(seg, false)
	seg.setup(rt, c)
	_segments_root.add_child(seg)
	_segments.append(seg)
	RoadGraph.register_segment(seg)
	_rebuild_neighbours(start_node, seg)
	_rebuild_neighbours(end_node, seg)
	return seg

func _rebuild_neighbours(node: RoadNode, exclude: RoadSegment) -> void:
	if node == null or node.segment_ends.size() < 2:
		return
	# Ordinary pass-through waypoints have no junction inset, so rebuilding all
	# their neighbours on every chain subdivision is pure mesh work with no
	# geometry change. Real bends and junctions still refresh their approaches.
	if node.is_pass_through() or node.is_pure_waypoint():
		return
	for entry in node.segment_ends:
		var e: Dictionary = entry
		var s: RoadSegment = e["segment"]
		if s == exclude: continue
		if is_instance_valid(s): s.rebuild_mesh()

func _split_existing_segment(seg: RoadSegment, at: Vector3) -> RoadNode:
	if not is_instance_valid(seg): return null
	var old_start: RoadNode = seg.start_node
	var old_end: RoadNode = seg.end_node
	var rt: RoadType = seg.road_type
	var baked_length: float = seg.curve.get_baked_length()
	var res: Dictionary = RoadOps._get_closest_point_on_curve(at, seg.curve, baked_length)
	var baked_distance: float = float(res["bake"])
	if baked_distance < 0.1 or baked_distance > baked_length - 0.1:
		return null

	# RoadOps reports a distance along Curve3D's baked polyline. Convert the
	# normalized location to true cubic arc length before exact subdivision.
	var exact_length: float = CurveMath.get_arc_length(seg.curve)
	if baked_length <= 0.0001 or exact_length <= 0.0001:
		return null
	var split_distance: float = clampf(baked_distance / baked_length, 0.0, 1.0) * exact_length

	# Slice before queue_free() so the original curve remains an explicit source
	# for both replacement pieces. The split node is taken from the exact shared
	# De Casteljau endpoint, keeping both new curves and the graph node aligned.
	var first_curve: Curve3D = CurveMath.slice(seg.curve, 0.0, split_distance)
	var second_curve: Curve3D = CurveMath.slice(seg.curve, split_distance, exact_length)
	if first_curve.point_count < 2 or second_curve.point_count < 2:
		return null
	var split_point: Vector3 = first_curve.get_point_position(first_curve.point_count - 1)
	_detach_and_remove(seg)
	var mid: RoadNode = RoadGraph.get_or_create(split_point, false, true)
	_create_segment_with_curve(old_start, mid, rt, first_curve)
	_create_segment_with_curve(mid, old_end, rt, second_curve)
	return mid

func _detach_and_remove(seg: RoadSegment) -> void:
	var sn := seg.start_node
	var en := seg.end_node
	_remove_end_from(sn, seg)
	_remove_end_from(en, seg)
	RoadGraph.unregister_segment(seg)
	_segments.erase(seg)
	if is_instance_valid(seg): seg.queue_free()
	if sn != null:
		for entry in sn.segment_ends:
			var e: Dictionary = entry
			var s: RoadSegment = e["segment"]
			if is_instance_valid(s): s.rebuild_mesh()
	if en != null:
		for entry in en.segment_ends:
			var e: Dictionary = entry
			var s: RoadSegment = e["segment"]
			if is_instance_valid(s): s.rebuild_mesh()

func _remove_end_from(node: RoadNode, seg: RoadSegment) -> void:
	if node == null: return
	var filtered: Array = []
	for e in node.segment_ends:
		if e["segment"] != seg: filtered.append(e)
	node.segment_ends = filtered

func _ground_hit(y_level: float = 0.0) -> Variant:
	var cam := get_viewport().get_camera_3d()
	if cam == null: return null
	var m := get_viewport().get_mouse_position()
	var from := cam.project_ray_origin(m)
	var dir := cam.project_ray_normal(m)
	var plane := Plane(Vector3.UP, y_level)
	var hit_raw: Variant = plane.intersects_ray(from, dir)
	if hit_raw == null: return null
	var hit: Vector3 = hit_raw
	hit.x = clampf(hit.x, -level_half_size, level_half_size)
	hit.z = clampf(hit.z, -level_half_size, level_half_size)
	return hit

func _get_mouse_ray() -> Dictionary:
	var cam := get_viewport().get_camera_3d()
	if cam == null: return {}
	var m := get_viewport().get_mouse_position()
	return {
		"origin": cam.project_ray_origin(m),
		"dir": cam.project_ray_normal(m)
	}
	
func _get_min_radius(curve: Curve3D) -> float:
	var min_r := INF
	var length := curve.get_baked_length()
	var steps := 24 # Enough to catch tight curves
	for i in range(steps + 1):
		var t := float(i) / float(steps)
		var r := _get_radius_at(curve, t)
		if r < min_r:
			min_r = r
	return min_r

func _get_radius_at(curve: Curve3D, t: float) -> float:
	var dt := 0.01
	var t0 := clampf(t - dt, 0.0, 1.0)
	var t1 := clampf(t + dt, 0.0, 1.0)
	
	var p0 := curve.sample_baked(t0 * curve.get_baked_length())
	var p1 := curve.sample_baked(t * curve.get_baked_length())
	var p2 := curve.sample_baked(t1 * curve.get_baked_length())
	
	p0.y = 0.0
	p1.y = 0.0
	p2.y = 0.0
	
	var v1 := p1 - p0
	var v2 := p2 - p1
	var len1 := v1.length()
	var len2 := v2.length()
	if len1 < 0.001 or len2 < 0.001:
		return INF
		
	v1 = v1.normalized()
	v2 = v2.normalized()
	
	var dot := clampf(v1.dot(v2), -1.0, 1.0)
	var angle := acos(dot)
	if angle < 0.001:
		return INF # Straight line, infinite radius
		
	var avg_len := (len1 + len2) * 0.5
	return avg_len / angle

func _is_placement_valid(
		start: Vector3, end: Vector3,
		t_start: Variant, t_end: Variant,
		curve: Curve3D,
		start_target: Dictionary = {}, end_target: Dictionary = {}) -> bool:
	if not _is_snap_target_materializable(start_target, start, "start"):
		return false
	if not _is_snap_target_materializable(end_target, end, "end"):
		return false

	var start_kind: String = str(start_target.get("kind", "free"))
	var end_kind: String = str(end_target.get("kind", "free"))
	if start_kind in ["node", "junction", "junction_lane"] \
			and end_kind in ["node", "junction", "junction_lane"]:
		if start_target.get("node") == end_target.get("node"):
			RoadOps.last_placement_rejection_reason = "both road ends target the same junction node"
			return false

	var target_segments: Array = []
	var connection_targets: Array = []
	var targets: Array[Dictionary] = [start_target, end_target]
	for i in targets.size():
		var target: Dictionary = targets[i]
		var kind: String = str(target.get("kind", "free"))
		var target_point: Vector3 = target.get("point", start if i == 0 else end)
		if kind in ["node", "junction", "junction_lane"]:
			var node_value: Variant = target.get("node")
			if node_value is RoadNode:
				connection_targets.append({
					"kind": kind, "node": node_value, "point": target_point, "is_start": i == 0,
				})
		elif kind in ["segment", "lane"]:
			var segment_value: Variant = target.get("segment")
			if segment_value is RoadSegment:
				var target_segment: RoadSegment = segment_value
				if not target_segments.has(target_segment):
					target_segments.append(target_segment)
				connection_targets.append({
					"kind": kind,
					"segment": target_segment,
					"point": target_point,
					"bake_dist": float(target.get("bake_dist", -1.0)),
					"is_start": i == 0,
				})

	var half_width: float = road_type.total_width() * 0.5
	var valid: bool = RoadOps.is_placement_valid(
		start, end, curve, half_width, target_segments, connection_targets, road_type)
	if valid and curve != null:
		var min_radius: float = _get_min_radius(curve)
		var required_radius: float = half_width + (1.5 * road_type.lane_width)
		if min_radius < required_radius:
			valid = false
			RoadOps.last_placement_rejection_reason = "curve radius %.2f m is below the %.2f m minimum" % [min_radius, required_radius]
	return valid

func _is_snap_target_materializable(target: Dictionary, position: Vector3, endpoint_name: String) -> bool:
	var kind: String = str(target.get("kind", "free"))
	if kind in ["free", "guide"]:
		return true

	if kind in ["node", "junction", "junction_lane"]:
		var node_value: Variant = target.get("node")
		if node_value is RoadNode and RoadGraph.nodes.has(node_value):
			return true
		RoadOps.last_placement_rejection_reason = "%s snap target is no longer a valid junction node" % endpoint_name
		return false

	if kind in ["segment", "lane"]:
		var segment_value: Variant = target.get("segment")
		if not (segment_value is RoadSegment):
			RoadOps.last_placement_rejection_reason = "%s snap target has no road segment" % endpoint_name
			return false
		var segment: RoadSegment = segment_value
		if not is_instance_valid(segment) or not RoadGraph.segments.has(segment) \
				or segment.curve == null:
			RoadOps.last_placement_rejection_reason = "%s snap target road no longer exists" % endpoint_name
			return false
		var segment_length: float = segment.curve.get_baked_length()
		var closest: Dictionary = RoadOps._get_closest_point_on_curve(
			position, segment.curve, segment_length)
		var split_distance: float = float(closest.get("bake", -1.0))
		if split_distance <= 0.1 or split_distance >= segment_length - 0.1:
			# A lane hit at a junction's trimmed endpoint should have been converted
			# to its logical node target by SnapResolver. A remaining split target at
			# the physical segment endpoint cannot be split into two valid segments.
			RoadOps.last_placement_rejection_reason = "%s road snap is too close to a segment endpoint to split" % endpoint_name
			return false
		return true

	RoadOps.last_placement_rejection_reason = "%s snap target type '%s' cannot be materialized" % [endpoint_name, kind]
	return false


func _report_placement_rejection() -> void:
	var reason: String = RoadOps.last_placement_rejection_reason
	if reason.is_empty():
		reason = "placement validation failed without a specific reason"
	var start_kind: String = str(_start_snap_target.get("kind", "free"))
	var end_kind: String = str(_end_snap_target.get("kind", "free"))
	print("[road_builder] placement rejected: %s (start=%s, end=%s)" % [
		reason, start_kind, end_kind,
	])

func _cleanup_degenerate_segments() -> void:
	var to_remove: Array[RoadSegment] = []
	for s in RoadGraph.segments:
		if not is_instance_valid(s): continue
		# If the segment has zero length, it's an invisible remnant
		if s.curve.get_baked_length() < 0.1:
			to_remove.append(s)
	for s in to_remove:
		_remove_segment_and_cleanup(s)

# ---------------------------------------------------------------- move it tool

func _move_hover() -> void:
	if _move_is_dragging: return
	var hit_raw: Variant = _ground_hit()
	if hit_raw == null: return
	var hit: Vector3 = hit_raw
	
	# If we have a selection, check if we are hovering over the entity itself
	if _move_selected_node != null:
		if hit.distance_to(_move_selected_node.position) < 2.0:
			# Optional: could highlight the node here
			pass

func _move_click_pressed() -> void:
	var hit_raw: Variant = _ground_hit(0.0)
	if hit_raw == null: return
	var hit: Vector3 = hit_raw
	var ray := _get_mouse_ray()
	var ray_origin: Vector3 = ray["origin"]
	var ray_dir: Vector3 = ray["dir"]

	# On junctions, test all orange connection handles first and choose the
	# nearest ray hit. Do not let the first entry in segment_ends steal a click
	# from a different handle whose hit region overlaps it.
	if _move_selected_node != null:
		var best_port_seg: RoadSegment = null
		var best_port_is_start: bool = false
		var best_port_distance: float = MOVE_HANDLE_PICK_RADIUS
		for entry in _move_selected_node.segment_ends:
			var seg: RoadSegment = entry["segment"]
			var is_start: bool = bool(entry["is_start"])
			if seg == null or seg.curve == null or seg.curve.point_count < 2:
				continue
			var port_handle_pos: Vector3 = _move_port_handle_position(seg, is_start)
			var to_port: Vector3 = port_handle_pos - ray_origin
			var port_proj: float = to_port.dot(ray_dir)
			if port_proj <= 0.0:
				continue
			var port_distance: float = (ray_origin + ray_dir * port_proj).distance_to(port_handle_pos)
			if port_distance < best_port_distance:
				best_port_distance = port_distance
				best_port_seg = seg
				best_port_is_start = is_start
		# Also measure the green center handle. Where its hit area overlaps an
		# orange handle's hit area, the closest actual handle wins.
		var center_distance: float = INF
		var to_center: Vector3 = _move_selected_node.position - ray_origin
		var center_proj: float = to_center.dot(ray_dir)
		if center_proj > 0.0:
			var measured_center_distance: float = (ray_origin + ray_dir * center_proj).distance_to(_move_selected_node.position)
			if measured_center_distance < MOVE_NODE_PICK_RADIUS:
				center_distance = measured_center_distance

		# Test Bezier tangents and choose the closest of the orange, cyan, and
		# green targets. This removes the old first-entry-wins behaviour.
		var best_handle_seg: RoadSegment = null
		var best_handle_is_start: bool = false
		var best_handle_distance: float = 2.5
		for entry in _move_selected_node.segment_ends:
			var seg: RoadSegment = entry["segment"]
			var is_start: bool = bool(entry["is_start"])
			if seg == null or seg.curve == null or seg.curve.point_count < 2:
				continue
			var endpoint_pos: Vector3 = seg.get_endpoint_position(is_start)
			var handle_vec: Vector3 = _get_endpoint_handle_vector(seg, is_start, true)
			var handle_pos: Vector3 = endpoint_pos + handle_vec
			var to_handle: Vector3 = handle_pos - ray_origin
			var handle_proj: float = to_handle.dot(ray_dir)
			if handle_proj <= 0.0:
				continue
			var handle_distance: float = (ray_origin + ray_dir * handle_proj).distance_to(handle_pos)
			if handle_distance < best_handle_distance:
				best_handle_distance = handle_distance
				best_handle_seg = seg
				best_handle_is_start = is_start
		if best_port_seg != null and best_port_distance <= center_distance and best_port_distance <= best_handle_distance:
			_start_move_drag("endpoint", best_port_seg, best_port_is_start, hit)
			return
		if center_distance < best_handle_distance:
			_start_move_drag("node", null, false, hit)
			return
		if best_handle_seg != null:
			_start_move_drag("handle", best_handle_seg, best_handle_is_start, hit)
			return

	elif _move_selected_segment != null:
		var seg: RoadSegment = _move_selected_segment
		if seg.curve != null and seg.curve.point_count >= 2:
			var last: int = seg.curve.point_count - 1
			var p0: Vector3 = seg.get_endpoint_position(true)
			var p3: Vector3 = seg.get_endpoint_position(false)
			var h_out: Vector3 = seg.curve.get_point_out(0)
			var h_in: Vector3 = seg.curve.get_point_in(last)
			if h_out.length_squared() < 0.01:
				h_out = seg.get_endpoint_outward_tangent(true) * (p0.distance_to(p3) / 3.0)
			if h_in.length_squared() < 0.01:
				h_in = seg.get_endpoint_outward_tangent(false) * (p0.distance_to(p3) / 3.0)

			var handle_pos_start: Vector3 = p0 + h_out
			var to_h1: Vector3 = handle_pos_start - ray_origin
			var proj1: float = to_h1.dot(ray_dir)
			if proj1 > 0.0 and (ray_origin + ray_dir * proj1).distance_to(handle_pos_start) < 2.5:
				_start_move_drag("handle", seg, true, hit)
				return

			var handle_pos_end: Vector3 = p3 + h_in
			var to_h2: Vector3 = handle_pos_end - ray_origin
			var proj2: float = to_h2.dot(ray_dir)
			if proj2 > 0.0 and (ray_origin + ray_dir * proj2).distance_to(handle_pos_end) < 2.5:
				_start_move_drag("handle", seg, false, hit)
				return

	if _move_selected_node != null:
		var to_node: Vector3 = _move_selected_node.position - ray_origin
		var node_proj: float = to_node.dot(ray_dir)
		if node_proj > 0.0 and (ray_origin + ray_dir * node_proj).distance_to(_move_selected_node.position) < MOVE_NODE_PICK_RADIUS:
			_start_move_drag("node", null, false, hit)
			return

	if _move_selected_segment != null:
		var seg: RoadSegment = _move_selected_segment
		var start_node_pos: Vector3 = seg.start_node.position
		var to_start: Vector3 = start_node_pos - ray_origin
		var start_proj: float = to_start.dot(ray_dir)
		if start_proj > 0.0 and (ray_origin + ray_dir * start_proj).distance_to(start_node_pos) < 2.5:
			_move_selected_node = seg.start_node
			_move_selected_segment = null
			_update_move_gizmos()
			_start_move_drag("node", null, false, hit)
			return

		var end_node_pos: Vector3 = seg.end_node.position
		var to_end: Vector3 = end_node_pos - ray_origin
		var end_proj: float = to_end.dot(ray_dir)
		if end_proj > 0.0 and (ray_origin + ray_dir * end_proj).distance_to(end_node_pos) < 2.5:
			_move_selected_node = seg.end_node
			_move_selected_segment = null
			_update_move_gizmos()
			_start_move_drag("node", null, false, hit)
			return

		var res: Dictionary = RoadOps._get_closest_point_on_curve(hit, seg.curve, seg.curve.get_baked_length())
		if res["dist"] < 2.5:
			_start_move_drag("segment", seg, false, hit)
			return

	var best_node: RoadNode = null
	var best_node_distance: float = 5.0
	for node in RoadGraph.nodes:
		var to_node: Vector3 = node.position - ray_origin
		var projection: float = to_node.dot(ray_dir)
		if projection > 0.0:
			var distance: float = (ray_origin + ray_dir * projection).distance_to(node.position)
			if distance < best_node_distance:
				best_node_distance = distance
				best_node = node

	if best_node != null:
		_move_selected_node = best_node
		_move_selected_segment = null
		_update_move_gizmos()
		return

	var best_segment: RoadSegment = null
	var best_segment_distance: float = 10.0
	for seg in RoadGraph.segments:
		if seg.curve == null: continue
		var length: float = seg.curve.get_baked_length()
		var steps: int = maxi(8, int(length / 2.0))
		for i in range(steps + 1):
			var point: Vector3 = seg.curve.sample_baked((float(i) / float(steps)) * length)
			var to_point: Vector3 = point - ray_origin
			var projection: float = to_point.dot(ray_dir)
			if projection > 0.0:
				var distance: float = (ray_origin + ray_dir * projection).distance_to(point)
				if distance < best_segment_distance:
					best_segment_distance = distance
					best_segment = seg

	if best_segment != null:
		_move_selected_segment = best_segment
		_move_selected_node = null
		_update_move_gizmos()
		return

	_move_selected_node = null
	_move_selected_segment = null
	_update_move_gizmos()

func _start_move_drag(target_type: String, target_seg: RoadSegment, is_start: bool, mouse_hit: Vector3) -> void:
	_move_is_dragging = true
	_move_drag_target = target_type
	_move_drag_segment = target_seg
	_move_drag_node_side = is_start

	_move_backup_curves.clear()
	_move_backup_nodes.clear()
	_move_drag_start_handles.clear()
	_move_drag_start_segment_offset = 0.0
	_move_drag_handle_cursor_offset = Vector3.ZERO
	_move_drag_handle_start_vector = Vector3.ZERO
	_move_alt_enabled = false
	_move_alt_node = null
	_move_alt_start_handles.clear()
	_move_alt_start_active_handle = Vector3.ZERO

	if target_type == "node":
		_move_drag_start_node_pos = _move_selected_node.position
		var plane := Plane(Vector3.UP, _move_selected_node.position.y)
		var cam := get_viewport().get_camera_3d()
		var from: Vector3 = cam.project_ray_origin(get_viewport().get_mouse_position())
		var dir: Vector3 = cam.project_ray_normal(get_viewport().get_mouse_position())
		var plane_hit: Variant = plane.intersects_ray(from, dir)
		if plane_hit != null:
			_move_drag_start_mouse = plane_hit
		else:
			_move_drag_start_mouse = mouse_hit
			_move_drag_start_mouse.y = _move_selected_node.position.y

		_move_backup_nodes[_move_selected_node] = _move_selected_node.position
		for entry in _move_selected_node.segment_ends:
			var seg: RoadSegment = entry["segment"]
			if seg != null and seg.curve != null:
				_move_backup_curves[seg] = seg.curve.duplicate()

	elif target_type == "endpoint":
		if target_seg == null or target_seg.curve == null or target_seg.curve.point_count < 2:
			_move_is_dragging = false
			return
		_move_drag_start_endpoint_pos = target_seg.get_endpoint_position(is_start)
		_move_backup_curves[target_seg] = target_seg.curve.duplicate()
		var plane := Plane(Vector3.UP, _move_drag_start_endpoint_pos.y)
		var cam := get_viewport().get_camera_3d()
		var from: Vector3 = cam.project_ray_origin(get_viewport().get_mouse_position())
		var dir: Vector3 = cam.project_ray_normal(get_viewport().get_mouse_position())
		var plane_hit: Variant = plane.intersects_ray(from, dir)
		if plane_hit != null:
			_move_drag_start_mouse = plane_hit
		else:
			_move_drag_start_mouse = mouse_hit
			_move_drag_start_mouse.y = _move_drag_start_endpoint_pos.y

	elif target_type == "handle":
		_move_backup_curves[_move_drag_segment] = _move_drag_segment.curve.duplicate()
		var endpoint_pos: Vector3 = _move_drag_segment.get_endpoint_position(is_start)
		_move_drag_handle_start_vector = _get_endpoint_handle_vector(_move_drag_segment, is_start, true)
		var handle_target: Vector3 = endpoint_pos + Vector3(
			_move_drag_handle_start_vector.x, 0.0, _move_drag_handle_start_vector.z
		)
		var handle_plane := Plane(Vector3.UP, endpoint_pos.y)
		var mouse_ray: Dictionary = _get_mouse_ray()
		if not mouse_ray.is_empty():
			var plane_hit: Variant = handle_plane.intersects_ray(mouse_ray["origin"], mouse_ray["dir"])
			if plane_hit != null:
				_move_drag_handle_cursor_offset = handle_target - plane_hit
				_move_drag_handle_cursor_offset.y = 0.0
		if Input.is_key_pressed(KEY_ALT):
			_capture_alt_locked_handles()

	elif target_type == "segment":
		_move_backup_curves[_move_drag_segment] = _move_drag_segment.curve.duplicate()
		var last: int = _move_drag_segment.curve.point_count - 1
		var chord: Vector3 = _move_drag_segment.get_endpoint_position(false) - _move_drag_segment.get_endpoint_position(true)
		var straight_out: Vector3 = chord / 3.0
		var straight_in: Vector3 = -chord / 3.0
		var initial_out: Vector3 = _move_drag_segment.curve.get_point_out(0)
		var initial_in: Vector3 = _move_drag_segment.curve.get_point_in(last)
		# Curve3D represents a straight two-point segment with both handles at
		# zero. Adding a perpendicular bow directly to those vectors makes their
		# direction jump sideways on the first drag update. Convert this specific
		# straight-line case to its equivalent one-third-chord cubic controls first.
		# Do not replace just one zero handle on an already-curved segment: that
		# zero may be intentional and must remain part of its starting shape.
		if initial_out.length_squared() < 0.0001 and initial_in.length_squared() < 0.0001:
			initial_out = straight_out
			initial_in = straight_in
		_move_drag_start_handles[_move_drag_segment] = {
			"out": initial_out,
			"in": initial_in
		}
		chord.y = 0.0
		if chord.length_squared() > 0.0001:
			var perp := Vector3(-chord.normalized().z, 0.0, chord.normalized().x)
			var segment_plane_y: float = (_move_drag_segment.get_endpoint_position(true).y + _move_drag_segment.get_endpoint_position(false).y) * 0.5
			var segment_plane := Plane(Vector3.UP, segment_plane_y)
			var cam := get_viewport().get_camera_3d()
			var from: Vector3 = cam.project_ray_origin(get_viewport().get_mouse_position())
			var ray_direction: Vector3 = cam.project_ray_normal(get_viewport().get_mouse_position())
			var plane_hit: Variant = segment_plane.intersects_ray(from, ray_direction)
			var start_hit: Vector3 = plane_hit if plane_hit != null else mouse_hit
			var from_start := start_hit - _move_drag_segment.get_endpoint_position(true)
			from_start.y = 0.0
			_move_drag_start_segment_offset = from_start.dot(perp)

func _move_drag_update() -> void:
	if not _move_is_dragging: return

	# Alt can be pressed or released while a handle is already being dragged.
	# Capture the connected handles on the transition into Alt mode so the
	# junction does not jump when the modifier is first pressed.
	if _move_drag_target == "handle":
		var alt_pressed: bool = Input.is_key_pressed(KEY_ALT)
		if alt_pressed and not _move_alt_enabled:
			_capture_alt_locked_handles()
		elif not alt_pressed and _move_alt_enabled:
			_move_alt_enabled = false
			_move_alt_node = null
			_move_alt_start_handles.clear()
			_move_alt_start_active_handle = Vector3.ZERO

	var plane_y: float = 0.0
	if _move_drag_target in ["endpoint", "handle"] and _move_drag_segment != null:
		plane_y = _move_drag_segment.get_endpoint_position(_move_drag_node_side).y
	elif _move_drag_target == "segment" and _move_drag_segment != null:
		plane_y = (_move_drag_segment.get_endpoint_position(true).y + _move_drag_segment.get_endpoint_position(false).y) * 0.5
	elif _move_selected_node != null:
		plane_y = _move_selected_node.position.y

	var hit_raw: Variant = _ground_hit(plane_y)
	if hit_raw == null: return
	var hit: Vector3 = hit_raw

	if _move_drag_target == "node":
		var delta: Vector3 = hit - _move_drag_start_mouse
		delta.y = 0.0
		var new_pos: Vector3 = _move_drag_start_node_pos + delta
		_move_selected_node.position = new_pos
		RoadSegment.clear_node_pillar(_move_selected_node)

		# Translate each physical endpoint by the same delta instead of snapping
		# it to the logical node center. This preserves any existing port offset.
		for entry in _move_selected_node.segment_ends:
			var seg: RoadSegment = entry["segment"]
			if seg == null or seg.curve == null: continue
			var is_start: bool = bool(entry["is_start"])
			var backup_curve: Curve3D = _move_backup_curves.get(seg)
			if backup_curve == null or backup_curve.point_count == 0: continue
			var point_index: int = 0 if is_start else backup_curve.point_count - 1
			seg.curve.set_point_position(point_index, backup_curve.get_point_position(point_index) + delta)
			RoadSegment.clear_node_pillar(seg.start_node)
			RoadSegment.clear_node_pillar(seg.end_node)
			seg.rebuild_mesh()
			_rebuild_neighbours(seg.start_node, seg)
			_rebuild_neighbours(seg.end_node, seg)
		_update_move_gizmos()

	elif _move_drag_target == "endpoint":
		var delta: Vector3 = hit - _move_drag_start_mouse
		delta.y = 0.0 # Phase 2 keeps endpoint editing horizontal; elevation remains unchanged.
		var new_endpoint_pos: Vector3 = _move_drag_start_endpoint_pos + delta
		var seg: RoadSegment = _move_drag_segment
		var point_index: int = 0 if _move_drag_node_side else seg.curve.point_count - 1
		seg.curve.set_point_position(point_index, new_endpoint_pos)
		RoadSegment.clear_node_pillar(seg.start_node)
		RoadSegment.clear_node_pillar(seg.end_node)
		seg.rebuild_mesh()
		_rebuild_neighbours(seg.start_node, seg)
		_rebuild_neighbours(seg.end_node, seg)
		_update_move_gizmos()

	elif _move_drag_target == "handle":
		var endpoint_pos: Vector3 = _move_drag_segment.get_endpoint_position(_move_drag_node_side)
		var last: int = _move_drag_segment.curve.point_count - 1
		var other_endpoint: Vector3 = _move_drag_segment.get_endpoint_position(not _move_drag_node_side)
		var segment_length: float = endpoint_pos.distance_to(other_endpoint)
		# The cyan handle is the Bezier control point. Keep the mouse-to-control-
		# point offset captured at click time, so the first movement is continuous
		# even when the road endpoint is elevated or the camera is perspective.
		var target_handle_point: Vector3 = hit + _move_drag_handle_cursor_offset
		var horizontal_handle: Vector2 = Vector2(
			target_handle_point.x - endpoint_pos.x,
			target_handle_point.z - endpoint_pos.z
		)
		var max_handle_length: float = maxf(segment_length * 0.75, 0.25)
		var vertical_handle: float = clampf(_move_drag_handle_start_vector.y, -max_handle_length, max_handle_length)
		var max_horizontal_length: float = sqrt(maxf(0.0, max_handle_length * max_handle_length - vertical_handle * vertical_handle))
		if horizontal_handle.length() > max_horizontal_length and horizontal_handle.length() > 0.0001:
			horizontal_handle = horizontal_handle.normalized() * max_horizontal_length
		# Keep a small selectable handle rather than letting it collapse to a zero
		# vector, which the gizmo renderer would otherwise replace with its visual
		# straight-road fallback at one-third of the segment length.
		var min_handle_length: float = minf(maxf(segment_length * 0.025, 0.15), max_handle_length)
		var current_handle_length: float = Vector3(horizontal_handle.x, vertical_handle, horizontal_handle.y).length()
		if current_handle_length < min_handle_length:
			var handle_direction: Vector2 = horizontal_handle.normalized()
			if handle_direction.length_squared() < 0.0001:
				handle_direction = Vector2(_move_drag_handle_start_vector.x, _move_drag_handle_start_vector.z).normalized()
			if handle_direction.length_squared() < 0.0001:
				var fallback_tangent: Vector3 = _move_drag_segment.get_endpoint_outward_tangent(_move_drag_node_side)
				handle_direction = Vector2(fallback_tangent.x, fallback_tangent.z).normalized()
			var required_horizontal: float = sqrt(maxf(0.0, min_handle_length * min_handle_length - vertical_handle * vertical_handle))
			horizontal_handle = handle_direction * required_horizontal
		var new_handle: Vector3 = Vector3(horizontal_handle.x, vertical_handle, horizontal_handle.y)
		var dir := new_handle.normalized()

		if _move_drag_node_side:
			_move_drag_segment.curve.set_point_out(0, new_handle)
		else:
			_move_drag_segment.curve.set_point_in(last, new_handle)
		_move_drag_segment.rebuild_mesh()

		if _move_alt_enabled and dir.length_squared() > 0.0001:
			_apply_alt_locked_handles(dir, new_handle)

		_update_move_gizmos()

	elif _move_drag_target == "segment":
		var seg: RoadSegment = _move_drag_segment
		var p0: Vector3 = seg.get_endpoint_position(true)
		var p3: Vector3 = seg.get_endpoint_position(false)
		var chord: Vector3 = p3 - p0
		var chord_len: float = chord.length()
		if chord_len < 0.1: return
		# Bow displacement is horizontal, so use the same XZ direction that was
		# used to record the initial mouse offset (including on sloped segments).
		var horizontal_chord: Vector3 = chord
		horizontal_chord.y = 0.0
		if horizontal_chord.length_squared() < 0.0001: return
		var chord_dir: Vector3 = horizontal_chord.normalized()
		var perp: Vector3 = Vector3(-chord_dir.z, 0.0, chord_dir.x)
		var to_mouse: Vector3 = hit - p0
		var offset: float = to_mouse.dot(perp)
		var start_handles: Dictionary = _move_drag_start_handles[seg]
		var delta_offset: float = offset - _move_drag_start_segment_offset
		# Moving both cubic control points by D moves the Bezier midpoint by
		# 0.75 * D. The inverse factor makes the road follow the cursor smoothly.
		var handle_offset: Vector3 = perp * delta_offset * (4.0 / 3.0)
		var last: int = seg.curve.point_count - 1
		var new_out: Vector3 = start_handles["out"] + handle_offset
		var new_in: Vector3 = start_handles["in"] + handle_offset
		# Allow a controlled amount of handle growth as the road is bowed.
		# The cap scales with this segment's length rather than keeping a fixed
		# one-third-chord magnitude.
		var max_handle: float = maxf(chord_len * 0.75, maxf(start_handles["out"].length(), start_handles["in"].length()))
		if new_out.length() > max_handle:
			new_out = new_out.normalized() * max_handle
		if new_in.length() > max_handle:
			new_in = new_in.normalized() * max_handle
		seg.curve.set_point_out(0, new_out)
		seg.curve.set_point_in(last, new_in)
		seg.rebuild_mesh()
		_rebuild_neighbours(seg.start_node, seg)
		_rebuild_neighbours(seg.end_node, seg)
		_update_move_gizmos()

func _move_click_released() -> void:
	if not _move_is_dragging: return
	_move_is_dragging = false
	
	var moved_segments: Array = []
	for s in _move_backup_curves.keys():
		moved_segments.append(s)
		
	if _is_move_valid(moved_segments):
		# Accept changes
		RoadGraph.graph_changed.emit()
		cost_changed.emit(total_cost())
	else:
		# Revert
		for n in _move_backup_nodes.keys():
			n.position = _move_backup_nodes[n]
		for s in _move_backup_curves.keys():
			s.setup(s.road_type, _move_backup_curves[s])
			
		RoadGraph.graph_changed.emit()
		cost_changed.emit(total_cost())
		
	_move_backup_curves.clear()
	_move_backup_nodes.clear()
	_move_drag_start_handles.clear()
	_move_drag_handle_cursor_offset = Vector3.ZERO
	_move_drag_handle_start_vector = Vector3.ZERO
	_move_alt_enabled = false
	_move_alt_node = null
	_move_alt_start_handles.clear()
	_move_alt_start_active_handle = Vector3.ZERO
	_update_move_gizmos()

func _is_move_valid(moved_segments: Array) -> bool:
	for moved_value in moved_segments:
		var moved_segment: RoadSegment = moved_value
		if moved_segment == null or moved_segment.curve == null:
			continue
		for existing_segment in RoadGraph.segments:
			if existing_segment == null or existing_segment.curve == null:
				continue
			if moved_segment == existing_segment or moved_segments.has(existing_segment):
				continue
			if RoadOps.segments_overlap_forbidden(moved_segment, existing_segment):
				return false
	return true

func _get_segment_pair_closest_points_2d(a0: Vector3, a1: Vector3, b0: Vector3, b1: Vector3) -> Dictionary:
	var a0_xz := Vector2(a0.x, a0.z)
	var a1_xz := Vector2(a1.x, a1.z)
	var b0_xz := Vector2(b0.x, b0.z)
	var b1_xz := Vector2(b1.x, b1.z)

	var intersection: Variant = RoadOps._seg_intersect_2d(a0_xz, a1_xz, b0_xz, b1_xz)
	var best_t_a: float = 0.0
	var best_t_b: float = 0.0

	if intersection != null:
		var intersection_point: Vector2 = intersection
		best_t_a = _point_segment_parameter_2d(intersection_point, a0_xz, a1_xz)
		best_t_b = _point_segment_parameter_2d(intersection_point, b0_xz, b1_xz)
	else:
		# For non-intersecting 2D segments, the closest pair is an endpoint
		# projected onto the opposite segment.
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

	var closest_a_y: float = lerpf(a0.y, a1.y, best_t_a)
	var closest_b_y: float = lerpf(b0.y, b1.y, best_t_b)
	var closest_a_xz: Vector2 = a0_xz.lerp(a1_xz, best_t_a)
	var closest_b_xz: Vector2 = b0_xz.lerp(b1_xz, best_t_b)
	return {
		"distance": closest_a_xz.distance_to(closest_b_xz),
		"height_difference": absf(closest_a_y - closest_b_y),
		"height_a": closest_a_y,
		"height_b": closest_b_y,
		"point_a": closest_a_xz,
		"point_b": closest_b_xz,
	}


func _is_move_overlap_inside_local_junction(s1: RoadSegment, s2: RoadSegment, closest: Dictionary, zone_radius: float) -> bool:
	var endpoints_a: Array = [s1.start_node, s1.end_node]
	var endpoints_b: Array = [s2.start_node, s2.end_node]
	var point_a: Vector2 = closest["point_a"]
	var point_b: Vector2 = closest["point_b"]
	for node_a in endpoints_a:
		if node_a == null:
			continue
		for node_b in endpoints_b:
			if node_b == null:
				continue
			if node_a.position.distance_to(node_b.position) > zone_radius:
				continue
			if absf(node_a.position.y - node_b.position.y) > 1.5:
				continue
			var center_y: float = (node_a.position.y + node_b.position.y) * 0.5
			if absf(float(closest["height_a"]) - center_y) > 1.5 or absf(float(closest["height_b"]) - center_y) > 1.5:
				continue
			var center_xz := Vector2(
				(node_a.position.x + node_b.position.x) * 0.5,
				(node_a.position.z + node_b.position.z) * 0.5
			)
			# Both centerlines must overlap close to this pair of endpoints.
			# This does not exempt intersections farther down either road.
			if point_a.distance_to(center_xz) <= zone_radius and point_b.distance_to(center_xz) <= zone_radius:
				return true
	return false


func _point_segment_parameter_2d(point: Vector2, start: Vector2, end: Vector2) -> float:
	var segment: Vector2 = end - start
	var length_squared: float = segment.length_squared()
	if length_squared < 0.000001:
		return 0.0
	return clampf((point - start).dot(segment) / length_squared, 0.0, 1.0)

func _capture_alt_locked_handles() -> void:
	if _move_drag_target != "handle" or _move_drag_segment == null:
		return
	_move_alt_enabled = true
	_move_alt_node = _move_drag_segment.start_node if _move_drag_node_side else _move_drag_segment.end_node
	_move_alt_start_handles.clear()
	_move_alt_start_active_handle = Vector3.ZERO
	if _move_alt_node == null:
		return

	for entry in _move_alt_node.segment_ends:
		var connected_seg: RoadSegment = entry["segment"]
		var connected_is_start: bool = bool(entry["is_start"])
		if connected_seg == null or connected_seg.curve == null or connected_seg.curve.point_count < 2:
			continue
		# Keep the curve backup from the beginning of the drag for rollback, even
		# if Alt is toggled on after the active handle has already moved.
		if not _move_backup_curves.has(connected_seg):
			_move_backup_curves[connected_seg] = connected_seg.curve.duplicate()
		var original_handle: Vector3 = _get_endpoint_handle_vector(connected_seg, connected_is_start, true)
		var is_active: bool = connected_seg == _move_drag_segment and connected_is_start == _move_drag_node_side
		_move_alt_start_handles.append({
			"segment": connected_seg,
			"is_start": connected_is_start,
			"handle": original_handle,
			"is_active": is_active
		})
		if is_active:
			_move_alt_start_active_handle = original_handle


func _get_endpoint_handle_vector(seg: RoadSegment, is_start: bool, use_fallback: bool = false) -> Vector3:
	if seg == null or seg.curve == null or seg.curve.point_count < 2:
		return Vector3.ZERO
	var last: int = seg.curve.point_count - 1
	var handle: Vector3 = seg.curve.get_point_out(0) if is_start else seg.curve.get_point_in(last)
	if use_fallback and handle.length_squared() < 0.01:
		var endpoint: Vector3 = seg.get_endpoint_position(is_start)
		var other_endpoint: Vector3 = seg.get_endpoint_position(not is_start)
		var fallback_length: float = endpoint.distance_to(other_endpoint) / 3.0
		handle = seg.get_endpoint_outward_tangent(is_start) * fallback_length
	return handle

func _set_endpoint_handle_vector(seg: RoadSegment, is_start: bool, handle: Vector3) -> void:
	if seg == null or seg.curve == null or seg.curve.point_count < 2:
		return
	var last: int = seg.curve.point_count - 1
	if is_start:
		seg.curve.set_point_out(0, handle)
	else:
		seg.curve.set_point_in(last, handle)

func _handle_with_direction(reference_handle: Vector3, desired_direction: Vector3) -> Vector3:
	var handle_length: float = reference_handle.length()
	var direction_xz := Vector3(desired_direction.x, 0.0, desired_direction.z)
	if handle_length < 0.0001 or direction_xz.length_squared() < 0.0001:
		return reference_handle
	direction_xz = direction_xz.normalized()
	var original_xz_length: float = Vector2(reference_handle.x, reference_handle.z).length()
	if original_xz_length < 0.0001:
		return direction_xz * handle_length
	# Preserve both the horizontal magnitude and vertical grade contribution.
	return Vector3(direction_xz.x * original_xz_length, reference_handle.y, direction_xz.z * original_xz_length)

func _rotate_handle_around_y(handle: Vector3, angle: float) -> Vector3:
	var c: float = cos(angle)
	var si: float = sin(angle)
	return Vector3(handle.x * c - handle.z * si, handle.y, handle.x * si + handle.z * c)

func _apply_alt_locked_handles(active_direction: Vector3, active_handle: Vector3) -> void:
	if _move_alt_node == null or _move_alt_start_handles.size() < 2:
		return
	var active_xz := Vector3(active_direction.x, 0.0, active_direction.z)
	if active_xz.length_squared() < 0.0001:
		return
	active_xz = active_xz.normalized()

	# A two-port waypoint retains its useful straight-through behaviour: Alt
	# forces the opposite handle to exactly 180 degrees from the dragged one.
	if _move_alt_start_handles.size() == 2:
		for info in _move_alt_start_handles:
			if bool(info["is_active"]):
				continue
			var other_seg: RoadSegment = info["segment"]
			var other_is_start: bool = bool(info["is_start"])
			var mirrored: Vector3 = _handle_with_direction(info["handle"], -active_xz)
			_set_endpoint_handle_vector(other_seg, other_is_start, mirrored)
			other_seg.rebuild_mesh()
		return

	# At a real junction, rotate the entire set by the same yaw delta. This
	# preserves each branch's angle relative to the others instead of collapsing
	# every branch onto a single mirrored direction.
	var start_xz := Vector3(_move_alt_start_active_handle.x, 0.0, _move_alt_start_active_handle.z)
	var current_xz := Vector3(active_handle.x, 0.0, active_handle.z)
	if start_xz.length_squared() < 0.0001 or current_xz.length_squared() < 0.0001:
		return
	var start_angle: float = atan2(start_xz.z, start_xz.x)
	var current_angle: float = atan2(current_xz.z, current_xz.x)
	var yaw_delta: float = wrapf(current_angle - start_angle, -PI, PI)
	for info in _move_alt_start_handles:
		if bool(info["is_active"]):
			continue
		var connected_seg: RoadSegment = info["segment"]
		var connected_is_start: bool = bool(info["is_start"])
		var rotated_handle: Vector3 = _rotate_handle_around_y(info["handle"], yaw_delta)
		_set_endpoint_handle_vector(connected_seg, connected_is_start, rotated_handle)
		connected_seg.rebuild_mesh()

func _move_port_handle_position(seg: RoadSegment, is_start: bool) -> Vector3:
	if seg == null:
		return Vector3.ZERO
	var endpoint_pos: Vector3 = seg.get_endpoint_position(is_start)
	var tangent: Vector3 = seg.get_endpoint_outward_tangent(is_start)
	tangent.y = 0.0
	if tangent.length_squared() < 0.0001:
		var other_endpoint: Vector3 = seg.get_endpoint_position(not is_start)
		tangent = other_endpoint - endpoint_pos
		tangent.y = 0.0
	if tangent.length_squared() < 0.0001:
		return endpoint_pos
	var desired_offset: float = MOVE_PORT_HANDLE_MIN_OFFSET
	if seg.road_type != null:
		desired_offset = clampf(seg.road_type.total_width() * MOVE_PORT_HANDLE_WIDTH_FACTOR, MOVE_PORT_HANDLE_MIN_OFFSET, MOVE_PORT_HANDLE_MAX_OFFSET)
	if seg.curve != null:
		desired_offset = minf(desired_offset, maxf(2.5, seg.curve.get_baked_length() * 0.2))
	return endpoint_pos + tangent.normalized() * desired_offset


func _update_move_gizmos() -> void:
	_clear_move_gizmos()

	if _move_selected_node != null:
		_add_gizmo(_move_selected_node.position, Color.GREEN, 1.0)
		for entry in _move_selected_node.segment_ends:
			var seg: RoadSegment = entry["segment"]
			var is_start: bool = bool(entry["is_start"])
			if seg == null or seg.curve == null or seg.curve.point_count < 2:
				continue

			var endpoint_pos: Vector3 = seg.get_endpoint_position(is_start)
			var port_handle_pos: Vector3 = _move_port_handle_position(seg, is_start)
			_add_gizmo(port_handle_pos, Color.ORANGE, 0.75)
			_add_line_gizmo(endpoint_pos, port_handle_pos, Color.ORANGE)

			var last: int = seg.curve.point_count - 1
			var handle_vec: Vector3 = seg.curve.get_point_out(0) if is_start else seg.curve.get_point_in(last)
			if handle_vec.length_squared() < 0.01:
				var tangent: Vector3 = seg.get_endpoint_outward_tangent(is_start)
				handle_vec = tangent * (endpoint_pos.distance_to(seg.get_endpoint_position(not is_start)) / 3.0)
			var handle_pos: Vector3 = endpoint_pos + handle_vec
			_add_gizmo(handle_pos, Color.CYAN, 0.7)
			_add_line_gizmo(endpoint_pos, handle_pos, Color.CYAN)

	elif _move_selected_segment != null:
		var seg: RoadSegment = _move_selected_segment
		if seg.curve == null or seg.curve.point_count < 2:
			return
		var last: int = seg.curve.point_count - 1
		var p0: Vector3 = seg.get_endpoint_position(true)
		var p3: Vector3 = seg.get_endpoint_position(false)
		_add_gizmo(p0, Color.GREEN, 1.0)
		_add_gizmo(p3, Color.GREEN, 1.0)

		var h_out: Vector3 = seg.curve.get_point_out(0)
		var h_in: Vector3 = seg.curve.get_point_in(last)
		if h_out.length_squared() < 0.01:
			h_out = seg.get_endpoint_outward_tangent(true) * (p0.distance_to(p3) / 3.0)
		if h_in.length_squared() < 0.01:
			h_in = seg.get_endpoint_outward_tangent(false) * (p0.distance_to(p3) / 3.0)
		var h_pos_out: Vector3 = p0 + h_out
		var h_pos_in: Vector3 = p3 + h_in
		_add_gizmo(h_pos_out, Color.CYAN, 0.7)
		_add_gizmo(h_pos_in, Color.CYAN, 0.7)
		_add_line_gizmo(p0, h_pos_out, Color.CYAN)
		_add_line_gizmo(p3, h_pos_in, Color.CYAN)

func _add_gizmo(pos: Vector3, color: Color, radius: float) -> void:
	var mesh = MeshInstance3D.new()
	var sphere = SphereMesh.new()
	sphere.radius = radius
	sphere.height = radius * 2.0
	mesh.mesh = sphere
	var mat = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.no_depth_test = true
	mesh.material_override = mat
	mesh.position = pos + Vector3(0, 0.1, 0)
	add_child(mesh)
	_move_gizmos.append(mesh)

func _clear_move_gizmos() -> void:
	for g in _move_gizmos:
		g.queue_free()
	_move_gizmos.clear()

func _add_line_gizmo(from: Vector3, to: Vector3, color: Color) -> void:
	var dir = to - from
	var dist = dir.length()
	if dist < 0.1: return
	
	var mesh_inst = MeshInstance3D.new()
	var cyl = CylinderMesh.new()
	cyl.top_radius = 0.1
	cyl.bottom_radius = 0.1
	cyl.height = 1.0
	mesh_inst.mesh = cyl
	
	var mat = StandardMaterial3D.new()
	mat.albedo_color = color
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.no_depth_test = true
	mesh_inst.material_override = mat
	
	mesh_inst.position = (from + to) * 0.5 + Vector3(0, 0.1, 0)
	mesh_inst.scale = Vector3(1, dist, 1)
	mesh_inst.transform.basis = Basis.looking_at(dir.normalized(), Vector3.UP)
	mesh_inst.rotate_object_local(Vector3.RIGHT, PI / 2.0)
	
	add_child(mesh_inst)
	_move_gizmos.append(mesh_inst)

func _update_elevation_display() -> void:
	GameState.elevation_changed.emit(_current_elevation)
