class_name RoadNode
extends RefCounted

const PASS_THROUGH_ANGLE_DEG: float = 150.0

var id: int
var position: Vector3
var is_waypoint: bool = false
var is_entry: bool = false
var is_exit: bool = false
var map_label: String = ""
var demand: Dictionary = {}
var segment_ends: Array = []
var forced_junction: bool = false
# True only when a generated waypoint was promoted automatically by road attachment.
# Manual junction forcing remains persistent when its incident road is removed.
var auto_promoted_to_junction: bool = false
var pillar_instance: MeshInstance3D = null

# Derived junction geometry is cached per logical node. The signatures are
# recomputed from physical ports/tangents, so Move It edits invalidate the cache
# without requiring a global cache manager or stale graph-wide revision counter.
var _junction_boundary_cache_signature: String = ""
var _junction_boundary_cache: Dictionary = {}
var _junction_footprint_cache_signature: String = ""
var _junction_footprint_cache: Array[Vector3] = []
var _junction_footprint_xz_cache: PackedVector2Array = PackedVector2Array()


func _init(p_position: Vector3, p_id: int) -> void:
	position = p_position
	id = p_id

func degree() -> int:
	return segment_ends.size()

func add_segment_end(seg: RoadSegment, is_start: bool) -> void:
	segment_ends.append({ "segment": seg, "is_start": is_start })


# Connection helpers keep callers from assuming every road endpoint is at
# this node's logical center. The segment curve is the source of truth for
# the physical connection position and direction.
func get_connection_position(seg: RoadSegment, is_start: bool) -> Vector3:
	if seg == null:
		return position
	return seg.get_endpoint_position(is_start)


func get_connection_outward_tangent(seg: RoadSegment, is_start: bool) -> Vector3:
	if seg == null:
		return Vector3.ZERO
	return seg.get_endpoint_outward_tangent(is_start)


func get_connection_offset(seg: RoadSegment, is_start: bool) -> Vector3:
	if seg == null:
		return Vector3.ZERO
	return seg.get_endpoint_offset(is_start)


func is_pass_through() -> bool:
	if forced_junction:
		return false
	if segment_ends.size() != 2:
		return false
	var dirs: Array[Vector3] = []
	for entry in segment_ends:
		var e: Dictionary = entry
		var seg: RoadSegment = e["segment"]
		if seg == null or seg.curve == null:
			return false

		var d: Vector3 = get_connection_outward_tangent(seg, bool(e["is_start"]))
		d.y = 0.0
		if d.length_squared() < 0.01:
			return false
		dirs.append(d.normalized())

	var ang: float = dirs[0].angle_to(dirs[1])
	return ang > deg_to_rad(PASS_THROUGH_ANGLE_DEG)

func total_demand() -> int:
	var s := 0
	for v in demand.values():
		s += int(v)
	return s
