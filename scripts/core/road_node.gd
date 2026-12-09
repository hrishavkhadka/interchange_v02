class_name RoadNode
extends RefCounted

const PASS_THROUGH_ANGLE_DEG: float = 150.0
const PHYSICAL_PORT_ALIGNMENT_TOLERANCE: float = 0.05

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


# A logical node may own physical ports that do not coincide with its centre.
# Such a node is an offset junction, not a pass-through waypoint, even when its
# roads are parallel or point in opposite directions.
func physical_ports_are_aligned(tolerance: float = PHYSICAL_PORT_ALIGNMENT_TOLERANCE) -> bool:
	if segment_ends.size() != 2:
		return false
	var first: Dictionary = segment_ends[0]
	var second: Dictionary = segment_ends[1]
	var first_value: Variant = first.get("segment")
	var second_value: Variant = second.get("segment")
	if not is_instance_valid(first_value) or not is_instance_valid(second_value):
		return false
	var first_segment: RoadSegment = first_value
	var second_segment: RoadSegment = second_value
	var first_port: Vector3 = first_segment.get_endpoint_position(bool(first.get("is_start", false)))
	var second_port: Vector3 = second_segment.get_endpoint_position(bool(second.get("is_start", false)))
	return first_port.distance_to(second_port) <= maxf(0.0, tolerance)


# A straight-through node is only an invisible pass-through when the shared
# physical port also coincides with the logical node. If two roads meet at a
# common offset port away from the logical node centre, that is an offset
# junction and needs its own patch/lane connectors.
func physical_ports_match_node_center(tolerance: float = 0.25) -> bool:
	if not physical_ports_are_aligned():
		return false
	var first: Dictionary = segment_ends[0]
	var segment_value: Variant = first.get("segment")
	if not is_instance_valid(segment_value):
		return false
	var segment: RoadSegment = segment_value
	var port: Vector3 = segment.get_endpoint_position(bool(first.get("is_start", false)))
	return port.distance_to(position) <= maxf(0.0, tolerance)


# Generated waypoints are only invisible curve-split points while their two
# physical road ends still meet at the logical waypoint position. A shared
# but laterally offset port is a real junction even if the node retains its
# original waypoint flag.
func is_pure_waypoint() -> bool:
	return is_waypoint and not forced_junction and physical_ports_match_node_center()


func is_pass_through() -> bool:
	if forced_junction or not physical_ports_match_node_center():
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
