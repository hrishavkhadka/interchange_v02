extends Node

signal node_added(node: RoadNode)
signal graph_changed()

const SNAP_RADIUS := 5.0

var nodes: Array[RoadNode] = []
var segments: Array[RoadSegment] = []
var _next_id := 1
var _next_seg_uid := 1
var _batch_depth: int = 0

func begin_batch() -> void:
	_batch_depth += 1

func end_batch() -> void:
	if _batch_depth <= 0:
		return
	_batch_depth -= 1
	if _batch_depth == 0:
		graph_changed.emit()

func find_nearest(pos: Vector3, radius: float = SNAP_RADIUS) -> RoadNode:
	var best: RoadNode = null
	var best_dist := radius
	for n in nodes:
		var d := n.position.distance_to(pos)
		if d < best_dist:
			best_dist = d
			best = n
	return best

func get_or_create(pos: Vector3, is_waypoint: bool = false, force_new: bool = false) -> RoadNode:
	if not force_new:
		var existing := find_nearest(pos)
		if existing != null:
			return existing
	var node := RoadNode.new(pos, _next_id)
	node.is_waypoint = is_waypoint
	_next_id += 1
	nodes.append(node)
	node_added.emit(node)
	if _batch_depth == 0:
		graph_changed.emit()
	return node

func get_or_create_waypoint(pos: Vector3) -> RoadNode:
	return get_or_create(pos, true)

func register_segment(seg: RoadSegment) -> void:
	if seg.uid == 0:
		seg.uid = _next_seg_uid
		_next_seg_uid += 1
	if not segments.has(seg):
		segments.append(seg)
		if _batch_depth == 0:
			graph_changed.emit()

func unregister_segment(seg: RoadSegment) -> void:
	segments.erase(seg)
	if _batch_depth == 0:
		graph_changed.emit()

func clear() -> void:
	nodes.clear()
	segments.clear()
	_next_id = 1
	_next_seg_uid = 1
	_batch_depth = 0
	graph_changed.emit()

func segment_by_uid(uid: int) -> RoadSegment:
	for s in segments:
		if s.uid == uid:
			return s
	return null

func node_by_id(nid: int) -> RoadNode:
	for n in nodes:
		if n.id == nid:
			return n
	return null


# Diagnostic for the endpoint-abstraction migration. A zero-offset baseline
# should return an empty array. Each issue describes one segment endpoint
# whose Curve3D point does not coincide with its logical RoadNode position.
func get_endpoint_alignment_issues(tolerance: float = 0.01) -> Array[Dictionary]:
	var issues: Array[Dictionary] = []
	var safe_tolerance: float = maxf(0.0, tolerance)

	for seg in segments:
		if seg == null or seg.curve == null or seg.curve.point_count == 0:
			continue

		var endpoints: Array[Dictionary] = [
			{ "name": "start", "is_start": true, "node": seg.start_node },
			{ "name": "end", "is_start": false, "node": seg.end_node },
		]
		for endpoint in endpoints:
			var endpoint_node: RoadNode = endpoint["node"]
			if endpoint_node == null:
				continue
			var is_start: bool = bool(endpoint["is_start"])
			var offset: Vector3 = seg.get_endpoint_offset(is_start)
			var error: float = offset.length()
			if error > safe_tolerance:
				issues.append({
					"segment_uid": seg.uid,
					"endpoint": endpoint["name"],
					"node_id": endpoint_node.id,
					"offset": offset,
					"distance": error,
				})
	return issues
