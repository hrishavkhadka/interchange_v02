class_name LaneArcBuilder
extends RefCounted

static func build(
		node: RoadNode, all_lanes: Array, debug: bool = false,
		lanes_by_segment: Dictionary = {}) -> Array:
	# LaneGraph supplies a one-pass segment index. This avoids scanning every
	# lane once for every connected segment at every junction (O(nodes * lanes)).
	if lanes_by_segment.is_empty():
		lanes_by_segment = _index_lanes_by_segment(all_lanes)
	var ex: Dictionary = extract(node, all_lanes, lanes_by_segment)
	var entries: Array = ex["entries"]
	var exits: Array = ex["exits"]
	var entry_lane_map: Array = ex["entry_lane_map"]
	var exit_lane_map: Array = ex["exit_lane_map"]
	if entries.is_empty() or exits.is_empty():
		return []

	var p1: Dictionary = LaneArcAlgorithm.init_phase1(entries, exits, false)
	var p2: Dictionary = LaneArcAlgorithm.iterate_phase2(p1["entries"], p1["exits"], p1["matrix"], false)
	var arcs_data: Array = LaneArcAlgorithm.assign_phase3(p2["entries"], p2["exits"], p2["matrix"], debug)

	var algorithm_set: Dictionary = {}
	for a_v in arcs_data:
		var a: Dictionary = a_v
		var i: int = int(a["entry_i"])
		var j: int = int(a["exit_j"])
		var el: int = int(a["entry_lane"])
		var xl: int = int(a["exit_lane"])
		var ent_lanes: Array = entry_lane_map[i]
		var ex_lanes: Array = exit_lane_map[j]
		if el < 1 or el > ent_lanes.size():
			continue
		if xl < 1 or xl > ex_lanes.size():
			continue
		var from_lane: Lane = ent_lanes[el - 1]
		var to_lane: Lane = ex_lanes[xl - 1]
		algorithm_set[_pair_key(from_lane, to_lane)] = true

	var result: Array = []
	for arriving_v in entry_lane_map:
		var arr_lanes: Array = arriving_v
		for arriving in arr_lanes:
			for departing_v in exit_lane_map:
				var dep_lanes: Array = departing_v
				for departing in dep_lanes:
					if departing.segment == arriving.segment:
						continue
					result.append({
						"from_lane": arriving,
						"to_lane": departing,
						"default_enabled": algorithm_set.has(_pair_key(arriving, departing)),
					})

	if debug:
		print("")
		print("========== Junction node %d ==========" % node.id)
		LaneArcAlgorithm._print_matrix("Phase 2 final",
			p2["entries"], p2["exits"], p2["matrix"])
		var enabled_count: int = 0
		for r in result:
			if r["default_enabled"]:
				enabled_count += 1
		print("  Candidate arcs: %d, enabled: %d" % [result.size(), enabled_count])

	return result

static func _pair_key(a: Lane, b: Lane) -> String:
	return "%d_%d_%d_%d" % [
		a.segment.get_instance_id(), a.lane_index,
		b.segment.get_instance_id(), b.lane_index,
	]

static func _index_lanes_by_segment(all_lanes: Array) -> Dictionary:
	var indexed: Dictionary = {}
	for lane_value in all_lanes:
		if not is_instance_valid(lane_value):
			continue
		var lane: Lane = lane_value
		if lane.segment == null:
			continue
		var key: int = lane.segment.get_instance_id()
		if not indexed.has(key):
			indexed[key] = []
		indexed[key].append(lane)
	return indexed


static func extract(
		node: RoadNode, all_lanes: Array,
		lanes_by_segment: Dictionary = {}) -> Dictionary:
	var entries: Array = []
	var exits: Array = []
	var entry_lane_map: Array = []
	var exit_lane_map: Array = []

	var sorted_ends: Array = []
	for e in node.segment_ends:
		sorted_ends.append(e)
	sorted_ends.sort_custom(func(a, b):
		var sa: RoadSegment = a["segment"]
		var sb: RoadSegment = b["segment"]
		if sa == null or sb == null:
			return false
		return sa.uid < sb.uid)

	for entry_d in sorted_ends:
		var e: Dictionary = entry_d
		var seg: RoadSegment = e["segment"]
		if seg == null or seg.road_type == null:
			continue
		var is_start: bool = e["is_start"]
		var other: RoadNode
		if is_start:
			other = seg.end_node
		else:
			other = seg.start_node
		if other == null:
			continue

		var f_lanes: Array = []
		var b_lanes: Array = []
		var segment_lanes: Array = lanes_by_segment.get(seg.get_instance_id(), [])
		# Keep a compatibility fallback for direct callers that pass an empty or
		# incomplete index. The normal LaneGraph path always supplies this index.
		if segment_lanes.is_empty() and not all_lanes.is_empty():
			for lane_value in all_lanes:
				var lane: Lane = lane_value
				if lane.segment == seg:
					segment_lanes.append(lane)
		for lane_value in segment_lanes:
			var lane: Lane = lane_value
			if lane.direction == "F":
				f_lanes.append(lane)
			else:
				b_lanes.append(lane)
		f_lanes.sort_custom(func(a, b): return a.lane_index < b.lane_index)
		b_lanes.sort_custom(func(a, b): return a.lane_index < b.lane_index)

		# Entry/exit headings are measured at the actual physical port, not
		# between logical node centers. This matters when a road joins a junction
		# through an offset port.
		var dir_from_node: Vector3 = node.get_connection_outward_tangent(seg, is_start)
		dir_from_node.y = 0.0
		if dir_from_node.length_squared() < 0.0001:
			var port: Vector3 = seg.get_endpoint_position(is_start)
			var length: float = seg.curve.get_baked_length()
			var sample_distance: float = minf(0.25, length)
			var sample: Vector3 = seg.curve.sample_baked(sample_distance if is_start else maxf(0.0, length - sample_distance))
			dir_from_node = sample - port
			dir_from_node.y = 0.0
		if dir_from_node.length_squared() < 0.0001:
			continue
		dir_from_node = dir_from_node.normalized()
		var dir_to_node: Vector3 = -dir_from_node

		var f_is_entry: bool = not is_start
		var b_is_entry: bool = is_start

		if not f_lanes.is_empty():
			if f_is_entry:
				entries.append(_make_group(seg.uid, f_lanes.size(), dir_to_node))
				entry_lane_map.append(_ordinal_order(f_lanes, "F"))
			else:
				exits.append(_make_group(seg.uid, f_lanes.size(), dir_from_node))
				exit_lane_map.append(_ordinal_order(f_lanes, "F"))

		if not b_lanes.is_empty():
			if b_is_entry:
				entries.append(_make_group(seg.uid, b_lanes.size(), dir_to_node))
				entry_lane_map.append(_ordinal_order(b_lanes, "B"))
			else:
				exits.append(_make_group(seg.uid, b_lanes.size(), dir_from_node))
				exit_lane_map.append(_ordinal_order(b_lanes, "B"))

	for i in entries.size():
		entries[i]["id"] = i + 1
	for j in exits.size():
		exits[j]["id"] = j + 1

	return {
		"entries": entries,
		"exits": exits,
		"entry_lane_map": entry_lane_map,
		"exit_lane_map": exit_lane_map,
	}

static func _make_group(seg_uid: int, lanes: int, dir: Vector3) -> Dictionary:
	return {
		"id": 0,
		"lanes": lanes,
		"segment_id": seg_uid,
		"dir": dir,
	}

static func _ordinal_order(lanes: Array, direction: String) -> Array:
	if direction == "F":
		var out: Array = []
		for i in range(lanes.size() - 1, -1, -1):
			out.append(lanes[i])
		return out
	return lanes
