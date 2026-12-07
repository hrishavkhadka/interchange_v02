class_name Lane
extends RefCounted

var segment: RoadSegment
var lane_index: int
var direction: String
var curve: Curve3D
var length: float
var bounds_xz: Rect2 = Rect2()
var from_node: RoadNode
var to_node: RoadNode
var speed_limit: float
var next_lanes: Array[Lane] = []
var prev_lanes: Array[Lane] = []
var adjacent_lanes: Array[Lane] = []

# Arcs from this lane, keyed by destination lane.
var next_arcs: Dictionary = {}
# Arcs into this lane, keyed by source lane.
var prev_arcs: Dictionary = {}
