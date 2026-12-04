class_name RoadMesh
extends RefCounted

const SAMPLES_PER_METER := 0.5
const MIN_SAMPLES := 8
const SURFACE_LIFT := 0.02
const VISUAL_INSET := 1.5
const DELTA := 0.05

static func build_slab(curve: Curve3D, rt: RoadType, start_inset: float = 0.0, end_inset: float = 0.0) -> ArrayMesh:
	if curve == null or curve.point_count < 2 or rt == null:
		return null

	var length := curve.get_baked_length()
	var usable := length - start_inset - end_inset
	if usable < 0.5:
		return null

	var samples := maxi(MIN_SAMPLES, int(usable * SAMPLES_PER_METER))
	var half_width := rt.total_width() * 0.5

	# Store the exact same cross-section representation used by junction meshes.
	# This keeps road ends and junction approach boundaries aligned when a
	# physical curve endpoint is offset from its logical RoadNode center.
	var sections: Array[Dictionary] = []
	sections.resize(samples + 1)

	for i in range(samples + 1):
		var t := float(i) / float(samples)
		var offset := start_inset + t * usable
		sections[i] = sample_cross_section(curve, offset, half_width, SURFACE_LIFT)

	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)

	for i in range(samples):
		var section0: Dictionary = sections[i]
		var section1: Dictionary = sections[i + 1]
		var l0: Vector3 = section0["left"]
		var r0: Vector3 = section0["right"]
		var l1: Vector3 = section1["left"]
		var r1: Vector3 = section1["right"]
		var n0: Vector3 = section0["normal"]
		var n1: Vector3 = section1["normal"]

		var v0 := float(i) / float(samples)
		var v1 := float(i + 1) / float(samples)

		_vert(st, l0, n0, Vector2(0.0, v0))
		_vert(st, r0, n0, Vector2(1.0, v0))
		_vert(st, l1, n1, Vector2(0.0, v1))
		_vert(st, r0, n0, Vector2(1.0, v0))
		_vert(st, r1, n1, Vector2(1.0, v1))
		_vert(st, l1, n1, Vector2(0.0, v1))

	return st.commit()


# Returns the surface frame at a baked distance along a Curve3D. The right
# axis is horizontal (so road width does not twist on grades), while the
# tangent and normal retain the curve's 3D slope.
static func sample_surface_frame(curve: Curve3D, distance: float, vertical_offset: float = 0.0) -> Dictionary:
	if curve == null or curve.point_count < 2:
		return {
			"center": Vector3.ZERO,
			"tangent": Vector3.FORWARD,
			"right": Vector3.RIGHT,
			"normal": Vector3.UP,
		}

	var length: float = curve.get_baked_length()
	var safe_distance: float = clampf(distance, 0.0, length)
	var center: Vector3 = curve.sample_baked(safe_distance)
	center.y += vertical_offset

	var prev_offset: float = maxf(safe_distance - DELTA, 0.0)
	var next_offset: float = minf(safe_distance + DELTA, length)
	var prev_position: Vector3 = curve.sample_baked(prev_offset)
	var next_position: Vector3 = curve.sample_baked(next_offset)
	prev_position.y += vertical_offset
	next_position.y += vertical_offset
	var tangent: Vector3 = next_position - prev_position

	if tangent.length_squared() < 0.0001:
		tangent = next_position - center
	if tangent.length_squared() < 0.0001:
		tangent = center - prev_position
	if tangent.length_squared() < 0.0001:
		tangent = Vector3.FORWARD
	tangent = tangent.normalized()

	var flat_tangent := Vector3(tangent.x, 0.0, tangent.z).normalized()
	if flat_tangent.length_squared() < 0.001:
		flat_tangent = Vector3.FORWARD

	var right := Vector3.UP.cross(flat_tangent)
	if right.length_squared() < 0.001:
		right = Vector3.RIGHT
	right = right.normalized()

	var normal := right.cross(tangent).normalized()
	if normal.y < 0.0:
		normal = -normal

	return {
		"center": center,
		"tangent": tangent,
		"right": right,
		"normal": normal,
	}


# Returns left/right edge positions for a single road cross-section. This is
# shared by road slabs and junction patches to prevent endpoint seam drift.
static func sample_cross_section(
		curve: Curve3D,
		distance: float,
		half_width: float,
		vertical_offset: float = 0.0) -> Dictionary:
	var frame: Dictionary = sample_surface_frame(curve, distance, vertical_offset)
	var center: Vector3 = frame["center"]
	var right: Vector3 = frame["right"]
	return {
		"center": center,
		"left": center - right * half_width,
		"right": center + right * half_width,
		"tangent": frame["tangent"],
		"normal": frame["normal"],
	}


static func _vert(st: SurfaceTool, p: Vector3, n: Vector3, uv: Vector2) -> void:
	st.set_normal(n)
	st.set_uv(uv)
	st.add_vertex(p)
