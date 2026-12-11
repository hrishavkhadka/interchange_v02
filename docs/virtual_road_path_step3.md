# Junction Geometry Rebuild — Step 3

## Virtual continuous approach chains

**Scope:** A read-only geometry layer that views compatible consecutive `RoadSegment` objects as one continuous, stationable path. It does not alter graph topology, source curves, junctions, meshes, or lane graphs.

## API

File: `scripts/core/virtual_road_path.gd`

```gdscript
var path: VirtualRoadPath = VirtualRoadPath.build(first_segment, from_is_start)
var sample: Dictionary = path.sample_at_distance(distance)
```

`from_is_start = true` starts at the segment's physical start endpoint and travels toward its end. `false` starts at its physical end and travels toward its start. For junction geometry, pass the endpoint attached to the junction so the virtual path extends away from the junction along the road.

A valid path can contain only its initial segment. `stop_reason` describes why traversal ended. A built path is a geometry snapshot; rebuild it after any source curve, endpoint, road profile, or graph connection changes. `total_length` is accumulated from `CurveMath.get_arc_length()` and therefore uses true 3D arc length, not `Curve3D.get_baked_length()`.

Each sample reports:

- `position` and normalized `tangent` in the virtual path's travel direction; `source_parameter_derivative` preserves the original source Bezier parameter derivative (reoriented for reverse traversal);
- `chain_distance`, the requested station along the whole virtual path;
- `segment`, `segment_uid`, and `segment_from_is_start`;
- `segment_distance`, the native true-arc-length coordinate on the source Curve3D;
- `traversal_distance`, the station within the selected segment in virtual travel direction;
- `span_index` and `t`, for direct use with `OffsetCurveGeometry.evaluate()`;
- `native_lateral_offset_sign`, `+1` for native segment traversal and `-1` for reversed traversal.

At an internal waypoint station, evaluation selects the next segment (right-continuous). At the total path length, it selects the final endpoint. Endpoint tangents fall back to `RoadSegment.get_endpoint_outward_tangent()` when zero-length Bezier endpoint handles make the exact derivative zero.

## Chain eligibility

The chain continues across a waypoint only when all these conditions hold:

1. The node is marked `is_waypoint`.
2. It is not forced or automatically promoted to a junction.
3. It is not an entry or exit node.
4. It has no map label or demand role.
5. It has exactly two valid, correctly registered segment ends.
6. Its physical ports align with each other and with the logical waypoint centre within the existing `RoadNode` tolerances.
7. The neighbouring segment has compatible road profile values.
8. Lane layout is compared in virtual travel orientation. Reversing a source segment reverses lane order and swaps `F`/`B` before comparing profiles.

There is deliberately no road-direction angle threshold. A sharp bend at an ordinary degree-two waypoint is still part of the same virtual path. `RoadNode.is_pass_through()` is not used because it contains a straightness-angle rule intended for a different classification purpose.

The path stops at a non-waypoint, junction/branch, forced or auto-promoted junction, entry/exit, labelled/demand node, profile transition, invalid connection record, incompatible physical/elevation ports, or a detected cycle/segment cap.

## Tests

Run:

```powershell
godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd
godot --headless --path . --script res://scripts/tests/curve_math_test.gd
godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
```

The Step 3 test covers:

- Three-segment straight path and exact internal-waypoint stationing.
- Curved segments through a sharp ordinary waypoint, with samples matching the original curves on both sides.
- Reversed native segment direction and orientation-normalized lane profile matching.
- True 3D length, elevation and grade tangent preservation.
- Stops at profile changes, degree-three junctions, forced junctions, entries, labelled/demand nodes and physical port/elevation discontinuities.
- Read-only behavior of graph connections and segment endpoints.

## Verification gate

The Step 3 implementation is not considered complete until the user runs the headless tests and verifies in the editor that a long curved road split into several ordinary waypoints can be represented as one virtual path without changing any visible geometry or graph connections. No junction calculations should consume this class until that gate passes.
