# Step 7C — Junction boundary cross-sections

## Purpose and scope

`JunctionBoundaryCrossSectionBuilder` converts an accepted Step 7B boundary station into a read-only geometric cross-section for one physical road approach. It calculates the centreline position and local frame, road outer edges, lane centres, lane edges, grade, and source metadata.

This is still a calculation stage. It does not create a junction patch or mesh, alter a `RoadSegment` or `RoadNode`, absorb waypoints, create lane connectors, or modify the live road graph. Every result has `is_read_only = true` and `ready_for_patch = false`.

## API

```gdscript
JunctionBoundaryCrossSectionBuilder.build(
    placement_result,
    enumeration_result,
    local_constraint_result,
    adjacent_clearance_results,
    options
)
```

Inputs:

- `placement_result`: Step 7B-A `JunctionBoundarySetbackPlacer.place(...)` result.
- `enumeration_result`: matching Step 6A `JunctionLanePairEnumerator.enumerate(...)` result for the same node.
- `local_constraint_result`: Step 7B-B1 validator result, with every placed approach accepted.
- `adjacent_clearance_results`: the complete set of Step 7B-B2 pair results for every neighbouring-junction scan involving this node.
- `options.adjacent_pair_scan_complete`: required Boolean `true`. An empty adjacent-results array is valid only when the caller has actually completed the scan and found no adjacent pair to check.

The builder requires matching node IDs and one-to-one approach IDs across enumeration, placement, and B1 results. It rejects invalid, non-read-only, incomplete, duplicated, stale, or un-attributable B2 input. An applicable B2 `rejected` or `not_evaluated` pair blocks the corresponding approach. A B1 rejection blocks its approach. A `no_reference` placement remains `not_evaluated`; an explicitly `rejected` placement remains `rejected` and retains its reason.

## Boundary station sampling

The station convention comes from Step 7B-A and is measured outward from the physical junction port along the virtual approach path.

- For `boundary_station_m >= 0`, sample the original `VirtualRoadPath` at true 3D arc length using `sample_at_distance()`.
- For a negative station, evaluate the finite inward tangent extension:

  ```text
  boundary_position = physical_port + outward_tangent * boundary_station_m
  ```

  Since the point is on a tangent extension rather than on the source `Curve3D`, it has no native curve station and no virtual-path entry. The result records `boundary_path_entry_index = -1` and a `NAN` `boundary_segment_station_m`; it does not fabricate a curve station.

The source sample's position and tangent must agree with the values recorded by Step 7B-A. The sampled segment object/UID, path-entry index, Bezier span and parameter, native segment station, and sample-source kind are checked against the placement metadata.

## Freshness and provenance validation

A `VirtualRoadPath` is a geometry snapshot. Before using it, the builder:

1. Checks every path entry has a live `RoadSegment`, usable curve and road profile, finite length and cumulative stations, and a contiguous endpoint-node chain.
2. Rebuilds a fresh `VirtualRoadPath` from the same first segment and traversal direction, using the same entry count as the cap.
3. Compares fresh and stored entry count, source segment references, traversal directions, lengths, cumulative intervals, stop node, and stop reason. Changed chain topology, profile compatibility, or continuation state is rejected.
4. Compares the current mathematical curve length of each entry with its stored length and verifies the total path length.
5. Verifies that the physical approach segment, endpoint, physical port, and outward tangent still match the enumeration snapshot.

For each lane descriptor, the builder validates every `path_segments` record in path order, not only the segment containing the boundary. Each record must match the live source segment and curve, segment UID, traversal direction, source lane index/direction, path lane direction, native lateral offset and sign, path-oriented lateral offset, cumulative path stations, segment length, and Bezier span count. The `path_segments` array must have exactly one record per virtual-path entry. The boundary segment's record is then selected from that checked set.

The source lane index is derived from the path lane index and the direction in which that source segment is traversed:

```text
source_index = path_lane_index                  when traversed native start -> end
source_index = lane_count - 1 - path_lane_index when traversed native end -> start
```

The native offset comes from `RoadType.lane_right_offset(source_index)`. The path-oriented lateral offset is the native offset multiplied by `+1` for native traversal or `-1` for reversed traversal. The lane direction and movement role must remain consistent along the virtual path.

## Cross-section frame and coordinates

Let `T` be the normalized 3D path tangent and let:

```text
T_h = normalize(Vector3(T.x, 0, T.z))
R   = T_h cross UP
U   = R cross T
```

`R` is the horizontal path-right direction, `-R` is path-left, and `U` is the cross-section up axis perpendicular to the 3D tangent. The right-handed `Basis` uses `(R, U, -T)` as its axes.

For road width `W`, the outer edges are:

```text
left_road_edge  = centerline - R * (W / 2)
right_road_edge = centerline + R * (W / 2)
```

For each lane, the builder uses its validated path-oriented lane-centre offset `o` and half lane width `w/2`:

```text
lane_center = centerline + R * o
lane_left   = centerline + R * (o - w/2)
lane_right  = centerline + R * (o + w/2)
```

This follows the project's `RoadType` convention: `lane_right_offset()` is positive to the right of the native forward direction. Reversed traversal changes the path-oriented sign. Lane edge positions retain the centreline Y coordinate; lateral offsets remain horizontal. There is no banking, roll, shoulder, curb, or pavement mesh in this model.

The builder sorts lane intervals laterally and verifies that they tile the complete road width with no gaps, overlaps, or out-of-road edges. Shared boundaries are emitted once and retain the IDs of both adjacent lanes.

## Grade and orientation

For tangent components `T.x`, `T.y`, `T.z`, grade is calculated as:

```text
horizontal_run = sqrt(T.x*T.x + T.z*T.z)
grade_rise_per_run = T.y / horizontal_run
grade_percent = 100 * grade_rise_per_run
grade_angle_deg = atan(grade_rise_per_run) converted to degrees
```

The builder rejects a tangent with no horizontal component because rise/run grade would be undefined. Grade sign follows the direction of the virtual approach path.

## Result shape

The top-level result includes:

- `valid`, `status`, `node_id`
- `approach_results` and built/rejected/not-evaluated counts
- `adjacent_pair_scan_complete`
- `cross_section_model = "horizontal_lateral_offsets_no_banking"`
- `is_read_only = true`, `ready_for_patch = false`

A built approach includes:

- Boundary station/position, local tangent, horizontal tangent, right/up vectors and orientation `Basis`.
- Signed grade as rise/run, percent, and angle.
- Source `RoadType`, `RoadSegment`, UID, path-entry index, Bezier span/parameter, native segment station, and sampling source.
- Road width, lane width/count, road outer-edge offsets and positions.
- Per-lane centre/left/right positions, source/path lane indices and directions, native/path offsets, and approach/lane IDs.
- A sorted `lateral_edges` array with a unique position/offset and adjacent lane IDs.
- `local_constraint_status = "accepted"` and adjacent-clearance status/count.

Unplaced and rejected approaches remain explicit records and are not silently omitted.

## Tests and verification

Focused test:

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_cross_section_builder_test.gd
```

Direct dependencies:

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_setback_constraint_validator_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_setback_placer_test.gd
godot --headless --path . --script res://scripts/tests/junction_adjacent_boundary_clearance_validator_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_candidate_selector_test.gd
godot --headless --path . --script res://scripts/tests/junction_lane_pair_enumerator_test.gd
godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd
godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
```

The current test suite has 32 test routines covering straight, curved, sloped and reversed paths; multiple lane layouts; waypoint and exact-waypoint boundaries; negative tangent extensions; B1/B2 gates; malformed inputs; stale placement/path/profile/lane snapshots; and input immutability.

No in-editor verification is required for Step 7C because it is still read-only calculation code. Step 7D will introduce visual diagnostics and will require a Godot editor check. Runtime verification must be performed on the project's Godot 4.7.2 environment; patch application or static review is not a substitute for running the tests.

## Explicit limitations

- No junction perimeter or patch candidate is constructed.
- No lane connectors or turn geometry are calculated.
- No live road, node, waypoint, or lane graph is mutated.
- No debug overlay or mesh is drawn.
- No banking, shoulder, curb, or cross-slope model is applied.
- `ready_for_patch` remains false; the output is not authorization to modify the road graph.
