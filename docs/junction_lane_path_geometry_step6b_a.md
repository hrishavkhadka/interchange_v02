# Junction Lane-Path Geometry — Step 6B-A

## Scope

Step 6B-A converts a lane descriptor produced by `JunctionLanePairEnumerator` into source-preserving geometry primitives. It deliberately stops before invoking the Step 5 intersection/closest-pair solvers.

The new `JunctionLanePathGeometry` helper:

- emits one record for every actual cubic span in every source segment of the virtual approach;
- orders the records in virtual-path travel direction, including reversed source segments;
- retains source `Curve3D`, `RoadSegment`, source span index, lane/approach identity, native lane index, and cumulative path-station interval;
- retains both native and path-oriented lateral offsets;
- builds one finite inward tangent continuation at the lane's physical junction port using `OffsetCurveGeometry.evaluate()`;
- uses the original source curve's native signed offset when constructing solver-ready span records.

The native offset is essential because `BoundedGeometryIntersections` evaluates the original `Curve3D` in its stored native direction. The path-oriented offset remains metadata for left/right interpretation along a reversed virtual path; it must not be passed as the offset to the native curve evaluator.

## Public API

`JunctionLanePathGeometry.build_lane_path_geometry(lane_descriptor, tangent_extension_m)` builds one lane's span list and junction-port tangent.

`JunctionLanePathGeometry.build_lane_pair_geometry(lane_pair, tangent_extension_m)` validates the incoming/outgoing role and cross-approach ownership, then builds both lane geometries.

The tangent path starts at the mathematical offset position at the junction-side physical port, points inward (opposite the lane's outward virtual-path tangent), and has finite stations `[0, tangent_extension_m]`. The caller must choose this finite extension consistently with the maximum junction search/attachment extent.

## Non-goals

This increment does not invoke `BoundedGeometryIntersections`, merge candidate results, deduplicate adjacent-span roots, filter grade-separated candidates, choose boundary stations, modify roads, or connect to rendering/placement. Those responsibilities belong to the following solver-orchestration increment.

## Test

```powershell
godot --headless --path . --script res://scripts/tests/junction_lane_path_geometry_test.gd
```
