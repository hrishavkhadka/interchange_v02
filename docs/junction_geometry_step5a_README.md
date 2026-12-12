# Junction Geometry Rebuild — Step 5A

## Scope

This is the first bounded lane-path solver substep. It implements only finite tangent/line versus tangent/line calculations and a finite closest-pair fallback. It is not connected to RoadBuilder, RoadGraph, LaneGraph, snapping, placement validation, or junction rendering.

## Files added

- `scripts/core/bounded_geometry_intersections.gd`
- `scripts/tests/bounded_geometry_intersections_test.gd`

Documentation updated:

- `docs/junction_geometry_rebuild_plan.md`
- `docs/architecture.md`
- `CHANGELOG.md`
- `CONTEXT.md`

## Input contract

Each path is a Dictionary containing:

- `origin: Vector3`
- `direction: Vector3` — any finite direction with a non-zero XZ projection. Its Y-to-horizontal ratio describes grade.
- `min_station_m: float`
- `max_station_m: float`
- `id: optional diagnostic value`

Stations are signed horizontal metres along the normalized XZ projection. Positive and negative finite ranges are supported. Search is bounded by `search_center` and `max_search_radius_m`.

## Public methods

### `intersect_bounded_lines(line_a, line_b, search_center, max_search_radius_m, options = {})`

Returns a unique projected XZ intersection only if both path stations are within their finite bounds and the intersection lies inside the search radius. Both 3D path positions are returned independently, along with vertical separation and an elevation-compatibility diagnostic.

Parallel and collinear lines return `valid = true`, `has_intersection = false`, and an explicit `status`. They are not assigned a fabricated intersection point.

### `closest_bounded_line_pair(line_a, line_b, search_center, max_search_radius_m, options = {})`

Returns two separate points and their horizontal separation. For equally close pairs between parallel paths, the pair nearest the search centre is selected. Actual intersections found by this method remain marked with `is_actual_intersection = true`; a fallback pair is marked false even when collinear overlap makes its horizontal separation zero.

## Apply

This patch is incremental on top of the verified Step 4B3 state, including the regression-test correction and RefCounted cleanup.

From the project root:

```powershell
git status --short
git switch -c junction-geometry-step5a-bounded-tangents

git apply --check "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5a_bounded_tangent_intersections.patch"
git apply "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5a_bounded_tangent_intersections.patch"
git diff --check
git diff --stat
```

If that branch name already exists, use another name. Do not replace files manually.

## Tests

Run the new test:

```powershell
godot --headless --path . --script res://scripts/tests/bounded_geometry_intersections_test.gd
```

Expected final line:

```text
[bounded_geometry_intersections] PASS: all tests passed
```

Then rerun the relevant regression tests:

```powershell
godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
godot --headless --path . --script res://scripts/tests/curve_math_test.gd
godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd
godot --headless --path . --script res://scripts/tests/junction_interaction_detector_test.gd
godot --headless --path . --script res://scripts/tests/road_geometric_interaction_detector_test.gd
godot --headless --path . --script res://scripts/tests/road_footprint_overlap_test.gd
godot --headless --path . --script res://scripts/tests/junction_region_entry_test.gd
```

## Expected coverage

- Perpendicular tangent intersection and correct signed stations.
- Rejection outside finite path bounds.
- Rejection outside the junction search radius.
- Vertical separation retained independently from projected intersection.
- Parallel and near-parallel paths use closest-pair fallback rather than a remote intersection.
- Parallel closest-pair tie resolved near the search centre.
- Collinear overlap and disjoint finite collinear paths are distinguished.
- Reversed station direction and sloped path height are preserved.
- Degenerate horizontal directions, reversed bounds, and invalid search radii are rejected.
- Actual-intersection versus closest-pair identity is retained.

## In-editor checks

None required for this substep. It is a standalone mathematical utility and does not alter live geometry or the building tools. Editor/parser checks are still welcome after the headless tests.

## Verification status

Patch application and independent numerical spot checks were performed while preparing this patch. Godot 4.7.2 runtime tests have not been run in the preparation environment; user-side tests are the acceptance gate. Do not commit until the new test and regression suite pass.

## Next

Step 5B: bounded mathematical offset-curve versus finite tangent intersections. Keep it separate from this solver until it passes its own tests.
