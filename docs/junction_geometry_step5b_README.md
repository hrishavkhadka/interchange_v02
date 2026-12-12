# Junction Geometry Rebuild — Step 5B

## Scope

This step adds a bounded intersection solver for one mathematical offset Bezier span against a finite tangent path. It uses the Step 1 `OffsetCurveGeometry` evaluator directly; it does not use a sampled road/lane render curve as the authoritative path.

It is a calculation-only utility. It is not connected to `RoadBuilder`, `RoadGraph`, `LaneGraph`, snapping, placement validation, junction boundaries, or rendering.

## Files changed

- `scripts/core/bounded_geometry_intersections.gd`
- `scripts/tests/bounded_offset_curve_intersections_test.gd`
- `docs/junction_geometry_rebuild_plan.md`
- `docs/architecture.md`
- `CHANGELOG.md`
- `CONTEXT.md`
- `docs/junction_geometry_step5b_README.md`

## Public method

```gdscript
BoundedGeometryIntersections.intersect_bounded_offset_curve_with_line(
    curve: Curve3D,
    span_index: int,
    lateral_offset_m: float,
    tangent_path: Dictionary,
    search_center: Vector3,
    max_search_radius_m: float,
    curve_t_min: float = 0.0,
    curve_t_max: float = 1.0,
    options: Dictionary = {}) -> Dictionary
```

`tangent_path` uses the same contract as Step 5A:

- `origin: Vector3`
- `direction: Vector3` (must have non-zero XZ projection; Y-to-horizontal ratio supplies grade)
- `min_station_m: float`
- `max_station_m: float`
- optional `id`

The tangent station is a signed horizontal distance along the normalized XZ direction. The current method evaluates one source cubic span per call. To process a compatible multi-segment `VirtualRoadPath`, enumerate its source spans and aggregate/de-duplicate the returned candidates; that orchestration is intentionally not part of this substep.

## Root finding

The solver samples the bounded source parameter interval (96 samples by default; configurable from 8 to 1024). It evaluates the true mathematical offset at each sample.

- A sign change in signed distance to the tangent brackets an ordinary crossing and is refined by bisection.
- A sign change in the signed-distance derivative brackets a stationary point. If the stationary point is within `tangent_contact_tolerance_m`, it is returned once as a tangential contact even when Vector3/Curve3D coordinate quantization makes the represented curve dip a few nanometres to either side of the ideal double root. Adjacent sign-change brackets are suppressed for that contact. The same handling applies when the stationary point coincides with a coarse sample.
- A stationary point outside the tangent-contact tolerance is not coalesced: if its value has the opposite sign to both interval endpoints, the interval is split there and both genuine roots are independently refined. This retains detection of close but distinct intersections.
- Curve-domain endpoints and ordinary sampled roots still require the strict `sample_root_tolerance_m`; the looser residual tolerance is never used to invent an endpoint or ordinary crossing. The tangency-specific tolerance is separate and much smaller than the near-miss rejection test.
- Coincident intervals are reported separately; the solver does not emit an arbitrary list of sampled points as isolated intersections.

All accepted intersections are ordered by source `t`. Each candidate retains source position, tangent position, tangent station, horizontal residual, search-centre distance, and vertical-separation/elevation diagnostics. Candidate roots outside the finite tangent bounds or search radius are retained in `rejected_candidates` with a reason.

## Important options

- `sample_count` — default 96, clamped to 8–1024.
- `root_value_tolerance_m` — default 0.000000001 m for bisection convergence and exact tangent-contact acceptance.
- `sample_root_tolerance_m` — default 0.000000001 m; only effectively exact ordinary sampled roots are accepted directly, avoiding duplicate approximate roots near shallow crossings. It is clamped so it can never exceed `root_value_tolerance_m`.
- `tangent_contact_tolerance_m` — default 0.0000001 m; compensates for single-precision `Vector3`/`Curve3D` quantization at a stationary double root. It coalesces only microscopic tangent-contact dips/pairs; the 0.5 mm near-miss regression remains rejected.
- `residual_tolerance_m` — default 0.001 m. This only validates the final refined horizontal separation; it is not an intersection-detection threshold.
- `station_tolerance_m` — default 0.00001 m.
- `parameter_tolerance` — default 0.00000001.
- `duplicate_parameter_tolerance` — default 0.00001.
- `stationary_derivative_tolerance` — default 0.0000001.
- `vertical_tolerance_m` — default 5.0 m, matching Step 5A.
- `coincident_tolerance_m` and `coincident_derivative_tolerance` — default 0.00001.
- `curve_id` — optional diagnostic identity.

## Apply

This patch is incremental on the verified Step 5A baseline (including Step 2, Step 3, Step 4A–4B3, Step 4B3 regression/RefCounted cleanup, and Step 5A).

From the project root:

```powershell
git status --short
git switch -c junction-geometry-step5b-offset-curve-tangent

git apply --check "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5b_offset_curve_tangent.patch"
git apply "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5b_offset_curve_tangent.patch"
git diff --check
git diff --stat
```

If the branch name already exists, choose another name. Do not replace files manually.

## Tests

Run the new test (including sampled and between-sample near-miss regressions):

```powershell
godot --headless --path . --script res://scripts/tests/bounded_offset_curve_intersections_test.gd
```

Expected final line:

```text
[bounded_offset_curve_intersections] PASS: all tests passed
```

Then rerun Step 5A and the offset evaluator tests:

```powershell
godot --headless --path . --script res://scripts/tests/bounded_geometry_intersections_test.gd
godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
godot --headless --path . --script res://scripts/tests/curve_math_test.gd
```

Recommended full regression suite:

```powershell
godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd
godot --headless --path . --script res://scripts/tests/junction_interaction_detector_test.gd
godot --headless --path . --script res://scripts/tests/road_geometric_interaction_detector_test.gd
godot --headless --path . --script res://scripts/tests/road_footprint_overlap_test.gd
godot --headless --path . --script res://scripts/tests/junction_region_entry_test.gd
```

## In-editor checks

None required for this substep. No production geometry or building behavior has changed. Runtime parser and headless test verification are sufficient for this standalone solver.

## Verification status

Patch application and independent numerical spot-checks were performed while preparing this patch. Godot 4.7.2 runtime tests have not been run in the preparation environment; user-side tests remain the acceptance gate. Do not commit until the new test and regression suite pass.

## Next

Step 5C: bounded offset-curve/offset-curve intersections, retaining multiple roots on both source spans and de-duplicating by geometry and parameters.
