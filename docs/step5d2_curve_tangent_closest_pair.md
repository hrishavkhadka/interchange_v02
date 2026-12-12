# Step 5D2 — Bounded offset-curve/tangent closest pairs

## Status and purpose

**Status:** Implemented and user-verified on Godot 4.7.2.

Find the closest horizontal pair between one mathematical lane-offset cubic span and one finite tangent path. This completes the curve/tangent member of Step 5D's bounded closest-pair calculations. It is a standalone read-only geometry query; it does not change road topology, junction membership, lane generation, snapping, placement, meshes, or rendering.

## API

`BoundedGeometryIntersections.closest_bounded_offset_curve_line_pair(...)`

```gdscript
static func closest_bounded_offset_curve_line_pair(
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

The curve is evaluated by `OffsetCurveGeometry.evaluate()`. The tangent dictionary follows Step 5A:

```gdscript
{
    "origin": Vector3,
    "direction": Vector3,
    "min_station_m": float,
    "max_station_m": float,
    "id": "optional_identifier"
}
```

The XZ projection of the normalized direction defines horizontal station in metres. Its Y-to-horizontal ratio determines the tangent's height change.

## Result semantics

- `status = closest_pair_at_intersection`: Step 5B found a bounded isolated intersection. `is_actual_intersection` is true, and the result preserves the intersection's two independently evaluated 3D positions. If several intersections qualify, the representative nearest the search centre is selected, with horizontal residual as the tie-break.
- `status = closest_pair`: no isolated intersection or coincident interval was selected; the result is a bounded separated closest pair. A straight, parallel continuum is labelled `relationship = parallel_or_near_parallel` and represented by one deterministic centre-nearest minimum.
- `status = closest_pair_on_coincident_interval`: Step 5B identified a finite projected overlap interval. A centre-nearest representative is returned with `is_coincident_interval = true` and `relationship = coincident_interval`. This is projected XZ coincidence, not necessarily 3D coincidence.
- No-pair results include `no_pair_within_search_radius` and other specific failure statuses when no in-bounds candidate survives.

A successful pair retains `t`, `tangent_station_m`, `curve_position`, `tangent_position`, `midpoint_3d`, horizontal and vertical separation, elevation compatibility, grade-separation status, and `local_minima`. The top-level result also includes the number of retained minima, seed samples/components, search bounds, sample counts, and the Step 5B query status.

The default `vertical_tolerance_m` is 5.0 m. A vertical separation **greater than or equal to** this tolerance is reported as grade-separated. Closest-pair minimization is performed in XZ; vertical separation is a separate diagnostic and does not change which horizontal pair is closest.

## Algorithm

1. Delegate validation and bounded intersection detection to `intersect_bounded_offset_curve_with_line(...)`. Reject invalid inputs through that existing path and preserve any actual bounded intersection.
2. Clip the finite tangent's station range to the horizontal search disk. A tangent path that does not enter the disk cannot produce a valid pair.
3. For a curve point `O(t)`, project `O(t)` onto the tangent's normalized XZ direction, then clamp the resulting station to the finite, search-disk-clipped station interval. Evaluate the full tangent `Vector3` at that station so its grade is preserved. Reject the candidate unless both 3D positions' XZ projections lie within the search disk.
4. When Step 5B reports an explicit coincident projected interval, select the station obtained by projecting the search centre onto the interval and invert the monotonic curve-station mapping to recover `t`.
5. When the offset span is strictly straight and parallel to the tangent and their finite longitudinal intervals overlap, resolve the flat continuum analytically in the same way. The station-to-parameter inversion supports either curve direction. Non-linear, non-parallel, or non-overlapping cases continue to the general solver.
6. Otherwise sample the caller's bounded curve-parameter interval. Identify local-minimum samples, group adjacent seeds into connected one-dimensional basins, choose a seed per basin, and refine each independently using bounded golden-section minimization. Keep only refined candidates that remain within the search disk.
7. Sort retained minima by horizontal separation, then distance from the search centre, then curve parameter. Return the best candidate and all distinct retained local minima.

## Tuning options

- `closest_pair_sample_count` — default 48 subdivisions, clamped to 8–192. The array contains one more sample than the subdivision count. Higher values can help resolve unusually close or narrow minima, at additional evaluation cost.
- `closest_pair_grid_minimum_epsilon_m2` — default `1e-10 m²`; tolerance used when identifying local-minimum sample seeds.
- `closest_pair_tie_tolerance_m` — default `1e-6 m`; separation tie tolerance before search-centre distance is used.
- `closest_pair_refinement_iterations` — default 28, clamped to 8–48 golden-section iterations per basin.
- `vertical_tolerance_m` — default 5.0 m; affects only the elevation-compatibility/grade-separation result.
- `search_radius_tolerance_m` — small linear tolerance applied to the search radius before squaring it.
- `linear_continuum_straightness_tolerance_m` and `linear_continuum_parallel_sine_tolerance` — tolerances for recognising the special straight/parallel analytic case.

## Test coverage

Test file: `scripts/tests/bounded_offset_curve_tangent_closest_pair_test.gd`. The user confirmed this test and the Step 5 regression tests passed on Godot 4.7.2. Coverage includes:

- Interior projection and expected closest station.
- Clamping to both finite tangent endpoints.
- Caller curve-parameter bounds and search-radius rejection.
- Sloped tangent grade and independently reported horizontal/vertical separation.
- Preservation of actual curve/tangent intersections.
- Multiple disconnected local minima.
- Parallel continua, finite shared interval, and reversed curve direction.
- Centre-nearest selection on a coincident projected interval that remains grade-separated.
- Invalid curve input.

No in-editor check is required for this isolated calculation step.

## Limitations and next step

- One source cubic span per call. The API does not enumerate compatible spans in `VirtualRoadPath`, aggregate candidates across a multi-span approach, or de-duplicate results across adjacent spans. That must be handled before this is used as a whole-road query.
- The general non-continuum search is sample-seeded. A very narrow local minimum between coarse samples may require increasing `closest_pair_sample_count`; adaptive sampling is not part of this step.
- Step 5A–5D2 are now independently tested calculation primitives. Step 6 will enumerate compatible incoming/outgoing lane pairs across distinct approaches. The primitives remain disconnected from live junction construction until the subsequent boundary and integration gates are complete.
