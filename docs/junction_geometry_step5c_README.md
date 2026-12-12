# Junction Geometry Rebuild — Step 5C

## Bounded offset-curve / offset-curve intersections

This is an isolated mathematical utility. It does not connect to `RoadBuilder`, `RoadOps`, `LaneGraph`, junction boundary generation, snapping, or rendering.

## API

`BoundedGeometryIntersections.intersect_bounded_offset_curves(...)`

The call accepts two `Curve3D` resources, one cubic span index and lateral offset per curve, a 3D search centre and maximum XZ search radius, optional parameter bounds for each span, and an options dictionary.

Each curve argument may contain multiple points, but a single call evaluates only the span selected by its index. Enumerating and aggregating all spans of a `VirtualRoadPath` is intentionally deferred.

## Calculation

1. Evaluate each offset span through `OffsetCurveGeometry.evaluate()`.
2. Uniformly sample each bounded parameter range (96 by default, configurable up to 256).
3. Use expanded XZ chord bounds and finite chord closest-pair calculations to seed candidate parameter pairs. When the finite chords genuinely cross, calculate their intersection fractions directly with 2D cross products and use those fractions instead of the closest-pair result. This matters for shallow crossings: the closest-pair solver's near-parallel denominator guard can otherwise choose a poor seed even though a finite crossing exists. Each candidate receives a local parameter window, padded by 0.25 sample steps by default; the narrower window prevents nearby roots from being collapsed into one minimization interval.
4. Detect whether the two finite chords genuinely cross. Those candidates are retained as root seeds even when the crossing angle is shallow, and refined with damped two-parameter Newton iterations. Their chord-crossing evidence is associated with refined roots from both source parameters within half a sample cell, because the chord approximation can cross at a slightly shifted parameter from the true Bezier intersection.
5. Non-crossing candidates, including tangent contacts, use the bounded nested closest-distance minimizer. Accept a contact only within the stricter tangent-contact tolerance.
6. Enforce source parameter bounds and the maximum search-centre radius.
7. Return every distinct isolated intersection, ordered by curve A parameter. Every result retains `chord_crossing_seed` provenance. Chord-crossing evidence is associated with a refined result by matching both source parameters within half a sample cell. This is necessary because a sampled chord and the true Bezier can cross at slightly different parameters, especially at shallow roots; the strongest nearby evidence belongs to the geometric root even if a non-crossing candidate produced its best refinement. The two close-root regression roots are separated by more than the association window and retain independent evidence. Chord-crossing roots use strict geometric/parameter duplicate tolerances. Nearby roots from two non-crossing chord seeds use a separate half-sample-cell parameter merge, independent of the final tangent label, because float32 flat-contact refinements can straddle the strict tangent-sine threshold. When merging, prefer an explicitly tangent-labelled representative, then the lower-residual representative. This prevents one flat double root from being reported several times without merging close roots supported by genuine chord crossings. Tangency classification still uses a strict tangent-sine threshold of 0.0001, separate from the looser 0.01 near-parallel refinement threshold.
8. Detect shared projected intervals separately. Coincident intervals are not represented as arbitrary isolated roots; the result records the source interval and vertical-separation range.

The function does not return closest-pair fallbacks for non-intersecting curves. Those are part of Step 5D.

## Result distinctions

- `intersections_found`: one or more isolated intersections were accepted.
- `coincident_or_overlapping_interval`: two projected offset spans share an interval; vertical diagnostics determine whether it is same-level, grade-separated, or mixed-elevation.
- `coincident_outside_search_radius`: a shared interval exists but lies outside the bounded junction search disk.
- `all_candidates_rejected`: candidates were found but did not satisfy the root residual or search radius.
- `no_intersection`: no candidate pairs were found/refined to an intersection.
- `valid: false`: invalid input or insufficient valid offset samples.

Each isolated result retains both source parameters, span indices, lateral offsets, both 3D offset positions, XZ midpoint, horizontal residual, `chord_crossing_seed` provenance, tangent-contact classification, tangent sine and the applied tangency-classification threshold, distance from search centre, vertical separation, and elevation compatibility. Query diagnostics also report the number of finite-chord crossing seeds, accepted tangent-contact candidates, tangent-contact merges, the applied tangent duplicate windows, the tangency-classification threshold, and candidate-window padding fraction.

## Tests

Run the new test first:

```powershell
godot --headless --path . --script res://scripts/tests/bounded_offset_curve_curve_intersections_test.gd
```

Then run the regression suite:

```powershell
godot --headless --path . --script res://scripts/tests/bounded_geometry_intersections_test.gd
godot --headless --path . --script res://scripts/tests/bounded_offset_curve_intersections_test.gd
godot --headless --path . --script res://scripts/tests/junction_region_entry_test.gd
godot --headless --path . --script res://scripts/tests/road_footprint_overlap_test.gd
godot --headless --path . --script res://scripts/tests/road_geometric_interaction_detector_test.gd
godot --headless --path . --script res://scripts/tests/junction_interaction_detector_test.gd
godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd
godot --headless --path . --script res://scripts/tests/curve_math_test.gd
godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
```

No in-editor checks are required for Step 5C because there is no live road-building or visual integration.

## Current limitations

- One cubic span per side per call. A future aggregator must enumerate relevant span pairs and de-duplicate results while retaining source segment identity and cumulative virtual-path station.
- Uniform bounded sampling is a candidate-generation stage, not an adaptive or formal proof that every possible high-frequency intersection is found. Increase `sample_count` for unusual custom curves; later performance/coverage measurements can justify adaptive subdivision.
- The minimization fallback is local to each candidate parameter window. Candidate windows are intentionally kept smaller than the former three-sample-step windows; increasing `candidate_window_padding_fraction` can improve tolerance for chord-approximation error, but values approaching 0.5 can again allow close roots into one minimization window. Tangent-only candidates from adjacent cells are consolidated within half a source sample cell; transverse chord-crossing roots continue to use strict duplicate tolerances. A future closest-pair solver will handle globally bounded nearest-pair queries explicitly.
- This step is a geometric calculation primitive, not a junction-membership or lane-pair policy implementation.


## Tangent deduplication correction

A tangent contact can be seeded by adjacent non-crossing chord pairs whose refined tangent-sine values differ slightly due to float32 curve storage. Deduplication therefore keys off `chord_crossing_seed` rather than requiring both candidates to pass the strict tangent label threshold. Only two non-crossing seeds within half a sample cell can use this merge path. Actual crossing seeds continue through the stricter duplicate tolerances.
