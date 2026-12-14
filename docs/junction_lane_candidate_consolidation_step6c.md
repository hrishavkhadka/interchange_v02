# Step 6C — Lane-pair candidate consolidation and validation

## Status

Implementation prepared; Godot 4.7.2 runtime verification is pending.

## Purpose

`JunctionLaneCandidateConsolidator` consumes the flattened result from `JunctionLanePairGeometryEvaluator` and creates a validated, deterministically ordered candidate set grouped by ordered physical approach pair.

This increment is read-only. It does not select one candidate for a boundary, calculate setback, change road topology, create connectors, or update rendering.

## API

```gdscript
JunctionLaneCandidateConsolidator.consolidate(
    evaluation_result: Dictionary,
    options: Dictionary = {}) -> Dictionary
```

The evaluator result must be valid and read-only and must include a finite `search_center`, positive `max_search_radius_m`, and a candidate array.

## Validation

Each candidate is checked for:

- a unique, non-empty candidate ID and lane-pair ID;
- a recognized candidate kind (`intersection`, `coincident_interval`, or `closest_approach`) and geometry-pair type;
- distinct incoming and outgoing physical approaches;
- matching lane IDs, approach IDs, and movement roles in both source references;
- a valid source type and source parameter/station (`offset_curve_span` or `junction_port_tangent`), including the finite tangent-extension bound;
- a matching pair-result record, so candidate lane/approach identity cannot drift from the lane pair that generated it;
- finite 3D candidate positions, both inside the evaluator's horizontal search radius;
- internally consistent horizontal/vertical separation metrics and midpoint/point-XZ metadata;
- consistent actual-intersection/coincident-interval flags;
- mutually consistent elevation flags and the selected vertical tolerance;
- non-empty, unique geometry-pair provenance IDs.

Invalid candidates are retained in `rejected_candidates` with their original record and explicit rejection reasons. One invalid candidate does not discard the remaining valid candidates.

## Consolidation policy

Accepted candidates are grouped by the ordered approach key:

`incoming_approach_id => outgoing_approach_id`

Each group keeps its lane-pair IDs, candidate IDs, complete candidate records, counts by candidate kind, and counts by elevation class.

**No cross-lane spatial deduplication is performed.** Two different lane pairs can produce candidates at the same XZ location and still represent distinct lane movements. Repeated visits to the same XZ location at different virtual-path stations are also distinct. Step 6B-B already de-duplicates duplicate geometry results within a single lane pair when both side positions and stations match; Step 6C must not broaden that rule across lane pairs.

Projected grade-separated intersections and coincident intervals remain in the output for diagnostics, marked `elevation_classification = "grade_separated"` and `is_elevation_compatible = false`. The consolidator never promotes them to same-level connections.

## Result structure

- `candidates`: accepted normalized candidates in deterministic order;
- `rejected_candidates`: rejected candidate records with reasons;
- `approach_pair_groups`: candidates grouped by ordered physical approach identity;
- counts by candidate kind, lane pair, approach pair, and elevation classification;
- `status`: `consolidated`, `completed_with_rejections`, `no_candidates`, or `not_a_junction`.

Each accepted candidate retains its original source dictionaries, solver diagnostics, and geometry-pair provenance, with additional validation and elevation-classification fields.

## Tolerances

- Default vertical tolerance: 5.0 m, matching `BoundedGeometryIntersections`.
- Default metric consistency tolerance: 5 mm.
- Default search-radius verification tolerance: 1 mm.
- Source tangent stations must remain inside the finite `tangent_extension_m` returned by Step 6B-B.

If Step 6B-B was run with a non-default `vertical_tolerance_m`, pass the same value to `consolidate()` so grade classification uses the identical threshold.

## Test

```powershell
godot --headless --path . --script res://scripts/tests/junction_lane_candidate_consolidator_test.gd
```

The test covers approach grouping, grade-separated projected coincidence, distinct lane-pair candidates at identical positions, malformed provenance, search-radius rejection, inconsistent separation metrics/elevation flags, duplicate candidate IDs, non-junction/invalid inputs, and direct compatibility with a real Step 6B-B evaluator result.
