# Step 6B-B — lane-pair bounded geometry evaluation

## Status

Implementation prepared; runtime verification is pending the user's Godot 4.7.2 test run.

## Purpose

`JunctionLanePairGeometryEvaluator` takes the read-only lane-pair records from `JunctionLanePairEnumerator` and the source-preserving lane geometry from `JunctionLanePathGeometry`, then invokes the independently tested Step 5 intersection and closest-pair solvers.

It does not choose a final boundary candidate, construct lane connectors, alter junction topology, or mutate road/curve resources.

## API

```gdscript
JunctionLanePairGeometryEvaluator.evaluate(
    enumeration_result: Dictionary,
    search_center: Vector3,
    max_search_radius_m: float,
    tangent_extension_m: float,
    options: Dictionary = {}) -> Dictionary
```

The search centre, horizontal search radius, and finite inward tangent extension are explicit required arguments. This prevents the orchestration layer from silently inventing an unbounded or global search region.

## Geometry combinations

For each incoming/outgoing lane pair, the evaluator constructs the complete pair geometry and evaluates:

1. Every incoming source offset span against every outgoing source offset span using Step 5C and Step 5D1.
2. Every incoming source offset span against the outgoing lane's finite junction-port tangent using Step 5B and Step 5D2.
3. The incoming lane's finite junction-port tangent against every outgoing source offset span using Step 5B and Step 5D2. The curve/tangent solver's return order is normalized so the aggregate always has incoming data on side A and outgoing data on side B.
4. The two finite junction-port tangents using Step 5A.

For a lane pair with `N` incoming source spans and `M` outgoing source spans, this creates `N*M + N + M + 1` primitive geometry-pair queries. Every primitive query calls both its intersection solver and its closest-pair solver.

## Candidate semantics

The aggregate candidate kinds are:

- `intersection`: a bounded projected XZ intersection returned by the dedicated Step 5 intersection query. Both 3D positions and their vertical separation are retained. A horizontally intersecting but grade-separated pair remains explicitly marked as grade-separated.
- `closest_approach`: a bounded non-intersecting local minimum. All retained local minima returned by Step 5D1/5D2 are included, not only the globally selected one.
- `coincident_interval`: the deterministic representative of a bounded projected overlap interval returned by a Step 5D closest-pair query. The underlying solver result retains interval diagnostics; projected coincidence is not assumed to mean 3D coincidence.

When a closest-pair solver reports that its selected pair is an actual intersection, the aggregate does not append that result a second time. The dedicated intersection query remains the authority and contributes all of its distinct roots.

## Provenance and ordering

Every candidate retains:

- lane-pair, incoming/outgoing lane, and approach identities;
- the incoming and outgoing source geometry types;
- source `RoadSegment` identity, source Bezier span index, parameter, and native lateral offset for curve members;
- junction-port tangent station for tangent members;
- virtual-approach station, where zero is the physical port, positive is outward along the road, and negative is inward into the junction;
- both independently evaluated 3D positions, midpoint, horizontal and vertical separation, elevation compatibility, and grade-separation status;
- the solver-specific candidate and status for diagnostics.

The aggregate uses a deterministic candidate order: actual intersections, coincident intervals, then closest approaches; candidates within a kind are sorted by search-centre distance and stable identity.

## Span-boundary de-duplication

Adjacent Bezier spans and curve/tangent transitions can produce the same physical candidate at a shared endpoint. The evaluator merges only candidates of the same kind when both incoming and outgoing XZ positions and both virtual-path stations match within their respective tolerances (default 1 mm). Distinct visits to the same XZ location at different path stations remain separate, so loops and repeated crossings are not collapsed solely by geometric position.

The merged candidate retains all contributing `geometry_pair_ids` and a duplicate count.

## Result structure

Top level:

- `status`: `evaluated`, `no_lane_pairs`, `no_candidates_within_bounds`, `completed_with_rejections`, `not_a_junction`, or `invalid_input`.
- `pair_results`: one record per lane pair successfully converted to source geometry.
- `rejected_pairs`: lane-pair records that could not be converted.
- `candidates`: flattened candidates across all successfully evaluated pairs.
- query counts, rejection counts, and candidate counts by kind.

Each pair result retains its own candidate list and each primitive geometry-pair result, including the underlying intersection and closest-pair solver responses. This is deliberate diagnostic detail for this calculation-only milestone.

## Limits

- All source Bezier spans in the virtual approach descriptor are enumerated. Each Step 5 API is still invoked one source cubic span at a time.
- The current implementation uses the finite tangent created at the physical junction port by Step 6B-A. It does not create additional tangents at waypoints.
- This stage does not apply a maximum acceptable closest-approach separation. The design plan has not yet finalized that policy.
- It does not apply the Step 7.2 boundary-selection rule, select a furthest-inside candidate, calculate setback, or build any geometry.

## Test

`res://scripts/tests/junction_lane_pair_geometry_evaluator_test.gd`

The test checks all four geometry combinations, candidate provenance and canonical incoming/outgoing ordering, reversed source direction, Cartesian enumeration across multiple spans, explicit search bounds, invalid inputs, non-junction handling, and read-only source-curve preservation.
