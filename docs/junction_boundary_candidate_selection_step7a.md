# Step 7A — Centreline projection and reference-candidate selection

## Purpose

Select one reference candidate side for each physical junction approach from the validated Step 6C lane-pair candidate set. This increment is read-only. It determines the geometric reference station only; it does not apply the boundary setback or create a cross-section.

## API

`JunctionBoundaryCandidateSelector.select(enumeration_result, consolidated_result, options = {})`

Inputs are the `JunctionLanePairEnumerator.enumerate()` result and the `JunctionLaneCandidateConsolidator.consolidate()` result for the same node. Both must be valid read-only results, and their node IDs must match. The selector consumes only `elevation_compatible_candidates`; grade-separated candidates remain counted in diagnostics but cannot define an at-grade boundary.

## Per-approach coordinate

For each physical approach, `s = 0` is its physical road-end cross-section. Positive station travels away from the junction into the road; negative station lies inside the junction along the finite inward tangent. The physical target segment is the first entry of that approach's `VirtualRoadPath`, so its interval is `[0, first_entry.length]`. The complete chain length is retained for later setback work.

## Candidate-side projection

Each lane-pair candidate has two distinct points and source references. The incoming point is projected only onto its incoming approach, and the outgoing point only onto its outgoing approach.

- `offset_curve_span`: project the original candidate point onto the centreline of its source Bezier span. The projection is refined over the bounded parameter interval, then converted to continuous virtual-path station using the source segment's path entry and native traversal direction.
- `junction_port_tangent`: project onto the physical approach's centreline outward tangent. The dot-product station is negative for a point inside the junction. The source tangent station must remain within the finite Step 6B extension.

The original candidate point is never overwritten. The result separately stores the projected centreline point, path tangent, projected station, source path station, signed lateral residual, horizontal perpendicular residual, vertical residual, and combined perpendicular residual.

## Selection rule

For each approach independently:

1. If one or more valid elevation-compatible candidates project inside the physical target segment, select the one with the greatest positive station (furthest inside that segment).
2. If none lies inside the physical segment, select the candidate with the smallest longitudinal distance to `[0, segment_length]`: `-s` for a negative station, `s - segment_length` beyond the far end.
3. For ties, select the smaller perpendicular residual. Remaining ties are deterministic: actual intersection, coincident interval, closest approach, then candidate ID. The chosen kind is never changed.

Different lane pairs and candidate points are not spatially collapsed. A single candidate may contribute one side record to each of its two approaches, but those are selected independently.

## Result

The result contains one record per physical approach, all projected candidate-side records for that approach, counts of candidates inside/outside the physical segment, the selected reference record (or an explicit missing status), the selection rule, and diagnostics for rejected candidate sides. The grade-separated candidate records and count are passed through unchanged for diagnostics; they are excluded only from reference selection.

Curve-centreline projection uses a bounded coarse parameter scan (64 samples per span by default) followed by golden-section refinement of each sampled local-minimum basin (36 iterations by default). These values can be overridden through `options` within validated limits. Tangent candidates use a direct finite-tangent projection.

## Non-goals

Step 7A does not apply setback `D`, cross ordinary waypoints to produce a boundary station, calculate final lane/road cross-sections, enforce minimum remaining road length or adjacent-junction separation, draw a debug overlay, build a junction patch, mutate road topology, or connect to live placement/rendering. Those are later Step 7 increments.

## Tests

`res://scripts/tests/junction_boundary_candidate_selector_test.gd` covers the furthest-inside rule, inside-over-outside precedence, nearest-interval fallback and perpendicular tie-break, reversed native traversal, multi-segment waypoint chain station mapping, negative tangent stations, grade-separated exclusion, candidate-kind preservation, provenance rejection, node mismatch, duplicate approach IDs, non-junction input, empty candidates, malformed candidate-side accounting, and curved-centreline projection with true arc-length stationing.
