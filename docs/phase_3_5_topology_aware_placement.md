# Phase 3.5 — topology-aware placement and offset junction ports

## Goal

Separate logical connectivity from physical road placement. A road can connect
into an existing junction at a physical endpoint chosen by the user without
moving that endpoint to the logical `RoadNode.position`. The difference is
stored as the endpoint offset already supported by `RoadSegment.curve`.

This phase also removes accidental node reuse for free endpoints and replaces
the old centerline-distance / nearest-node placement exemptions with
width-scaled road-footprint overlap validation.

## Connection target types

`SnapResolver.resolve_position()` now returns the selected target identity as
well as the snapped point:

- `node`: the exact logical node center. The physical endpoint is the node
  position, so the initial endpoint offset is zero.
- `junction`: a point inside the current visible junction patch, outside a
  small center core. The exact `RoadNode` is retained, but the physical XZ
  endpoint stays at the cursor position. Its Y is set to the junction level.
- `segment` / `lane`: the exact selected segment is retained. The road splits
  that segment at the selected physical point; it does not attach to another
  nearby road.
- `guide` / `free`: there is no topology target. A new logical node is forced
  so proximity alone cannot silently connect it to an existing node.

The `Junction area` snap option is available in the snapping toolbar. Disable
it when the intention is to split an approach segment inside an existing
junction patch rather than add an offset port to the junction.

## Placement validation

- The hard endpoint-angle rejection was removed from the placement path. The
  angle snap option remains a drawing aid, not a topology/collision veto.
- Road footprints are sampled from the actual `Curve3D` centerlines and road
  half-widths. Intersecting same-level footprints are rejected unless the
  endpoint has an explicit node, junction-region, or selected-segment target.
- A node/junction target permits only a width-scaled overlap near the actual
  physical endpoints of the new and existing connected approaches. The
  overlap-area and longitudinal caps depend on road widths, not segment
  lengths.
- A segment/lane target permits overlap only near the selected split location.
- Unconnected same-level overlaps remain invalid.
- Grade-separated overlaps retain the existing 5 m vertical clearance rule.
- Move It uses the same footprint and endpoint-overlap budget for moved roads.

The initial overlap factors are deliberately exposed as constants in
`RoadOps` so they can be tuned from in-game tests without changing the model:

- `JUNCTION_OVERLAP_AREA_FACTOR = 4.0`
- `JUNCTION_OVERLAP_LENGTH_FACTOR = 4.0`

They are starting values, not a claim that every possible interchange geometry
is covered. Phase 4 will replace the temporary convex-hull junction footprint
with robust concave/multi-contour geometry.

## Conservative waypoint absorption

When a new road is attached to a real junction node/region, generated
degree-two pass-through waypoints may be absorbed only when all of these are
true:

- The waypoint is marked as an automatically generated waypoint and has
  exactly two connections.
- It has no entry/exit, forced-junction, map-label, demand, or pillar role.
- It is at approximately the same elevation as the selected junction.
- The waypoint and both existing physical ports lie inside the selected
  junction's current footprint.
- It is not also inside another real junction's footprint.
- The incoming road physically overlaps one of its incident roads inside the
  width-scaled endpoint budget.

Absorption reassigns the existing segment endpoints to the selected logical
junction but does not move their `Curve3D` endpoints or handles. Real
three-way/four-way nodes are never automatically merged. Two close logical
junctions remain distinct; shared/compound physical surfaces are deferred to
Phase 4+.

## Lane approach data

LaneGraph trimming and LaneArcBuilder entry/exit headings now use the actual
physical endpoint tangents rather than vectors between logical node centers.
This is necessary for offset ports. More advanced lane trimming and connector
redesign remains Phase 5.

## Test checklist

1. Build a straight, curved, and S-curved road with ordinary zero-offset node
   connections.
2. Click the exact green node center. Verify the new segment connects to that
   node and the physical endpoint is at its center.
3. Move the cursor inside an existing junction patch until the snap indicator
   turns cyan, then click. Verify the selected junction is retained and the
   new segment's physical endpoint stays at the cursor's XZ location rather
   than being moved to the logical center.
4. Move the cursor outside the snap target without a snap indicator. Verify the
   endpoint is independent even when it is within 5 m of an existing node.
5. Disable `Junction area`, click an existing approach road, and verify only
   that exact segment is split.
6. At a three-way junction, add an offset fourth approach at several angles,
   including shallow merges and wide 5+2 roads.
7. Repeat with a nearby generated degree-two waypoint. Verify it is absorbed
   only when it lies inside the selected junction footprint and satisfies the
   eligibility rules. Existing road endpoints and Bézier handles should not
   visibly move.
8. Create two nearby genuine junctions. Verify they remain separate logical
   nodes even when their current physical patches overlap.
9. Attempt long parallel overlaps and unconnected same-level crossings. They
   should still be rejected.
10. Verify grade-separated overlaps with at least 5 m vertical clearance remain
    permitted, while insufficient clearance is rejected.
11. Move an endpoint or segment near a junction with Move It. Verify the same
    local overlap rules are used and genuine collisions farther along a road
    are still rejected.
12. Inspect lane arcs, vehicle paths, and lane trimming at offset junction
    ports. Check save/load persistence for all new endpoint offsets.

## Known limitations

- The junction footprint is still the existing convex-hull footprint. It can
  overfill concave/asymmetric ramp layouts; Phase 4 replaces it.
- The road-strip footprint is a sampled polygon. Very tight self-overlapping
  curves and compound junctions need more robust union/triangulation handling.
- The overlap factors may need adjustment after testing very wide roads and
  shallow ramp merges. Do not increase them without also testing long parallel
  overlaps.
- The phase does not automatically merge two genuine logical junctions.
