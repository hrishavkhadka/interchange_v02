# Phase 4A — Tangent-derived junction boundaries and waypoint absorption

## Scope

This milestone addresses the remaining Phase 3.5B placement problems and introduces the first per-approach junction-boundary calculation. It does not replace the convex-hull junction surface yet; that remains a later Phase 4 geometry step.

## Changes

### Snapping priority

- Added separate centre-core capture for logical junctions and generated waypoints. Generated waypoint cores use a 3.25 m ray-capture radius; a junction centre has a compact 1.25 m priority zone so offset ports elsewhere in its patch remain selectable.
- Cyan junction-region snaps obey the cumulative-width offset-port reach limit; direct green node snaps remain available even when a proposed offset port would exceed that limit. Ordinary endpoints and generated degree-two waypoints remain eligible for deliberate node snapping.
- Junction node/waypoint centre acquisition has a direct core. The exact logical centre wins; a clearly closer junction lane arc can be selected even near the centre, and a click elsewhere in the patch can preserve an offset port.
- For either endpoint being placed, junction-volume attachment runs before ordinary lane/segment split snapping. Lane-connector arcs are resolved first when they are clearly closer. A start point uses a circular endpoint-cap overlap because its approach direction is not known yet.
- Lane snapping is not suppressed at generated waypoints or lane endpoints. Generated waypoints remain untrimmed in `LaneGraph`.
- Cyan junction-region snapping accepts an endpoint whose center falls inside or within half an incoming road width of the rendered patch. The endpoint may also attach when its approach corridor overlaps the patch.
- The patch acts as a shallow 3D attachment volume with a 3.5 m vertical tolerance. The cursor position is preserved as the physical offset port, and attachment does not depend on the incoming segment being long enough to create a large approach-overlap polygon.
- Offset-port reach remains bounded by cumulative connected road width and a maximum extent. Direct center snaps are independent of that offset-port limit.

### Junction footprint refresh

The footprint is calculated from the current `RoadNode.segment_ends` and each attached segment's current per-port boundary depth. It is not cached. Registering a newly connected segment emits `RoadGraph.graph_changed`, causing `JunctionRenderer` to rebuild the visible patch; subsequent snap and growth checks therefore use the enlarged footprint.

### Tangent-derived per-port boundary depths

`JunctionBoundaryCalculator` now calculates the straight boundary cross-section for each approach from outermost lane tangent lines:

1. Build lane curves for every connected approach.
2. Retain the outermost lane on each side for each entry/exit role.
3. Intersect entry-lane and exit-lane tangent lines belonging to different road approaches.
4. For each outer-lane side of the target approach, prefer an intersection lying on that actual segment. If several do, select the most inward one; if none do, retain a backward-extended intersection before considering one beyond the far end.
5. Place the boundary station a fixed 2 m outward from the selected intersection, farther along that lane's outward axis (not back toward the junction center).
6. Apply a 2 m geometric minimum and clamp the result to 40% of that segment's length.

If an outer-lane side has no usable tangent intersection, the 2 m geometric minimum is used. Tangents are infinite lines, so intersections behind the physical port remain available when a port has been positioned inside another road. The same per-port depth is used by the road slab, visible junction patch and lane-centerline trimming.

The same per-port depth is used by the road slab, visible junction patch and lane-centerline trimming. This keeps the straight road/junction seams aligned. Curved junction perimeter generation remains convex-hull-based for now.

### Waypoint-overlap handling and absorption

- Generated degree-two waypoints and unmarked degree-two nodes created by splitting a previously placed curved road are eligible when their physical ports coincide. Their original multi-span Bezier geometry is retained when they are merged. Offset two-port nodes are treated as junctions and are never absorbed as mere waypoints. Forced junctions, entry/exit nodes, labeled/demand nodes and road-profile changes are not absorbed.
- A selected segment/lane split may overlap the adjacent segment at its generated waypoint when the overlap is width-scaled and local to that split/waypoint. This no longer requires absorption to be necessary or to pass preview validation before placement is allowed.
- On commit, the tangent-derived desired boundary is checked against 40% of the particular junction-to-waypoint segment. Only when the desired depth exceeds that limit is absorption attempted. The chain is re-evaluated after each merge so subsequent waypoints become eligible as the junction approach is extended.
- Absorption joins the two adjacent source curves into one multi-span Curve3D between their retained outer physical ports. The original Bezier positions and in/out handles are preserved across the removed waypoint, including the elevation profile.
- The candidate is validated for grade (25% maximum), footprint collisions and vertical clearance before any graph mutation.
- If validation fails, the waypoint remains and the junction boundary stays clamped to its 40% limit; the placement itself is not rejected solely because the merge failed.
- Road type, lane layout, width, speed and slab profile must match across the two segments. Genuine junctions are never automatically merged.
- Node support pillars on the absorbed waypoint and affected outer endpoints are cleared before removal; the merged segment rebuilds endpoint supports from its new geometry.

### Same-junction road overlap

When the new road explicitly connects to a logical node, overlap with any existing segment already connected to that same node is permitted, including substantial or nearly parallel overlap. This supports overlapping parallel approaches intentionally attached to one junction. The separate cumulative-width junction footprint/growth envelope still limits how far the physical junction patch can grow. Unconnected same-level road overlaps remain invalid.

## Suggested Godot tests

1. Node/waypoint center snapping: approach centers from several camera angles. Verify ordinary generated waypoints snap throughout their centre core, a junction centre snaps within its 1.25 m priority zone, and lane arcs or offset-port attachment remain available outside it.
2. Lane snapping at generated waypoints: test every lane close to and directly over a waypoint. Verify individual lane snapping remains available and is not replaced by cyan or waypoint snapping.
3. Cyan junction attachment: start and end a short segment inside the visible patch, just outside its edge within half a road width, and from several elevations up to the 3.5 m tolerance. Confirm that each physical port stays at the cursor and the target remains the existing logical junction.
4. Repeated offset ports: add several offset approaches; verify the new port joins the selected logical junction, the physical endpoint offset is preserved, and the cyan target/patch updates after each addition.
5. Growth limits: attempt a chain of offset ports and an elongated patch; verify the cumulative-width reach still bounds attachment while a short segment ending inside an existing patch is not rejected solely due to its length.
6. Same-junction parallel overlap: create two substantially overlapping or nearly parallel roads that both explicitly attach to the same junction. Verify they are allowed. Repeat with a disconnected road and verify it is rejected.
7. Waypoint absorption: create a new junction by snapping to a road close to an ordinary generated degree-two waypoint. When the tangent-derived depth exceeds 40% of the short approach segment, verify the waypoint disappears and its two segments become one.
8. Boundary below the 40% limit: verify the nearby waypoint remains, the road is still placeable when overlap is local, and the junction seam remains capped at the limit.
9. Failed absorption: arrange for the proposed merged segment to violate grade or collision validation. Verify no existing segment/node is lost and the junction is built with a squeezed boundary instead.
10. Preservation cases: verify a genuine multi-arm junction or a road-type/lane-profile transition is never absorbed.
11. Wide and asymmetric roads: test 5+2 approaches, skewed intersections, shallow ramp merges and offset ports. Inspect that each straight black-patch edge and lane-centerline termination use the same per-port station.
12. Save/reload: verify port offsets, absorbed topology and junction boundaries rebuild correctly.

## Known limitations

- The visible junction surface still uses the existing convex hull, so concave and compound junction footprints are not solved in this milestone.
- Lane-transition Bézier handle magnitudes are still equal at both ends. Tangent-intersection-based independent lane-connector handles remain planned for Phase 5.
- Godot runtime validation is required; this milestone was statically checked and patch-tested but not executed in the Godot editor/runtime here.
