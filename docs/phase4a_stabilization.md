# Phase 4A stabilization: boundary direction, lane snapping, and rebuild performance

## Junction boundary direction

Tangent-line intersections are measured as signed longitudinal projections from each outer-lane physical port. Infinite tangent lines are retained in both directions, including backward intersections when a physical port lies inside another road. For each outer lane, an intersection on the actual approach segment is preferred; when several lie on that segment, the most inward one is selected. If none lies on the segment, a backward intersection is retained ahead of one beyond the far end. The boundary station is placed a fixed 2 m outward from the selected intersection, away from the junction, with a 2 m geometric minimum and a 40% per-segment trim cap. Longitudinal trim is no longer inflated by half the road width, which was producing overly gentle boundaries at obtuse approaches.

## Boundary record performance

The boundary calculator now samples only the two required lane-offset positions (the physical port and a short sample into the road) instead of building an entire temporary lane `Curve3D` for every lane of every connected segment. It preserves the same lane lateral offsets, tangent sampling delta, and entry/exit direction logic.

## Lane-arc construction performance

`LaneGraph` builds one segment-to-lanes index during each graph rebuild. `LaneArcBuilder` uses that index to retrieve lanes for each connected approach, avoiding a full scan of all graph lanes for every junction arm.

## Spatial queries and preview allocations

Cursor lane-connector lookup uses the spatial arc index rather than scanning every lane arc. Segment-split curve snapshots are captured only on actual clicks, not on every preview frame. Road footprint, lane and arc cursor searches use the existing 32 m spatial grid and cached bounds.

## Snapping behaviour

- Lane snapping has no waypoint or endpoint dead-zone. Its finite lateral capture radius is a maximum cursor-to-lane-centreline distance, not a minimum distance from a waypoint.
- The 0.45 m endpoint exclusion applies only to road-centreline segment splitting, preventing a split directly on a graph node.
- Road-centreline capture is modestly stronger (up to 1.35 lane widths, capped by half the road width).
- A lane target must be at least 0.50 m closer than the road centreline target to take priority; otherwise the road centreline wins the tie region. The closest-point helper now returns the refined point distance rather than the coarse sampling distance, so this comparison is based on the actual refined candidates.
- Junction lane-connector arcs are queried through the spatial index. With Lane snapping enabled, the cursor can snap to those arc centrelines. Cyan junction-region attachment intentionally keeps the cursor's position as an offset port; it does not move the cursor onto a connector curve.

## Placement rejection diagnostics

When a placement click is rejected, RoadBuilder prints the validation reason recorded by `RoadOps`, for example a same-level overlap with a segment UID or a minimum-radius failure. This is intentionally emitted on click, not continuously during preview.

## Additional stabilization pass

- Boundary depth retains signed tangent projections and applies the fixed setback outward from the selected intersection. Selection prefers the most inward intersection that actually falls on the target segment.
- Road spatial caches use explicit invalidation from `setup()`/`rebuild_mesh()` and cheap curve-resource/width checks instead of rebuilding a formatted control-point signature on every cursor or collision query.
- New segments are attached to their endpoint nodes before their first mesh build, so the mesh is generated once with the final port trims. Existing neighbours are rebuilt only when a real junction/bend boundary can change; pure waypoints with coincident physical ports skip redundant mesh rebuilds.
- Lane snapping has no endpoint dead zone. Near a trimmed junction-lane endpoint, the lane target resolves to its existing logical junction node instead of attempting to split the approach at the patch edge. The 0.45 m exclusion remains specific to splitting the road centreline.
- Logical junction centers and generated waypoints have dedicated center-snap cores. A junction centre has a compact 1.25 m priority zone; outside that zone, a clearly closer lane connector can win or junction-volume attachment can preserve an offset port.
- For either endpoint of a new segment, the visible junction patch plus half the incoming road width is treated as a shallow attachment volume (3.5 m vertical tolerance). The cursor position is retained as the physical offset port. Lane-connector arcs are resolved first when they are clearly closer; the volume then wins over ordinary lane/segment splitting. A start endpoint uses an endpoint-cap overlap because its approach direction is not yet known.
- Offset two-arm nodes are real junctions when their shared physical port is displaced from the logical node centre, even if the two physical endpoints coincide with each other. Only ports aligned with both each other and the logical centre can be hidden as pass-through waypoints.
- Absorption eligibility includes unmarked degree-two curve-split nodes when their physical ports coincide and their road profiles match. Merged Bezier spans retain their control handles.
- Offset-port reach remains bounded by cumulative connected road width, but the full incoming road length and preview-hull aspect ratio no longer decide whether an endpoint inside the patch can attach.
