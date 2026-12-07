# Phase 4A stabilization: boundary direction, lane snapping, and rebuild performance

## Junction boundary direction

Tangent-line intersections are measured as signed longitudinal projections on the physical approach axis. The nearest intersection is selected for each outer lane. If the intersection lies ahead of the physical port on the road approach, the straight boundary is placed the configured outward margin beyond it. If it lies behind the port inside the junction, it cannot produce a boundary station on that segment; the approach instead uses the minimum width-based depth. This avoids taking the absolute value of an inward projection, which could trim the road too far along its approach. The resulting trim remains capped by the per-segment trim ratio.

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

- Boundary depth now preserves the sign of the outer-lane tangent intersection. An intersection behind the physical port falls back to the minimum road-width-based depth; it is never converted to a large positive trim using `abs()`.
- Road spatial caches use explicit invalidation from `setup()`/`rebuild_mesh()` and cheap curve-resource/width checks instead of rebuilding a formatted control-point signature on every cursor or collision query.
- New segments are attached to their endpoint nodes before their first mesh build, so the mesh is generated once with the final port trims. Existing neighbours are rebuilt only when a real junction/bend boundary can change; pass-through waypoints skip redundant mesh rebuilds.
- Lane snapping has no endpoint dead zone. Within 2 m of a generated waypoint's lane endpoint, the lane snap wins over the road-centreline split target. The 0.45 m exclusion remains specific to splitting the road centreline.
