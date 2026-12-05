# Move It refinements: connection handles, Alt locking, bowing, and snap elevation

This change set builds on the tested offset-aware geometry and the separately tested vertical-clearance move validation.

## Changes

- Orange connection handles are positioned farther into their approaches. Their offset scales with road width and is clamped so it does not grow without bound on wide roads or long segments.
- Junction handle picking checks every orange connection handle and every cyan Bezier handle, then selects the closest gizmo hit. The green junction-center handle participates in the same nearest-hit arbitration. This avoids the old first-entry-wins behaviour and reduces accidental selection of the wrong connection.
- The green node-center pick radius is tighter than the connection-handle radius to make the center and orange handles easier to distinguish.
- Holding Alt during a handle drag (including pressing or releasing it mid-drag) locks the connected endpoint handles. At a degree-two waypoint it retains the straight-through behaviour: the opposite endpoint handle is set to 180 degrees from the dragged handle, while preserving its handle length and vertical grade component.
- Alt-drag at a junction with three or more connected ends rotates the other endpoint handles by the same yaw delta. This preserves their relative angular arrangement instead of forcing every other branch to mirror the dragged branch.
- Segment bowing records the cursor's initial lateral offset and applies only the change from that starting offset. It uses the same horizontal XZ direction for both the initial offset and subsequent drag updates, including on sloped segments. The curve therefore bows gradually instead of snapping its handles sideways on the first movement.
- Snap previews no longer change the active elevation. The elevation is adopted only inside actual click handlers when the click resolves to a node, lane, or segment snap.

## Deliberately deferred

- Junction occupancy/collision should eventually include the junction footprint, not only the independently editable segment centerlines. This will prevent a road from being placed in a gap opened by pulling connection endpoints apart. Address this together with Phase 4 junction footprints and placement validation.
- Short-segment lane trimming is a separate lane-geometry issue. The current LaneBuilder 45% cap and zero-trim fallback are not changed here. Address this during Phase 5 lane geometry after Phase 4 establishes robust junction footprints.

## Test checklist

1. At a wide multi-approach junction, drag each orange handle independently and the green center handle. Confirm that the intended handle wins when gizmos are close together.
2. On a junction with at least three connections, Alt-drag each cyan endpoint handle and verify every other connected endpoint handle rotates with it while preserving relative angles.
3. At a two-connection waypoint, Alt-drag one cyan handle and verify the opposite handle returns to 180 degrees.
4. Select a segment, click near its middle, and move the mouse slowly. The first few pixels of movement should produce a gradual bow without an initial snap. Repeat on a sloped segment.
5. Hover over a ground-level road while previewing an overpass. The snap marker should follow the road, but the displayed active elevation should remain unchanged until clicking the snapped location.
6. Click a snapped node/segment/lane and verify the active elevation adopts that object's height.
7. Recheck saving/loading, lane generation, and vehicle movement after the edits.
