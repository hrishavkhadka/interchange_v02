# Move It Bowing and Local Junction Clearance

This follow-up refines three behaviours without changing the endpoint/port model introduced in Phases 1–3.

## Segment bowing

A two-point `Curve3D` can represent a straight segment with both endpoint handles at zero. Applying the bow offset directly to those zero vectors makes both handles point perpendicular to the road immediately. Segment bowing now converts this specific straight-line case to the equivalent straight cubic handles (`chord / 3` and `-chord / 3`) before applying the displacement. It does not replace only one zero handle on an already-curved segment. The perpendicular displacement is measured from the drag-start cursor position, so the curve starts from its existing shape and bends progressively. Handle growth is capped at 75% of the physical endpoint chord length, or at the original handle magnitude when an existing curve already exceeds that cap.

## Individual Bezier handle editing

Dragging a cyan handle now edits its control-point position rather than preserving a fixed vector magnitude. The mouse-to-control-point offset is captured at drag start to avoid a first-frame jump, including on elevated roads. The horizontal handle length can grow or shrink, while the original vertical grade component is retained. The maximum total handle length is 75% of the endpoint chord length.

## Junction-aware placement and Move It validation

Collision checks still reject overlapping roads away from junctions. They now allow a local overlap when both road centerlines collide inside the combined-width envelope of a real shared/nearby endpoint pair. The local radius is the sum of both road half-widths plus 1 m, so wider approaches are not judged using an envelope sized only for the wider road. Node-sharing detection now uses `RoadGraph.SNAP_RADIUS` (5 m), matching the radius used when the graph reuses/merges nodes; previously the validator used 1 m and could treat an endpoint as disconnected even though the graph would attach it to that existing node. This is intended for a short waypoint approach whose physical footprint runs into a larger intersection. Connected segments remain in the collision pass; only the local overlap around the endpoint pair is exempt, not the remainder of either road.

Short connected stubs contained within that combined-width local junction envelope no longer reserve a full 30-degree approach sector in `_endpoint_blocked`. The angular test uses each existing segment's actual endpoint tangent rather than a direction inferred from logical node centers, which is more reliable when road endpoints have been offset.

When placing a road that splits an existing segment, the split target segment remains excluded from collision checks, but its two distant endpoint nodes are no longer treated as shared nodes. This prevents unrelated roads attached to the far ends of the split segment from being ignored.

## Tests

1. Start bowing a straight two-point segment with zero handles. The handles should begin aligned with the road and progressively angle as the cursor moves sideways.
2. Bow an already-curved segment in both directions. Its initial shape should not jump, and it should retain its existing curve as the starting state.
3. Drag one cyan handle closer to and farther from its endpoint. Its magnitude should shrink and grow smoothly, with a selectable minimum of 2.5% of the chord (0.15 m floor) and a maximum of 75% of the segment chord length.
4. Repeat handle editing on elevated and sloped segments. The initial drag should not jump, and the vertical handle component should remain unchanged.
5. At a three-way junction with a nearby degree-two waypoint, try adding a fourth road at several angles. Nearby short stubs should not create an artificial 30-degree exclusion sector, but collisions outside the local junction region must still be rejected.
6. Move endpoint and Bezier handles near a nearby waypoint. Local junction overlap should not cause false rollback, while collisions farther along either road should still be rejected. Try this both where the roads share the exact same logical node and where two separate nodes are close together.
7. Verify that genuinely intersecting roads away from a shared/nearby junction are still rejected and that grade-separated roads retain the 5 m clearance behaviour.
