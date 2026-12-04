# Offset connection editing — Phase 2

## Scope

This phase extends the existing in-game Move It tool so that each segment endpoint attached to a selected RoadNode can be moved independently in the horizontal XZ plane. It also makes moving the logical node translate all connected physical endpoints by the same delta, preserving any existing endpoint offsets.

## Controls

1. Select Move It mode.
2. Select a junction node.
3. Orange handles represent individual segment connections. Each is visually nudged into its road so zero-offset ports do not all overlap the center marker.
4. Drag an orange handle to move only that segment endpoint in XZ.
5. Drag the green node handle to move the logical junction and all attached endpoints together.
6. Drag cyan handles to adjust the approach tangent.

## Important interim limitation

The current `JunctionMesh` still creates its surface from `RoadNode.position` and node-to-node directions. It is not yet offset-aware. Therefore Phase 2 validates the data model and editing interaction; an offset endpoint may leave a temporary gap or overlap at the junction surface. Do not treat that appearance as the final intersection result. Offset-aware junction surface generation is a later milestone.

## Validation

- On a zero-offset junction, all orange handles should appear along the attached road approaches.
- Drag one orange handle: only its segment endpoint should move; the node center and other endpoints should remain fixed.
- F11 endpoint report should show the intentional offset for the moved endpoint. A nonzero value is expected after this phase; it is no longer a failure by itself.
- Drag the green node center: the node and all its connected endpoints should move together while preserving their relative offsets.
- Drag a cyan handle: the endpoint should stay fixed while the tangent changes.
- Test save/load, undo behavior if present, road elevation, and lane generation. This phase does not yet promise correct offset lane connectors or finished junction surfaces.

## Implementation notes

- Existing `RoadNode` and `RoadSegment` classes remain the source of truth.
- `RoadSegment.curve` endpoint positions represent physical connection positions.
- `RoadNode.position` remains the logical junction center.
- Endpoint editing is constrained to XZ; elevation is preserved.
- The original Move It selection, curve-handle, and segment-bowing workflows are retained and made endpoint-aware where required.
