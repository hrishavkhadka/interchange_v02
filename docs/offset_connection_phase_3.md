# Offset connections — Phase 3: road and junction mesh alignment

## Goal

Make the visible road slab and the junction approach patch use the physical
`Curve3D` endpoint and the same sampled cross-section. `RoadNode.position`
continues to identify the logical junction; it is no longer treated as the
physical location of every connected road end.

## Changes

- `RoadMesh.sample_surface_frame()` and `RoadMesh.sample_cross_section()` now
  provide the shared center/tangent/width frame used by road slabs and junction
  approach geometry.
- `RoadMesh.build_slab()` builds its vertices from those shared cross-sections.
  Existing width, UV, normal, sampling density, and surface-lift behavior are
  retained.
- `RoadSegment.get_visual_inset_distance(is_start)` owns the endpoint inset
  calculation. The road slab and junction mesh now use the same distance.
- `JunctionMesh` samples each approach at its physical curve endpoint and at
  the trimmed road-slab boundary. This removes the old assumption that a
  connection runs from `RoadNode.position` toward the opposite node position.
- The existing convex-hull / triangle-fan junction fill is intentionally
  unchanged. It is a temporary shape builder and is addressed in Phase 4.

## Explicitly deferred

- Concave or multi-contour intersection footprints, robust polygon union and
  triangulation.
- Lane connector direction and lane trimming changes. `LaneBuilder` already
  offsets lanes from the `RoadSegment.curve`, but `LaneArcBuilder` still uses
  logical node-to-node vectors for its movement-direction inputs; that is
  planned for Phase 5.
- Per-port lane counts, restrictions, and road-type transitions.
- Vertical endpoint editing, banking, and grade-separated topology changes.

## Validation checklist

1. Open the project and confirm it parses/runs without script errors.
2. Check ordinary zero-offset straight roads and curved roads: road surface,
   junction patches, and existing junction appearance should remain intact.
3. Select a junction with Move It and drag one orange connection handle
   sideways. Only that physical road endpoint should move; its slab should meet
   the junction patch without a visible gap.
4. Drag the green junction-center handle. The physical endpoint offsets should
   remain unchanged relative to the moved logical node.
5. Test T-junctions, skewed three/four-way junctions, and a curved approach.
6. Repeat with an elevated road / ramp and confirm the patch does not jump to
   the logical node height or detach from the road surface.
7. Save, reload, and recheck the offset connection geometry.

## Known limitation after this phase

The convex hull can still overfill concave or asymmetric junctions and may
create broad triangular fills for complex ramps. A visually continuous seam
is the target here; realistic intersection footprints are the next milestone.
