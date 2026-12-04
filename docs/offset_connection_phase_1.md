# Offset Connections — Phase 1: Endpoint Abstraction

Target engine: Godot 4.7.

## Goal

Introduce a consistent API for reading the physical endpoints and approach
directions of a `RoadSegment`, without changing road generation or rendering.
This is deliberately a compatibility-first step: existing code continues to
work as before, and all existing roads should initially have zero endpoint
offset.

## Source of truth

- `RoadNode.position` remains the logical graph/junction position.
- `RoadSegment.curve` stores the physical road geometry.
- The first/last `Curve3D` point is the physical endpoint.
- `RoadSegment.get_endpoint_offset(is_start)` is physical endpoint minus
  logical node position.
- `RoadSegment.get_endpoint_outward_tangent(is_start)` points from the
  endpoint into the road segment. It retains its Y component.

This stage intentionally does not introduce a separate `RoadPort` class. The
existing `RoadNode.segment_ends` entries already identify a segment endpoint,
so the segment curve can serve as the initial endpoint record without storing
duplicate position data.

## New API

### `RoadSegment`

- `get_endpoint_position(is_start)`
- `get_endpoint_outward_tangent(is_start)`
- `get_endpoint_offset(is_start)`
- `get_endpoint_alignment_error(is_start)`

### `RoadNode`

- `get_connection_position(seg, is_start)`
- `get_connection_outward_tangent(seg, is_start)`
- `get_connection_offset(seg, is_start)`

### `RoadGraph` diagnostic

`RoadGraph.get_endpoint_alignment_issues(tolerance = 0.01)` returns an array
of dictionaries describing endpoints whose curve endpoint differs from the
logical node position by more than the tolerance. On the unmodified baseline,
this should return an empty array.

Example temporary debug call from a script after the level has loaded:

```gdscript
var issues := RoadGraph.get_endpoint_alignment_issues()
print("Endpoint alignment issues: ", issues.size())
for issue in issues:
    print(issue)
```

## Behavior preserved

- No curve points or handles are moved.
- No road meshes are regenerated differently.
- No lane trims or lane arcs are changed.
- No save format changes are required.
- `RoadNode.is_pass_through()` now reads its approach direction through the
  new segment endpoint API; the direction convention is unchanged.

## Exit criteria

1. Project opens and runs in Godot 4.7 with no new parse errors.
2. Existing straight, curved, S-curved and elevated roads look unchanged.
3. A loaded level reports zero endpoint-alignment issues.
4. Lane graph and junction connections behave as they did before.

## Legacy assumptions identified for later phases

The following files still intentionally use logical node centers in geometry or
editing calculations. They are not changed in Phase 1; they are the migration
queue for offset-aware behavior:

- `scripts/core/junction_mesh.gd`: constructs approach edges from the junction
  center and neighboring node positions. This is the primary Phase 4 rewrite.
- `scripts/sim/lane_graph.gd`: computes per-node lane trims and some approach
  directions from `RoadNode.position`. It needs per-connection trimming.
- `scripts/sim/lane_arc_builder.gd`: sorts/assigns approaches using the chord
  between logical nodes. It must consume endpoint tangents.
- `scripts/build/road_builder.gd`: Move It selection, handle placement, node drag,
  and segment bowing use node positions. This is the main Phase 2 editing work.
- `scripts/build/snap_resolver.gd` and `scripts/build/guidelines.gd`: snapping and
  construction guides are based on logical node centers/chords.
- `scripts/core/road_ops.gd`: several segment crossing and bounds checks use
  the chord between node centers; those need curve/endpoint-aware updates.
- `scripts/core/road_segment.gd`: elevation support pillars are positioned from
  logical node centers. This should be revisited when endpoint elevation offsets
  are introduced.

These usages remain valid for the current zero-offset baseline. Do not replace
them all mechanically: some operations (graph identity, marker placement, node
labels, snapping to the logical junction) should continue to use node centers.
Each call site needs to be classified by whether it wants the logical node or
the physical connection endpoint.
