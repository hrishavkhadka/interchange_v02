# Architecture Reference

Deep reference for Interchange subsystems. `context.md` gives the overview; this file gives details.

Stubs marked `TODO` — flesh out when touched.

## Table of Contents

1. [Coordinate Conventions](#1-coordinate-conventions)
2. [Core Graph](#2-core-graph)
3. [Lane Graph](#3-lane-graph)
4. [Junction Arc Algorithm](#4-junction-arc-algorithm)
5. [Routing](#5-routing)
6. [Simulation](#6-simulation)
7. [Build Tools](#7-build-tools)
8. [Mesh Generation](#8-mesh-generation)
9. [Curve Math & Geometry](#9-curve-math--geometry)
10. [UI](#10-ui)
11. [Saved Format](#11-saved-format)

---

## 1. Coordinate Conventions

- **Up axis**: Y (Godot default).
- **Horizontal plane**: XZ.
- **Right-side driving** (US convention).
- **Lane index 0** = rightmost lane when facing forward along a segment's `start → end` direction.
- **Direction letters**: `F` = forward (start→end), `B` = backward (end→start).
- **Lane layout strings**: e.g. `FFBB` = two forward lanes on the right, two backward on the left, when looking along start→end.

---

## 2. Core Graph

### `RoadGraph` (autoload) — `scripts/core/road_graph.gd`

Owns all nodes and segments. Single source of truth.

**State**: `nodes: Array[RoadNode]`, `segments: Array[RoadSegment]`, `_next_id`, `_next_seg_uid`.

**Signals**: `node_added(node)`, `graph_changed()`.

**Batch mode**: `begin_batch()` suppresses `graph_changed` until `end_batch()`. Use when making N-related changes that should trigger one `LaneGraph` rebuild.

**Key methods**:

- `find_nearest(pos, radius) -> RoadNode`
- `get_or_create(pos, is_waypoint=false) -> RoadNode` — returns existing node within snap radius, else creates new
- `get_or_create_waypoint(pos) -> RoadNode`
- `register_segment(seg)` / `unregister_segment(seg)`
- `segment_by_uid(uid)` / `node_by_id(id)`

### `RoadNode` — `scripts/core/road_node.gd`

- `id: int`, `position: Vector3`
- `segment_ends: Array[Dictionary]` — each entry: `{ "segment": RoadSegment, "is_start": bool }`
- Flags: `is_entry`, `is_exit`, `is_waypoint`, `forced_junction`
- `is_pass_through() -> bool` — true if no turn happens here (pure waypoint)
- `add_segment_end(seg, is_start)`

### `RoadSegment` — `scripts/core/road_segment.gd`

- `uid: int`, `road_type: RoadType`, `curve: Curve3D`
- `start_node: RoadNode`, `end_node: RoadNode`
- `length()` → `curve.get_baked_length()`
- `rebuild_mesh()` — rebuilds slab via `RoadMesh.build_slab`
- `reverse()` — flips curve direction and node assignments
- `set_preview_validity(valid)`, `set_hovered(on)` — visual state

Long roads are split into multiple `RoadSegment`s at waypoints (every 30 lane-widths). Sliced via `CurveMath.slice`.

### `RoadType` — `scripts/core/road_type.gd`

- `id: String`, `display_name: String`, `lane_layout_string: String`
- `lane_width: float` (default 3.2m), `speed_limit_kmh: float`
- `total_width() -> float`, `lane_count() -> int`

---

### Junction interaction calculation (incremental rebuild)

`JunctionInteractionDetector` classifies existing graph nodes and explicit proposed endpoint attachments without mutating topology. It uses independent-approach direction deviation (15°) only for independent connections, not ordinary waypoints in the same continuous road.

`RoadGeometricInteractionDetector` is a read-only geometric candidate layer. Its first gate (`detect_centerline_interactions`) detects projected intersections between a candidate centreline and supplied existing `RoadSegment` curves. Coarse baked chords locate candidate intervals only; accepted crossings are refined against the original cubic curves using `CurveMath`. Each candidate retains both 3D curve points, arc-length stations, Bezier span/parameter, residual, vertical separation and the existing segment reference/UID. The existing 5.0 m vertical-clearance policy classifies grade-separated projected crossings as non-junction candidates. Physical footprint overlap and existing-junction entry are separate later gates and are not handled by this first method.

## 3. Lane Graph

### `LaneGraph` (autoload) — `scripts/sim/lane_graph.gd`

Rebuilds all lanes and arcs whenever `RoadGraph.graph_changed` fires.

**State**: `lanes: Array[Lane]`, `arcs: Array[LaneArc]`.

### `Lane` — `scripts/sim/lane.gd`

Single drivable lane along a segment.

- `from_node`, `to_node`, `direction` (`"F"`/`"B"`), `curve: Curve3D` (offset from centerline), `length`, `segment`.
- **Trim rule**: lanes are trimmed at junctions using an angle-based formula (max 5.0× lane width), so sharp turns don't produce overlapping lane geometry.

### `LaneArc` — `scripts/sim/lane_arc.gd`

Directed connection from one lane to another across a junction or pass-through.

- `from_lane`, `to_lane`, `curve: Curve3D` (Bezier), `length`
- `enabled: bool` — only enabled arcs are routable
- `conflicting_arcs: Array[LaneArc]` — junction reservation system

---

## 4. Junction Arc Algorithm

`LaneArcAlgorithm` (`scripts/sim/lane_arc_algorithm.gd`) decides which lane-to-lane connections exist at each junction. Wrapped by `LaneArcBuilder` (`scripts/sim/lane_arc_builder.gd`).

### Three phases

**Phase 1 — Promise matrix.** For every (in-lane, out-lane) pair, initialize a promise value.

- U-turn (same segment, opposite directions): `-1` (forbidden).
- Soft-forbid (e.g. angle exceeds max): `-2` (forbidden unless surplus forces it).

**Phase 2 — Iterative commits based on surplus.** Count out-lanes-per-in-lane and in-lanes-per-out-lane. Commit arcs in order of scarcity — lanes with fewer alternatives get priority.

**Phase 3 — Clockwise exit ordering.** Exits around the junction ordered clockwise. In-lanes spread across out-lanes to minimize crossing and produce natural connections. Specific lane indices assigned.

### Pass-throughs

Pass-throughs are **not** hardcoded to 1-to-1 matching. The algorithm handles them based on lane counts.

### Overrides

Only algorithm-produced arcs are enabled. All other possible pairs exist as **disabled** arcs, available for manual toggle via `JunctionEditor`. Overrides tracked in `ArcOverrides` (`scripts/sim/arc_overrides.gd`) per node.

---

## 5. Routing

### `LanePathfinder` — `scripts/sim/lane_pathfinder.gd`

A\* search on the lane graph.

- Cost: travel time + lane-change penalty.
- Output: `Array[PathStep]` — the sequence a vehicle follows.

---

## 6. Simulation

### `VehicleManager` — `scripts/sim/vehicle_manager.gd`

Owns all vehicles and per-step simulation.

- Spawns from `VehicleOrder` (TODO: locate definition) and `DemandMatrix`.
- Occupancy: leader/follower lookup per lane and per arc.
- IDM car-following.
- MOBIL lane changes.
- Junction arc reservations: entering vehicle reserves conflicting arcs.

### `Vehicle` — `scripts/sim/vehicle.gd`

- `path: Array[PathStep]`, `speed: float`, `step_index: int`.
- Moves kinematically along the current step's curve. **No physics bodies.**

### `PathStep` — `scripts/sim/path_step.gd`

Represents one traversal unit (lane or arc) along a vehicle's path.

---

## 7. Build Tools

### `RoadBuilder` — `scripts/build/road_builder.gd`

Main road placement tool.

**Modes** (`enum Mode`): `POINTER`, `ROAD`, `DEMOLISH`, `REVERSE`, `UPDATE`, `MOVE`.

**Build stages** (`enum BuildStage`): `NONE`, `STRAIGHT_END`, `CURVE_MID`, `CURVE_END`, `SCURVE_MID1`, `SCURVE_MID2`, `SCURVE_END`.

**Shape flow** (from `settings.road_shape`):
- `STRAIGHT`: click start → click end → commit.
- `CURVE`: click start → click mid (control point) → click end → commit.
- `S_CURVE`: click start → click control1 → click control2 → click end → commit.

**Move It Tool (`Mode.MOVE`)**:
- Selects nodes or segments. Renders green node spheres and cyan handle spheres (connected by lines).
- **Node Dragging**: Translates the node position. Connected `Curve3D` start/end points update. Handles translate automatically.
- **Handle Dragging**: Rotates the handle around the node. Magnitude is preserved. `Alt` mirrors the rotation to the adjacent segment.
- **Segment Bowing**: Adds a perpendicular offset to both handles, creating a U-shape.
- **Validation**: On release, checks against other segments. Reverts if overlapping.
- **Straight Roads**: Synthesizes handles at `dist / 3.0` to allow dragging straight roads into curves.

### `SnapResolver` — `scripts/build/snap_resolver.gd`

Resolves raw cursor hit to a snapped position + metadata.

**Priority chain** (`resolve_position`): node snap → lane snap → segment snap → guide snap → free.

**Returns**: `{ point: Vector3, kind: String, t_segment: Variant, guide_dir: Variant }`.

`resolve_direction` handles angular snapping (config in `BuildSettings`).

### `JunctionEditor` — `scripts/build/junction_editor.gd`

- Shift-click a pass-through to promote it.
- Drag entry/exit dots to toggle lane arcs.
- Panel with "Clear all" and "Reset to default".

### `MarkerEditor` — `scripts/build/marker_editor.gd`

Places entry/exit markers on nodes.

---

## 8. Mesh Generation

### `RoadMesh` — `scripts/core/road_mesh.gd`

- `build_slab(curve, road_type, inset_start, inset_end) -> ArrayMesh`.
- Samples curve every 0.5 m, extrudes to lane width.
- `VISUAL_INSET` shrinks mesh from segment ends to avoid overlapping junction meshes.

### `JunctionMesh` — `scripts/core/junction_mesh.gd`

Generates the intersection polygon where segments meet.

### `TransitionMesh` — `scripts/sim/transition_mesh.gd`

TODO — purpose unclear from filename alone; fill in when touched.

---

## 9. Curve Math & Geometry

### `CurveMath` — `scripts/core/curve_math.gd`

- `get_arc_length(curve: Curve3D) -> float` — Numerically integrates the 3D speed of each cubic span; this is the calculation-geometry length and is distinct from the baked-polyline length.
- `distance_to_parameter(curve: Curve3D, distance: float) -> Dictionary` and `parameter_to_distance(...) -> float` — Map between true 3D arc length and a span-local Bezier parameter.
- `sample_at_distance(curve: Curve3D, distance: float) -> Dictionary` — Evaluates the exact cubic position and derivative at an arc-length distance.
- `slice(curve: Curve3D, start_dist: float, end_dist: float) -> Curve3D` — Uses exact De Casteljau subdivision on every intersected cubic span. A slice crossing source control points remains multi-span; it is not refitted as one new cubic. Distances are true 3D arc lengths, not `Curve3D.get_baked_length()` offsets. Road-building call sites must use `CurveMath.get_arc_length()` and derive split nodes from the exact sliced endpoints.

**Pitfall**: `Curve3D.add_point(pos)` with no handle args produces a **polyline** (0 handles = straight line to neighbors). For curves, pass handles: `add_point(pos, in_handle, out_handle)`. See `docs/pitfalls.md`.

**Quadratic-as-cubic**: to represent a quadratic Bezier `P0, C, P2` as a cubic:

- `out_handle(P0) = 2/3 * (C - P0)`
- `in_handle(P2) = 2/3 * (C - P2)`

### `VirtualRoadPath` — `scripts/core/virtual_road_path.gd`

- `build(first_segment, from_is_start, max_segments)` — Creates a read-only virtual path beginning at a selected physical segment endpoint and follows away from it through compatible ordinary degree-two waypoints.
- `sample_at_distance(distance)` — Samples exact source geometry using true 3D arc length; returns position, path-oriented tangent, owning segment, native segment distance, cubic span index, and Bezier parameter. It labels the source Bezier derivative explicitly as `source_parameter_derivative` (it is not a derivative with respect to the whole path station).
- Chain eligibility is independent of `RoadNode.is_pass_through()`'s angle threshold. A normal waypoint can preserve a sharp same-road bend; topology flags, endpoint registration/physical alignment, and direction-normalized road-profile compatibility determine whether chaining continues.
- Reversed source segments are evaluated in virtual travel direction. `native_lateral_offset_sign` indicates whether a later offset evaluator must invert the path-relative lateral offset.
- This class never mutates nodes, segments, curves, or graph membership. A built instance is a snapshot and must be rebuilt after source geometry/topology edits. It is calculation geometry only; rendered `Curve3D`/mesh representations remain unchanged.

### `BoundedGeometryIntersections` — `scripts/core/bounded_geometry_intersections.gd`

- `intersect_bounded_lines(line_a, line_b, search_center, max_search_radius_m, options)` — Solves a projected XZ intersection between two finite line/tangent paths. Each line dictionary supplies `origin: Vector3`, `direction: Vector3`, and signed `min_station_m`/`max_station_m` bounds. Stations are horizontal metres along the normalized XZ direction; the direction's Y-to-horizontal ratio preserves grade.
- A projected intersection retains the independently evaluated 3D point on each path, horizontal residual, both stations, vertical separation, and elevation-compatibility diagnostic. Finite station bounds and the junction search radius are enforced; remote results are rejected, never clipped back into the junction.
- Parallel/collinear paths have no unique intersection. `closest_bounded_line_pair(...)` returns two separate bounded points and their horizontal separation. For the continuum of equally close points between parallel paths, the pair nearest the search centre is selected deterministically.
- Actual intersections and closest-pair fallbacks have distinct `candidate_type` and `is_actual_intersection` values.
- `intersect_bounded_offset_curve_with_line(curve, span_index, lateral_offset_m, tangent_path, search_center, max_search_radius_m, curve_t_min, curve_t_max, options)` intersects one mathematical offset Bezier span with a finite tangent path. It evaluates the source span through `OffsetCurveGeometry`, not the rendered lane polyline.
- Offset/tangent roots are found over a bounded parameter interval using coarse samples plus numerical refinement. Sign-changing roots are refined directly; stationary-point refinement detects even-multiplicity tangencies. A separate 0.1-micrometre tangency tolerance coalesces a nominal double root that Vector3/Curve3D single-precision quantization can represent as a microscopic pair of crossings, while larger stationary excursions still split into two distinct roots.
- Accepted records retain source span/parameter, lateral offset, tangent station, curve/tangent 3D positions, horizontal residual, search-centre distance, and vertical-separation diagnostics. Curve parameter bounds, finite tangent stations, residual tolerance and junction search radius are enforced.
- A coincident curve/tangent interval is reported separately from isolated roots. Strict root/sample tolerances detect ordinary sampled/end-point roots; a separate `tangent_contact_tolerance_m` of 0.1 micrometre handles coordinate quantization at stationary double roots. The looser residual tolerance only validates refined candidates and must not turn sub-millimetre near misses into intersections. The API currently handles one source cubic span per call; callers can enumerate compatible spans of a `VirtualRoadPath`. This remains calculation-only and is not connected to lane generation or junction placement.
- `intersect_bounded_offset_curves(curve_a, span_index_a, lateral_offset_a_m, curve_b, span_index_b, lateral_offset_b_m, search_center, max_search_radius_m, curve_a_t_min, curve_a_t_max, curve_b_t_min, curve_b_t_max, options)` intersects two mathematical offset functions, each representing one cubic `Curve3D` span. It evaluates both through `OffsetCurveGeometry`; it does not use render-polyline samples as authoritative geometry.
- Curve/curve candidate generation uses configurable bounded uniform sampling (96 samples by default, capped at 256), expanded chord bounding boxes, and finite chord closest-pair seeds. Each candidate is refined inside a local parameter window padded by 0.25 sample steps by default; this prevents two nearby roots from being trapped in one broad minimization interval. Finite chord crossings are tagged and retained as root seeds even at shallow crossing angles. Non-crossing tangency/nearly-parallel candidates use a bounded nested distance minimizer and a stricter contact tolerance because the Newton system is ill-conditioned there.
- The result retains all isolated roots ordered by curve A parameter. Each record preserves both source span indices, Bezier parameters, lateral offsets, separate 3D positions, XZ midpoint/residual, junction-centre distance, and vertical separation/elevation compatibility. De-duplication checks both the point and both parameters.
- Shared projected intervals are returned as `coincident_or_overlapping_interval`, not as arbitrary isolated samples. Their source parameter interval, minimum separation, nearest search-centre distance, and vertical separation range are retained; grade-separated or mixed-elevation coincidence is therefore distinguishable from an at-grade overlap.
- Parameter bounds and the search radius are enforced. No closest-pair fallback is fabricated by this method; bounded curve/curve and curve/tangent closest pairs are Step 5D. The method is one cubic span per side per call; virtual-path span enumeration/aggregation is not yet part of the solver. This is calculation-only and has no live road/junction integration.

### Bounded offset-curve closest-pair calculation — Step 5D1

- `BoundedGeometryIntersections.closest_bounded_offset_curve_pair(...)` first delegates to `intersect_bounded_offset_curves(...)`. If a bounded projected intersection exists, it returns the intersection nearest the search centre as an actual zero-horizontal-separation pair; it never relabels an intersection as a proximity fallback.
- If there is no isolated intersection, it samples a bounded two-parameter grid over the two source cubic spans. Both points of a candidate pair must lie inside the horizontal search disk. The grid is used to identify disconnected local-minimum basins, not as the final geometric answer.
- Connected local-minimum grid cells are grouped. This treats a continuum of equal minima on parallel/coincident spans as one basin; a deterministic representative nearest the search centre is chosen. Each disconnected basin is refined independently using bounded alternating one-dimensional golden-section minimization.
- The result returns the global selected pair and the retained local-minimum candidates. Horizontal separation and vertical separation are independent; grade-separated closest pairs remain identifiable. Coincident projected intervals are labelled separately from ordinary separated closest pairs.
- Initial implementation operates on one source cubic span per side. `closest_bounded_offset_curve_pair` does not yet enumerate `VirtualRoadPath` spans. Step 5D1 passed the user's Godot 4.7.2 test suite. This is calculation-only; no live road, junction, lane, placement, snapping or rendering integration is included.


### Bounded offset-curve/tangent closest-pair calculation — Step 5D2

- `BoundedGeometryIntersections.closest_bounded_offset_curve_line_pair(curve, span_index, lateral_offset_m, tangent_path, search_center, max_search_radius_m, curve_t_min, curve_t_max, options)` finds a bounded closest pair between one mathematical offset Bezier span and one finite tangent path. It evaluates the offset using `OffsetCurveGeometry`, never the rendered lane polyline.
- The tangent path uses the Step 5A dictionary contract: `origin: Vector3`, `direction: Vector3`, and signed `min_station_m`/`max_station_m`. The normalized XZ direction defines horizontal station; the direction's Y-to-horizontal ratio preserves tangent grade. Each curve point is projected analytically onto the XZ tangent and clamped to the finite station interval.
- The method first delegates validation and exact intersection detection to `intersect_bounded_offset_curve_with_line(...)`. A bounded intersection remains an actual intersection (`status = closest_pair_at_intersection`, `is_actual_intersection = true`); it is not reclassified as an ordinary closest-approach fallback. When multiple intersections qualify, the representative nearest the search centre is selected, with residual as the tie-break.
- With no isolated intersection, the method samples the caller's bounded curve-parameter interval (48 subdivisions by default; configurable from 8 to 192), identifies local-minimum samples, groups adjacent minima into connected basins, and refines each basin independently with bounded one-dimensional golden-section minimization. The result includes all retained local minima and sample/basin diagnostics.
- Strictly straight, parallel offset spans with a finite shared longitudinal interval are handled analytically. The search centre is projected onto that interval and a monotonic station-to-parameter mapping is inverted to obtain a deterministic representative. Step 5B's explicit coincident-overlap station interval is handled similarly. Reversed curve direction is supported.
- Both the curve position and projected tangent position must lie inside the horizontal search disk. Curve-parameter bounds and finite tangent station bounds are enforced. Horizontal and vertical separation are separate outputs. `is_grade_separated` uses `vertical_tolerance_m` (default 5.0 m), and a separation greater than or equal to the threshold is grade-separated; XZ-coincident paths can therefore be grade-separated.
- Result statuses distinguish `closest_pair_at_intersection`, `closest_pair`, `closest_pair_on_coincident_interval`, and no-pair outcomes. Ordinary separated parallel continua use `relationship = parallel_or_near_parallel`; projected overlap uses `relationship = coincident_interval`. The returned pair retains `t`, tangent station, both 3D positions, midpoint, horizontal/vertical separation, elevation compatibility, and local-minimum records.
- The API evaluates one source cubic span per call. It does not enumerate or aggregate `VirtualRoadPath` spans. Step 5D2 passed the user's Godot 4.7.2 headless test suite. This is calculation-only; no live road, junction, lane, placement, snapping, or rendering integration is included.


### `RoadOps` — `scripts/core/road_ops.gd`

- `find_segment_under_point(pos) -> Variant` — cursor hit test. Projects to `Curve3D` via `_get_closest_point_on_curve`.
- `find_nearest_segment(pos, radius) -> Variant` — projects to `Curve3D`.
- `is_placement_valid(...) -> bool` — samples curve segments every 5m for collision checks against the new road.

**Curve-aware projection**: `_get_closest_point_on_curve()` does a two-pass search (16 coarse samples + binary refinement) to find the exact bake distance and point on a `Curve3D`.

**Known limitation**: `find_segment_under_point`, `find_nearest_segment`, `find_crossings` project to the **chord** between segment endpoints. Correct for straight segments; wrong for curved segments. Phase 2/4 fixes. `find_lane_under_point` is already curve-aware via `_project_to_curve_xz`.

---

## 10. UI

### `MainToolbar` — `scripts/ui/main_toolbar.gd`

- Tool selection (POINTER/ROAD/DEMOLISH/REVERSE/UPDATE).
- Road type dropdown (from `RoadBuilder.ROAD_TYPE_DEFS`).
- Road shape dropdown (Straight / Curve / S-Curve) — sub-menu.
- Snapping toggle.
- Level data toggle.

### `RoadTypeMenu` — `scripts/ui/road_type_menu.gd`

Menu for road-type selection.

### `HUD` — `scripts/ui/hud.gd`

In-game HUD overlay.

### `LevelDataPanel` — `scripts/ui/level_data_panel.gd`

Level metadata display (budget, time, demand matrix).

---

## 11. Saved Format
Levels are saved as JSON in `user://levels/`.
**Format Version**: 2
- `version`, `bounds`, `budget`, `time_limit`
- `blockers`, `fixed_roads`, `props`
- `demand matrix`, `vehicle_order`
- `nodes`: `[position, is_waypoint, is_entry, is_exit, demand]`
- `segments`: `[road_type, start_node, end_node, curve_data]`
  - `curve_data`: Array of `{ pos, in, out }` for each control point, preserving exact Bézier geometry.
- Arc overrides via `ArcOverrides`, serialized alongside.

## Appendix: Data Flow

1. **Build**: `RoadBuilder` → `RoadGraph` (`get_or_create`, `register_segment`) → `graph_changed`
2. **Lane rebuild**: `LaneGraph` catches `graph_changed` → rebuilds `lanes` / `arcs` via `LaneBuilder` + `LaneArcBuilder`
3. **Routing**: `LanePathfinder` A\* over `LaneGraph.arcs`
4. **Simulation**: `VehicleManager` iterates vehicles, uses `PathStep`s, checks occupancy, updates positions
5. **Render**: `RoadSegment.rebuild_mesh()` + `JunctionRenderer` on graph change


## Junction interaction geometry — physical footprint candidates

The read-only geometric interaction detector has a separate physical-footprint gate in addition to centreline crossing detection. Proposed and existing road footprints are generated by the shared `RoadSegment.build_footprint_xz()` helper, which is also used by the segment spatial cache. Candidate footprint polygons are intersected in XZ, then the resulting overlap regions are sampled against both roads' baked centreline heights. The detector reports same-level, grade-separated, or mixed-elevation overlap candidates without changing road topology or placement validity. Its provisional minimum overlap area is 0.25 m², area/perimeter effective-thickness threshold is 0.05 m, and vertical clearance threshold is 5.0 m.


## Junction lane-pair candidate consolidation — Step 6C

`JunctionLaneCandidateConsolidator` consumes the flattened candidate set from `JunctionLanePairGeometryEvaluator`. It validates candidate identity, incoming/outgoing lane and approach provenance, source geometry references, finite 3D positions, bounded search-radius membership, separation metrics, candidate-kind flags, and elevation classification.

Accepted candidates remain lane-pair-specific. The consolidator groups them by the ordered physical approach pair (`incoming_approach_id => outgoing_approach_id`) and retains the contributing lane-pair IDs and candidate IDs. It deliberately does **not** spatially merge candidates from different lane pairs: different lane movements and repeated path visits can occupy the same or nearby XZ coordinates while still representing distinct geometric records. Duplicate candidate IDs are reported as rejected input rather than silently merged.

Grade-separated projected intersections and coincident intervals are retained in the validated diagnostic set, but classified separately from elevation-compatible candidates. The default vertical tolerance is 5.0 m, matching `BoundedGeometryIntersections`; callers that override the Step 5/6B tolerance must pass the same `vertical_tolerance_m` to the consolidator. This class is read-only and does not select boundary stations, calculate setback, construct connectors, or mutate road data.


## Junction boundary reference selection — Step 7A

`JunctionBoundaryCandidateSelector` consumes the Step 6A approach descriptors and Step 6C consolidated candidate result. For each candidate it treats the incoming and outgoing side points independently, verifies their lane/approach provenance, and projects each point onto the centreline of its own source approach. Offset-curve candidates are projected onto their original centreline Bezier span and mapped into the approach's continuous virtual-path station; finite port-tangent candidates are projected onto the centreline outward tangent, producing negative stations inside the junction.

The selector then applies the rebuild plan's per-approach rule. If any elevation-compatible candidate side lies in the physical port segment interval `[0, segment_length]`, it selects the one with the greatest positive station. If none lies inside, it selects the candidate with the smallest longitudinal distance to that interval; perpendicular/lateral residual breaks ties. Actual intersections, coincident intervals, and closest approaches retain their original kinds and provenance. Grade-separated candidates are retained in diagnostics but are not eligible boundary references.

The result includes each candidate's original position, projected centreline position, path station, signed lateral residual, vertical residual, perpendicular residual, source references, and the selected reference per approach. This is a read-only calculation. Step 7A does not apply the setback, make a boundary cross-section, create a patch, or modify any road or graph data.

## Junction boundary setback placement — Step 7B-A

`JunctionBoundarySetbackPlacer.place(selection_result, enumeration_result, options)` consumes the read-only Step 7A reference selection together with the matching Step 6A approach descriptors. The default setback is 2.0 m and can be overridden with `options.setback_distance_m`. For each selected approach it computes `boundary_station_m = reference_station_m + setback_distance_m`, preserving the outward-positive station convention.

A negative resulting station is evaluated on the finite inward continuation from the physical port using the approach's outward tangent. A non-negative station is sampled from the original `VirtualRoadPath` using true 3D arc length. This allows a setback to cross one or more compatible ordinary waypoints without straightening or materializing those segments. The result retains the sampled centreline position, path-oriented tangent, owning segment/span/parameter, boundary station, path-entry index, crossed-waypoint count, remaining chain length, remaining physical-segment length, road width, and lane count.

The API validates that Step 7A and Step 6A refer to the same node, physical approach, endpoint orientation, path origin, tangent, and path-length snapshot. It returns explicit per-approach placed, missing-reference, or rejected records and is strictly read-only. The follow-up local constraint validator is Step 7B-B1; paired adjacent-junction boundary clearance is Step 7B-B2. The placer itself does not construct final lane/road cross-sections, draw overlays, build a junction patch, or mutate road topology.


## Junction boundary setback constraints — Step 7B-B1

`JunctionBoundarySetbackConstraintValidator.validate(placement_result, options)` is a separate read-only pass over `JunctionBoundarySetbackPlacer.place(...)`. The caller must provide finite `maximum_junction_extent_m` (strictly positive) and `minimum_remaining_road_length_m` (non-negative) values. No production defaults are encoded because the rebuild plan leaves these policy thresholds to be selected and validated.

The maximum extent is measured as `abs(boundary_station_m)` from the physical port; this caps both outward road consumption and a negative boundary station on the finite inward tangent. Minimum remaining road length is checked against `remaining_path_length_m`, the true 3D arc-length distance from the accepted boundary station to the end of the continuous `VirtualRoadPath`. Each approach receives independent constraint checks and explicit failures. Unplaced approaches remain `not_evaluated`, and the source placement records are not mutated.

B1 does **not** claim to validate the usable corridor between two adjacent junction boundaries. That requires the paired placement result from the far junction and is reserved for Step 7B-B2. The B1 result therefore marks adjacent-junction separation as `not_evaluated` and `ready_for_cross_section` as false.


## Step 7B-B2 — Adjacent-junction boundary clearance

`JunctionAdjacentBoundaryClearanceValidator.validate_pair(placement_a, enumeration_a, placement_b, enumeration_b, options)` is a read-only paired check. Each placement snapshot must correspond to the Step 6A enumeration snapshot from the same junction. Both junction nodes must be distinct and the paired approach paths must terminate at the opposite junction node.

A shared chain is accepted only when the two `VirtualRoadPath` snapshots contain the identical source `RoadSegment` object references in exact reverse order, with opposite traversal flags, equal source segment lengths, and mirrored cumulative stations. This preserves ordinary waypoint-split chains and prevents spatially coincident but unrelated roads from being paired. Multiple parallel chains between the same junctions remain separate matches.

The required caller option `minimum_adjacent_junction_clearance_m` is finite and non-negative; no project-wide default is selected. For shared path length `L` and outward boundary stations `s_A`/`s_B`, consumed physical chain length is `clamp(s, 0, L)` per side. Negative stations lie on the finite inward tangent inside the junction and therefore consume zero of the physical road chain. The signed raw usable length is `L - max(0, s_A) - max(0, s_B)`. Negative values indicate overlapping proposed boundaries and are always rejected, even when the overlap is smaller than the 1 cm minimum-comparison tolerance; the result reports the overlap independently from the clamped non-negative usable length. Exactly touching boundaries can pass only when the caller requests zero minimum clearance.

The validator rechecks node/approach identities, path chain continuity, reverse source order, boundary station bounds, finite boundary positions, and the Step 7B-A remaining-path metrics. Missing boundary placements remain not evaluated. It reports exact pair provenance, source segment UIDs, shared chain length, both station values, consumed lengths, usable gap, overlap, and acceptance against the required threshold. `ready_for_cross_section` remains false because B2 alone is not sufficient to authorize Step 7C. No road graph, curve, waypoint, connector, or mesh is modified.


## Step 7C — Boundary cross-section calculation

`JunctionBoundaryCrossSectionBuilder.build(placement_result, enumeration_result, local_constraint_result, adjacent_clearance_results, options)` turns an accepted Step 7B boundary station into read-only road/lane cross-section coordinates. The input snapshots must refer to the same node and approach identities. Every placed approach must have an accepted Step 7B-B1 local-constraint record. The caller must provide the full Step 7B-B2 adjacent-junction result set and set `options.adjacent_pair_scan_complete = true`; an applicable B2 rejection or not-evaluated result blocks that approach. An empty B2 array is only valid when the caller has completed the scan and found no adjacent-junction pair to check.

For `boundary_station_m >= 0`, the builder resamples `VirtualRoadPath.sample_at_distance()` at true 3D arc length. For a negative station it evaluates `physical_port + outward_tangent * boundary_station_m` on the finite inward tangent. Such a tangent-extension point has no native curve station or virtual-path entry; its metadata remains explicitly outside the source curve. The builder checks the virtual path's current segment lengths, cumulative intervals and node continuity, then rebuilds a fresh live `VirtualRoadPath` from the physical port and compares its segment order, traversal directions, stop node and stop reason with the enumerated snapshot. The sampled position/tangent and Bezier metadata must still match the placement result. For every lane, every path-entry record is checked against the source segment/curve/UID, traversal direction, native source lane index and direction, path direction, lateral offset/sign, cumulative path stations, segment length and Bezier span count; stale downstream profile or lane mappings are rejected even when the boundary itself lies on the first segment.

Let `T` be the normalized 3D path tangent and `T_h = normalize((T.x, 0, T.z))`. The horizontal path-right vector is `R = T_h × UP`; path-left is `-R`. The cross-section up axis is `U = R × T`, and the returned right-handed `Basis` uses `(R, U, -T)` as its axes. Road edges are `centerline ± R * road_width/2`. For each lane, the builder uses its boundary-segment native source lane index, `RoadType.lane_right_offset()`, and the reversed-traversal sign to obtain the path-oriented lateral offset. Lane centre and edge positions are offset along `R`; their Y coordinate remains the centreline elevation. Grade percent and angle are reported independently. This model deliberately has no banking, shoulder, curb or mesh representation.

Lane-index mappings and contiguous left-to-right lane edge intervals must cover the complete road width without gaps or overlaps. The result preserves lane/approach/segment identities, source Bezier span/parameter, path station, local grade, ordered lateral edges, and an orientation basis. It is calculation-only, sets `ready_for_patch = false`, and does not mutate topology or rendering. Step 7D will add visual diagnostics; final patch/perimeter materialization remains later.


## Step 7D-A — Boundary diagnostic renderer

`JunctionBoundaryDebugVisualizer` (`scripts/core/junction_boundary_debug_visualizer.gd`) is a read-only consumer of Step 7C cross-section results and optional matching Step 7A selection, Step 7B-A placement, and Step 6C consolidation results. It builds a colour-vertex `ImmediateMesh` line surface. The overlay draws road cross-section edges, lane edge/centre ticks, local tangent and horizontal cross-section orientation arrows, a signed up/down grade indicator, eligible candidate-side points and their projected centreline points, selected references and physical ports, setback/boundary markers, rejected candidate/side markers with rejection diagnostics, grade-separated candidate pairs, and rejected/not-evaluated approach ports. Numeric reference stations, setback distances, final boundary stations, cross-section grades and rejection reasons are returned by `get_debug_summary()` and printed by the main-scene F12 toggle. The port-to-reference guide and reference-to-boundary arrow are straight visual chords, not exact samples along a curved path. It exposes `set_category_enabled()` / `get_category_visibility()` for six diagnostic categories and rebuilds camera-facing ribbons after camera orbit; the synthetic demo adds an independent road/grid/navigation context without mutating the live graph.

The main scene creates the visualizer and exposes `set_junction_boundary_debug_results(...)` / `clear_junction_boundary_debug_results()`. It validates read-only snapshots and rejects stale or duplicated approach identities. F12 toggles visibility only after a snapshot is loaded. `scenes/test_junction_boundary_debug_visualizer.tscn` supplies synthetic sloped and rejected sample records for an editor visual check. This increment does not calculate the Step 6–7 pipeline automatically; callers must supply completed result dictionaries. Step 7D-B will add the real graph-wide diagnostic orchestration and explicit B1/B2 settings. No policy defaults are introduced, and no road graph, source curve, junction mesh, or lane connector is mutated.


### Step 7D-A2 interactive diagnostic viewport refinement

The synthetic diagnostic scene adds a visibly contrasted asphalt road/lane context, coordinate grid and axes, road/lane labels, and a BBCode colour legend. Its keyboard camera bindings mirror the original OrbitCamera: W/A/S/D camera-relative movement, Q/E yaw, R/F pitch, and T/G zoom; wheel zoom and middle-mouse pan are also preserved. Ctrl/Shift/Alt suppress keyboard camera movement. Right-drag orbit, Shift+right-drag pan, Home reset, and V near-top-down are demo-only conveniences. F1-F9 toggle layers/categories while 1-9 remain free for main-game road-type shortcuts. The renderer reports stored and visible low-level stroke counts by category. These counts describe ribbon segments, not unique geometry objects: crosses/arrows use several strokes and some strokes overlap at a common marker. The demo remains synthetic and read-only; it is not connected to the live graph-wide Step 6–7 analysis pipeline.


## Step 7D-B — live graph-wide boundary diagnostics

`JunctionBoundaryLiveDiagnosticPipeline` (`scripts/core/junction_boundary_live_diagnostic_pipeline.gd`) is a synchronous, read-only orchestrator over a caller-supplied snapshot of `RoadGraph.nodes`. It sorts nodes deterministically, ignores valid non-junctions, records invalid/indeterminate nodes, and runs the completed Step 6A → 6B-B → 6C → 7A → 7B-A → 7B-B1 → 7B-B2 → 7C stages for every valid junction. Geometry evaluation uses the junction's logical `RoadNode.position` as the search-disk centre. The search radius, tangent extension, maximum junction extent, minimum remaining road length, and minimum adjacent-junction clearance are required caller-supplied options; no project-wide defaults are assigned. The existing setback and grade thresholds remain configurable with their established 2 m and 5 m defaults.

Adjacent-junction pairs are considered only when one junction's virtual approach terminates at the other. The existing B2 validator still performs the authoritative exact reverse-source-chain match. If an endpoint classification is indeterminate, or a detected adjacent junction fails an earlier stage, the affected successful junction is marked not evaluated rather than treating the missing pair as a completed scan. Only nodes with valid Step 7C results are passed to the renderer, with matching Step 7A, 7B-A, and 6C snapshots. The result exposes per-stage errors and counts, is marked read-only, and never sets `ready_for_patch`. Status distinguishes `no_junctions` (a clean scan), `classification_incomplete` (one or more unresolved node enumerations), `analysis_failed` (all detected junctions failed later stages), `partially_analyzed` (some junctions succeeded and some failed), and `complete`. A malformed forced-junction record must not be misreported as `no_junctions`.

The main scene exposes the required settings on the `Main` node in the Inspector. **F3** runs the live graph analysis once and injects the result; **F12** toggles the already-loaded overlay. The pipeline is not run per frame and does not modify graph nodes, segment connections, Curve3D resources, RoadSegment meshes, JunctionMesh, or lane connectors. New focused test: `scripts/tests/junction_boundary_live_diagnostic_pipeline_test.gd`. Synthetic tests do not replace the required F3/editor inspection on a representative real saved level.


## Step 7D-B live diagnostics and visual framing

The live diagnostic pipeline is invoked manually from Main. After successfully injecting matching Step 7C/7A/7B-A/6C read-only snapshots, Main asks the visualizer for a world-space bounds box and calls `OrbitCamera.focus_on_bounds()` to fit all stored strokes. F4 repeats the fit after manual camera movement; F12 only toggles visibility. The OrbitCamera preserves its current yaw and pitch while moving its pivot and distance.

The visualizer lifts copied stroke endpoints by 0.18 m along world-up, uses an elevated material render priority, and keeps depth testing enabled. This is a rendering-only offset to reduce z-fighting with junction patches; no source coordinates are changed. Since the ribbon mesh is camera-facing, the visualizer monitors the active camera transform and rebuilds ribbons after meaningful camera movement. `get_debug_bounds()` covers all stored categories, not only currently visible categories.

Step 7C consumes one-sided B2 reverse-path rejection diagnostics by reading `candidate_reverse_approach_ids` when the current side's direct approach ID is empty. Each candidate reverse ID is matched against the local placement set and receives a local rejection. An empty local candidate list is a valid indication that only the opposite side is implicated. Missing metadata, malformed IDs, unknown local approach IDs, or non-rejected one-sided pair states remain fail-closed validation errors.
