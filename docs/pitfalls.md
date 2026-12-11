# Pitfalls

Known traps. Read this before touching a subsystem. Add an entry whenever a bug takes more than ~15 minutes to diagnose, or when a subtlety bites us that a future reader would fall into again.

## Format

```
## <area> — <one-line symptom>
**Cause:** <one-line root cause>
**Fix:** <what we did / should do>
**Detected in:** Phase N/M (or "pre-existing")
**Files:** <affected files>
**Status:** fixed / open / workaround-only
```

---

## Curve3D — Curved road renders with chamfered corners

**Cause:** `Curve3D.add_point(pos)` without handle args gives each point zero in/out handles. Zero handles = straight line to neighbors. The 4-point C-curve and 7-point S-curve were polylines, not curves.

**Fix:** Use `add_point(pos, in_handle, out_handle)`. Quadratic Bezier `P0 → C → P2` as cubic: `out_handle(P0) = 2/3 * (C - P0)`, `in_handle(P2) = 2/3 * (C - P2)`. Cubic `P0 → C1 → C2 → P3`: `out_handle(P0) = C1 - P0`, `in_handle(P3) = C2 - P3`.

**Detected in:** Phase 1/4
**Files:** `scripts/build/road_builder.gd` — `_build_c_curve`, `_build_s_curve`
**Status:** fixed

---

## RoadOps — Curved segment hit detection snaps to chord, not curve

**Cause:** `find_segment_under_point`, `find_nearest_segment`, `find_crossings` project to the **straight chord** between `start_node.position` and `end_node.position`. Curved segments bulge away from the chord — hovering the visible road returns nothing (or a false positive near the chord). `find_lane_under_point` is already curve-aware via `_project_to_curve_xz`; the segment path isn't.

**Fix:** Pending Phase 2/4. Project onto the `Curve3D` via `sample_baked` (or verify `Curve3D.get_closest_offset` handles Y correctly).

**Detected in:** Phase 1/4 diagnosis
**Files:** `scripts/core/road_ops.gd`
**Status:** fixed

---

## RoadBuilder — Splitting a curved segment flattens the curve

**Cause:** `_split_existing_segment` → `_create_chain` → `_create_segment` → `_two_point_curve`. Two-point curves have zero handles, so both halves of the split are straight. `CurveMath.slice` exists and works but isn't called from the splitter — only from `_commit_curve_data` for long-curve waypointing.

**Fix:** Pending Phase 3/4. `_split_existing_segment` should accept a baked distance, call `CurveMath.slice(seg.curve, 0, d)` and `CurveMath.slice(seg.curve, d, total)`, place mid node at `seg.curve.sample_baked(d)` (not the cursor projection), and create two segments with sliced curves.

**Detected in:** Phase 1/4 diagnosis
**Files:** `scripts/build/road_builder.gd` — `_split_existing_segment`
**Status:** fixed

---

## RoadBuilder — S-curve preview degenerates during SCURVE_MID2

**Cause:** `_update()` for `BuildStage.SCURVE_MID2` calls `_build_s_curve(_p_start, _p_mid1, _p_mid2, _p_mid2)` — `_p_mid2` passed as both p2 and p3, giving zero length for the preview's second half.

**Fix:** Pending Phase 4/4. During SCURVE_MID2, either (a) use mouse position as tentative end (`p3`) with the understanding that only the first half is locked, or (b) preview only the first half until mid2 is clicked.

**Detected in:** Phase 1/4 diagnosis
**Files:** `scripts/build/road_builder.gd` — `_update`
**Status:** open (Phase 4/4)

## RoadNode — Tight curves create junctions instead of waypoints
**Cause:** `is_pass_through()` checked the angle between the segment endpoints (the chord), not the actual curve tangents.
**Fix:** Calculate the actual tangent using the Bezier control handles (`get_point_in` / `get_point_out`). For straight roads (which returned zero-length baked tangents), fallback to chord direction.
**Detected in:** Phase 1/4
**Files:** `scripts/core/road_node.gd`
**Status:** fixed

## Curve Math — Waypoint nodes snap to previous nodes on tight curves
**Cause:** `RoadGraph.get_or_create_waypoint()` snaps to existing nodes within 5.0m. On tight curves, the waypoint was closer than 5m to the start point, so the node was placed at the start, leaving the mesh geometry separated from the node.
**Fix:** Added `force_new` parameter to `get_or_create()`. Internal curve waypoints now force a new node at the exact curve position.
**Detected in:** Phase 1/4
**Files:** `scripts/core/road_graph.gd`, `scripts/build/road_builder.gd`
**Status:** fixed

## RoadBuilder — Sharp curves invert the inner mesh
**Cause:** If the radius of curvature is smaller than the half-width of the road, the inner edge of the curve crosses over itself, creating bowtie faces that disappear under backface culling.
**Fix:** Added `_get_min_radius()` to sample curvature. `_validate_preview()` now rejects placements where minimum radius < `half_width + 1.5 * lane_width`.
**Detected in:** Phase 1/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## RoadBuilder — Red preview could still be placed
**Cause:** The radius check was only present in `_validate_preview()`. The actual click handlers (`_click_curve_end`, etc.) called `is_placement_valid` directly and missed the radius check.
**Fix:** Extracted validation into `_is_placement_valid()`, which is now called by both the preview updater and the click handlers.
**Detected in:** Phase 1/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## CurveMath — Slicing must preserve the original cubic geometry
**Cause:** The former `slice()` sampled baked positions and estimated endpoint tangents, then reconstructed a new two-point cubic using a handle length based on the slice distance. Matching endpoint positions and tangent directions does not guarantee that this reconstructed cubic follows the original curve. Mixing baked-polyline offsets with true cubic arc-length distances can also move a split node away from its exact sub-curve endpoint.
**Fix:** `CurveMath.slice()` now maps true 3D arc length to span parameters by numerical integration, then performs exact De Casteljau subdivision on each intersected cubic span. RoadBuilder derives intermediate graph nodes from the exact sliced endpoints. Use `CurveMath.get_arc_length()` for slicing distances; do not pass `Curve3D.get_baked_length()` offsets directly.
**Detected in:** Junction Geometry Rebuild — Step 2
**Files:** `scripts/core/curve_math.gd`, `scripts/build/road_builder.gd`
**Status:** user-verified in Godot 4.7 (headless tests and in-editor checks passed)

## RoadBuilder — Curve spiked ("nipple") when snapped
**Cause:** A handle realignment hack was stretching handles after the curve was built, causing the curve to fold over itself.
**Fix:** `_commit_curve_data` now rebuilds the curve from scratch using the snapped node positions, ensuring handles are calculated from the final anchored points.
**Detected in:** Phase 1/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## RoadBuilder — Waypoint absorption fails on 2-point cubic curves
**Cause:** `_absorb_waypoint` checked `point_count > 2` to detect curves. Our curves are 2-point cubics (2 points + handles), so the check always failed. The absorption fell through to straight-line creation, flattening the curve.
**Fix:** `_segment_has_curve()` now checks handle lengths instead of point count. `_absorb_waypoint` extracts the exact handles and builds a 3-point spline through the absorbed waypoint, preserving tangents before splitting.
**Detected in:** Phase 3/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## Move It — Dragging a node stretches its handles
**Cause:** `Curve3D.get_point_in()` and `get_point_out()` return offsets *relative* to the node position. When the node position was moved, the handles moved with it automatically. The drag code also added the drag delta to the handles, causing them to stretch unnaturally.
**Fix:** Node dragging only updates the point position (`set_point_position`). The handles are left alone, so they naturally translate with the node.
**Detected in:** Phase 4/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## Move It — Segment bowing creates an S-shape instead of a U-shape
**Cause:** The bowing code added a perpendicular offset to the start handle but *subtracted* it from the end handle, causing the tangents to point in opposite directions.
**Fix:** The offset is now added to both handles, creating a smooth U-shaped bow.
**Detected in:** Phase 4/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## Move It — Straight road handles are invisible or tiny
**Cause:** Straight roads have zero-length handles. The visual gizmo used a fixed `2.0` length, but the drag logic used `dist / 3.0`. The mismatch caused the handle to jump in size when the drag began. A sign error also caused one handle to point backwards into the road.
**Fix:** Both the gizmo rendering and the drag logic now use `dist / 3.0` for synthetic handles. The sign error was removed.
**Detected in:** Phase 4/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## LevelIO — Reloaded curves flatten and Move It breaks
**Cause:** `_serialize()` sampled the curve into a dense polyline (zero handles). On reload, the game treated them as straight roads with many points, causing absorption to flatten them and Move It to only drag the first/last point.
**Fix:** Bumped format to v2. `_serialize()` now saves the exact `Curve3D` control points and in/out handles. Old v1 saves are safely detected and loaded as polylines.
**Detected in:** Phase 4/4
**Files:** `scripts/game/level_io.gd`
**Status:** fixed

## Move It — Segment bowing creates infinite loops
**Cause:** Adding the drag offset directly to the handles caused the handle magnitude to grow without limit, eventually exceeding the chord length and causing self-intersection.
**Fix:** Clamped the handle magnitude to `chord_len / 3.0`, the mathematical maximum for a smooth cubic Bézier.
**Detected in:** Phase 4/4
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## LaneGraph — Junction trimming uses chord instead of tangent
**Cause:** `_outward_dir` calculated angles using the straight chord between endpoints. For curved segments, the chord direction differs from the actual road heading at the junction, causing incorrect lane trims and gaps.
**Fix:** `_outward_dir` now samples the `Curve3D` near the node to get the exact tangent direction. Falls back to the chord only if the curve is too short.
**Detected in:** Phase 5
**Files:** `scripts/sim/lane_graph.gd`
**Status:** fixed

## Move It — Elevated node drag "shoots up" instantly
**Cause:** `_start_move_drag` recorded the mouse hit on the `Y=0` ground plane, but the drag update used the node's elevated `Y` plane. The vertical gap caused a massive jump.
**Fix:** The drag start now casts a ray to the node's exact `Y` plane before beginning the drag.
**Detected in:** Phase 6
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed

## RoadMesh — Sloped roads twist and have flat lighting
**Cause:** The width cross-product (`UP.cross(tangent)`) tilted on slopes, twisting the mesh. Also, `SurfaceTool` normals were hardcoded to `Vector3.UP`.
**Fix:** Flatten the tangent to horizontal before the cross product. Calculate true slope normals via `right.cross(tangent)`.
**Detected in:** Phase 6
**Files:** `scripts/core/road_mesh.gd`
**Status:** fixed

## Move It — Dragging handles flattens slopes
**Cause:** Raycasts for handle dragging hit the flat ground plane, forcing the handle into the XZ plane.
**Fix:** Preserve the handle's original Y/XZ ratio and apply it to the new direction.
**Detected in:** Phase 6
**Files:** `scripts/build/road_builder.gd`
**Status:** fixed


## VirtualRoadPath — Do not use the angle-based pass-through predicate for same-road geometry chaining
**Cause:** `RoadNode.is_pass_through()` includes a straightness threshold (150 degrees between outward-facing directions). Applying that predicate to virtual approach chaining would incorrectly stop a continuous curved road at a sharp ordinary waypoint, conflating road curvature with junction formation.
**Fix:** `VirtualRoadPath` checks ordinary-waypoint identity/flags, degree two, physical-port alignment, and direction-normalized road-profile compatibility. It intentionally does not impose an angle cutoff.
**Detected in:** Junction Geometry Rebuild — Step 3
**Files:** `scripts/core/virtual_road_path.gd`, `scripts/core/road_node.gd`
**Status:** implementation prepared; Godot runtime verification pending
