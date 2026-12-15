# Step 7D-B — Live graph-wide boundary diagnostics

## Purpose

Run the completed read-only Steps 6–7 analysis over the current `RoadGraph.nodes` and inject the resulting per-junction snapshots into `JunctionBoundaryDebugVisualizer`. This is a diagnostic execution path only. It does not materialize a junction patch, change a road, edit a waypoint, or create lane connectors.

## Entry points

- `JunctionBoundaryLiveDiagnosticPipeline.analyze_nodes(graph_nodes, options)` performs the orchestration.
- `Main.run_live_junction_boundary_diagnostics()` snapshots `RoadGraph.nodes`, supplies Inspector settings, invokes the pipeline, and sends the matching Step 7C/7A/7B-A/6C arrays to the visualizer.
- **F3** runs one live analysis. After successful rendering the orbit camera automatically frames the world-space bounds of all diagnostic strokes. **F4** refits the current diagnostic bounds after manual navigation; **F12** toggles the overlay. The analysis is not run every frame.

## Required caller settings

Set these exported fields on the `Main` root node in `scenes/main.tscn` before pressing F3:

| Inspector property | Pipeline option | Requirement |
|---|---|---|
| `junction_debug_max_search_radius_m` | `max_search_radius_m` | Positive finite |
| `junction_debug_tangent_extension_m` | `tangent_extension_m` | Positive finite |
| `junction_debug_maximum_extent_m` | `maximum_junction_extent_m` | Positive finite |
| `junction_debug_minimum_remaining_road_m` | `minimum_remaining_road_length_m` | Non-negative finite |
| `junction_debug_minimum_adjacent_clearance_m` | `minimum_adjacent_junction_clearance_m` | Non-negative finite |
| `junction_debug_setback_distance_m` | `setback_distance_m` | Non-negative; established default 2 m |
| `junction_debug_vertical_tolerance_m` | `vertical_tolerance_m` | Non-negative; established default 5 m |
| `junction_debug_max_chain_segments` | `max_chain_segments` | 1–256; established default 256 |

The required search/tangent/extent/minimum settings have intentionally invalid unset sentinels. The rebuild plan has not selected global production values. The caller must choose values appropriate to the level being inspected.

## Execution order

1. Snapshot and deterministically sort graph nodes by ID. Reject invalid or duplicate node identities.
2. Run Step 6A enumeration. Skip valid non-junctions; preserve invalid/indeterminate topology in `node_errors`.
3. For each actual junction, run Step 6B-B evaluation, Step 6C consolidation, Step 7A selection, Step 7B-A setback placement, and Step 7B-B1 local constraints.
4. For possible adjacent junctions, use `VirtualRoadPath.stop_node` topology as an exact prefilter and run Step 7B-B2 once per candidate junction pair. The existing validator remains responsible for exact reverse `RoadSegment` identity/order/direction and station checks.
5. If an opposite junction is indeterminate or its earlier pipeline fails, block the current affected junction from cross-section acceptance rather than silently skipping the missing B2 pair.
6. Run Step 7C with all applicable paired-clearance results and `adjacent_pair_scan_complete = true`.
7. Send only matching successful cross-section/selection/placement/consolidation snapshots to the renderer. Failed nodes remain visible in the pipeline's error diagnostics.

The per-junction search centre is the logical `RoadNode.position`; the search radius is caller-configured. This is explicit in the result contract and can be revised only with a separately tested centre-selection policy.

## Output

The top-level result reports graph/junction counts, status, per-node stage errors, junction snapshots, cross-section results, and their matching upstream renderer inputs. The visualizer exposes `get_debug_bounds()` across all stored strokes. It applies a render-only 0.18 m world-up lift to diagnostic strokes to separate them from road/junction surfaces; source geometry and cross-section snapshots remain unchanged. Ribbon widths are rebuilt when the active camera moves so they remain camera-facing. `pre_adjacent_scan_junction_count` counts junctions that completed the stages through B1; `pipeline_completed_junction_count` counts junctions that completed through the Step 7C cross-section stage. It is marked `is_read_only = true` and always has `ready_for_patch = false`. A graph with no junctions and no classification/enumeration errors returns `no_junctions`. An unresolved node returns `classification_incomplete`, including malformed forced-junction topology that fails enumeration before it can be counted as a detected junction. If all detected junctions fail later processing, status is `analysis_failed`; if only some fail, it is `partially_analyzed`.

## Tests and editor verification

Focused tests:

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_live_diagnostic_pipeline_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_cross_section_builder_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_debug_visualizer_test.gd
godot --headless --path . --script res://scripts/tests/orbit_camera_focus_bounds_test.gd
```

After the headless tests pass, set the required Main Inspector fields, run the project with F5, press F3, inspect the automatically framed overlay, use F4 to refit after moving the camera, and use F12 to toggle visibility. Test at least a T-junction, a four-way junction, a curved approach, a sloped approach, and two junctions joined by a continuous road chain. Inspect `node_errors` in the Output panel. No mesh/road editing or patch creation occurs.

**Shortcut note:** F3 triggers analysis. Do not bind this action to F8: Godot reserves F8 for stopping the running project, so it can terminate the debug session before the game receives the input.


## Live visualizer integration and B2 attribution follow-up

Step 7B-B2 can return one-sided rejected reverse-path match records. If the current junction's direct approach ID is empty, `candidate_reverse_approach_ids` identifies zero or more possible local approaches. Step 7C attributes a rejection to each listed local candidate; an empty list means no approach on this side is implicated. Missing candidate metadata, invalid statuses, duplicate IDs, or unknown local IDs remain errors.

The visualizer lifts diagnostic strokes by 0.18 m along world-up for rendering only. Normal depth testing remains enabled; the lift is not applied to source cross-section records, roads, junction patches, or meshes. Its `get_debug_bounds()` returns a padded world-space AABB covering all diagnostic strokes, including hidden categories. Main automatically frames this bounds after F3, and F4 repeats the framing. Camera-facing ribbon widths are rebuilt when the active camera transform changes.

### Real-level inspection follow-up — B2 attribution and full-network framing

The Step 7C cross-section builder handles one-sided B2 reverse-path rejection records. When the current side has an empty direct approach ID, it maps the B2 record's `candidate_reverse_approach_ids` to local approaches; an empty list means no local approach is implicated. Unknown local IDs and malformed attribution still fail closed.

The debug visualizer applies a 0.18 m world-up render-only lift, keeps normal depth testing, tracks all rendered stroke bounds, and rebuilds camera-facing ribbon geometry as the active camera moves. F3 automatically fits the full diagnostic bounds and F4 refits later; the OrbitCamera uses a temporary runtime zoom-out allowance if the network exceeds the ordinary gameplay camera limit. The exported gameplay `max_distance` setting is not changed. F12 remains the overlay visibility toggle.

Focused follow-up coverage: `junction_boundary_cross_section_builder_test.gd`, `junction_boundary_debug_visualizer_test.gd`, and `orbit_camera_focus_bounds_test.gd`. Runtime confirmation on the user's real saved level is pending.
