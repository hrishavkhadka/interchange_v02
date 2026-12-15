# Godot Interchange Project — Development Workflow & Chat Handoff

This document records the **working conventions and current development checkpoint** for continuing the interchange project across ChatGPT conversations. It is not a substitute for the project source, architecture documents, or the project ZIP.

## 1. Local directories

**Project root**

```text
D:\interchange_versions\interchange2\interchange_v02
```

**Git patch storage directory**

```text
D:\interchange_versions\interchange2\git_patches
```

Save each supplied patch in the patch directory using the exact filename given. For example:

```text
D:\interchange_versions\interchange2\git_patches\junction_geometry_step6c.patch
```

Run Git and Godot commands from the project root unless a command explicitly says otherwise.

## 2. Git branch and commit workflow

### Branch strategy

- Do **not** create a new branch for every small implementation step.
- Use one development branch for a larger sequential phase, not one branch per substep.
- Keep `main` as the stable integration branch.
- Step 6 is complete. Step 7 is developed on one branch, `junction-geometry-step7`; do not create a branch for each 7A/7B substep.
- Make a separate, descriptive commit after each implementation increment has passed its tests.
- Push those commits to the same development branch.
- Merge the development branch into `main` when the larger phase is complete and ready to integrate.
- Keep old experimental and backup branches for now; do not delete historical branches without first reviewing their commits and confirming they are no longer needed.

The latest branch name and commit must always be checked rather than assumed:

```powershell
git status --short --branch
git branch --show-current
git log --oneline --graph --decorate -15
```

Confirm the current branch and HEAD locally, but continue on the existing `junction-geometry-step7` branch unless the user reports a different branch. Do not create another branch for 7B or later substeps.

### Standard commit point

Commit **after an increment's focused test and required regression tests pass**, not after merely applying a patch. Stage only the files belonging to that increment:

```powershell
git status --short
git add -- <explicit-file-1> <explicit-file-2> <explicit-doc-file>
git diff --cached --stat
git commit -m "<descriptive milestone message>"
git push
```

The assistant should explicitly tell the user when a step is ready to commit and provide the exact staging/commit/push commands. Do not stage everything with `git add .` unless the user has reviewed all working-tree changes and explicitly intends to include them.

## 3. Patch application workflow

Patches are the normal delivery format for code changes. The assistant should provide a real, downloadable patch and identify the exact files it changes. Do not apply a patch blindly to a ZIP snapshot that predates the latest committed work.

From the project root:

```powershell
Set-Location "D:\interchange_versions\interchange2\interchange_v02"

git status --short --branch

git apply --check "D:\interchange_versions\interchange2\git_patches\<patch_name>.patch"

git apply "D:\interchange_versions\interchange2\git_patches\<patch_name>.patch"

git diff --check
git diff --stat
git status --short
```

Rules:

- Run `git apply --check` before `git apply`.
- If the check fails, stop and report the conflict. Do not force the patch or manually guess at offsets.
- Review the changed-file list and diff before testing.
- A changed-files ZIP or README may accompany a patch, but the patch is the normal application path.
- Keep patches in the specified `git_patches` directory.

## 4. Godot test workflow

The project uses **Godot 4.7.2**. Headless script tests are run from the project root using:

```powershell
godot --headless --path . --script res://scripts/tests/<test_name>.gd
```

For each increment:

1. Run the new focused test first.
2. Run tests for directly affected dependencies.
3. Run the relevant regression suite before committing.
4. Report the actual output, including parser errors and failures. Do not describe tests as passing until the user has run them or the runtime has genuinely been executed.

For isolated, read-only geometry calculations, an in-editor check is generally **not** required. If a change starts affecting road placement, junction construction, snapping, meshes, rendering, or interactive editor behaviour, explicitly identify the necessary in-editor checks.

### Step 6 regression test scripts

**Step 6A — lane-pair enumeration**

```powershell
godot --headless --path . --script res://scripts/tests/junction_lane_pair_enumerator_test.gd
```

**Step 6B-A — lane-path geometry primitives**

```powershell
godot --headless --path . --script res://scripts/tests/junction_lane_path_geometry_test.gd
```

**Step 6B-B — lane-pair geometry evaluation**

```powershell
godot --headless --path . --script res://scripts/tests/junction_lane_pair_geometry_evaluator_test.gd
```

**Step 6C — candidate consolidation and validation**

```powershell
godot --headless --path . --script res://scripts/tests/junction_lane_candidate_consolidator_test.gd
```

**Direct dependencies used in Step 6**

```powershell
godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd
godot --headless --path . --script res://scripts/tests/junction_interaction_detector_test.gd
godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
```


### Step 7 boundary calculation tests

**Step 7A — centreline projection and reference-candidate selection**

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_candidate_selector_test.gd
```

**Step 7B-A — chain-based setback station placement**

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_setback_placer_test.gd
```

**Step 7B-B1 — local extent and remaining-road constraints**

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_setback_constraint_validator_test.gd
```

**Step 7B-B2 — paired adjacent-junction boundary clearance**

```powershell
godot --headless --path . --script res://scripts/tests/junction_adjacent_boundary_clearance_validator_test.gd
```

**Step 7C — boundary cross-section calculation**

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_cross_section_builder_test.gd
```

**Step 7D-A — diagnostic renderer and Step 7D-A2 — interactive inspection viewport**

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_debug_visualizer_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_debug_viewport_demo_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_cross_section_builder_test.gd
```

In Godot 4.7.2, open `scenes/test_junction_boundary_debug_visualizer.tscn` and press **F6**. The synthetic view contains a sloped 10 m road strip, two marked lanes, a boundary stripe, grid/metre ticks, coloured X/Y/Z axes, road/approach labels, and the diagnostic overlay. It is schematic demo geometry, not a live `RoadSegment` or junction patch.

Viewport keyboard controls mirror the original `scripts/camera/orbit_camera.gd`: **W/A/S/D** move relative to camera forward/right, **Q/E** rotate, **R/F** tilt, **T/G** zoom; **mouse wheel** zooms and **middle-mouse drag** pans. Ctrl/Shift/Alt suppress keyboard camera movement as in the main camera. Demo-only conveniences are **right-mouse drag** orbit, **Shift+right-mouse drag** pan, **Home** reset, and **V** near-top-down. **F1-F9** toggle road surface, lane markings, grid/axes, cross-section, lanes, candidates, setback, status, and orientation respectively. Number keys 1-9 are left free for the main-game road-type shortcuts. The HUD uses a BBCode-enabled RichTextLabel so diagnostic colour names appear in their matching colours. The HUD reports visible diagnostic strokes versus the full stored stroke count and breaks those counts down by category. Marker crosses/arrows intentionally expand into several strokes, and multiple strokes may overlap at shared marker positions, so the raw count is not the count of distinct geometry features. The synthetic road uses dark asphalt against a lighter ground plane, road/lane labels, a visible coordinate grid, and a closer three-quarter camera. Camera orbit refreshes camera-facing ribbon widths.

The normal main scene runs the live Step 6–7 diagnostic pipeline on **F3** and injects matching snapshots into the visualizer; **F12** toggles the loaded overlay. A successful F3 run automatically fits the orbit camera to the world-space bounds of all stored diagnostics; **F4** refits after manual navigation. The visualizer applies a render-only 0.18 m world-up lift to diagnostic strokes to reduce z-fighting with road/junction surfaces, keeps normal depth testing, and rebuilds camera-facing ribbons when the active camera moves. These operations do not alter source geometry or diagnostic snapshots.

Before using F3, select the `Main` root in `scenes/main.tscn` and configure the required exported settings in the Inspector: `junction_debug_max_search_radius_m`, `junction_debug_tangent_extension_m`, `junction_debug_maximum_extent_m`, `junction_debug_minimum_remaining_road_m`, and `junction_debug_minimum_adjacent_clearance_m`. Their unset values intentionally fail validation; the project has not adopted global extent/clearance policy defaults. `junction_debug_setback_distance_m` defaults to the established 2 m setback and `junction_debug_vertical_tolerance_m` defaults to the established 5 m grade threshold, but both are configurable. F3 runs once synchronously; it is not called every frame. F3 chooses `RoadNode.position` as each search-disk centre and reports per-node stage errors. Keep the live-pipeline and cross-section-builder headless tests passing and perform F3 inspection on a representative real saved level before committing this integration.

**Step 7D-B — live graph-wide read-only pipeline**

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_live_diagnostic_pipeline_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_cross_section_builder_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_debug_visualizer_test.gd
godot --headless --path . --script res://scripts/tests/orbit_camera_focus_bounds_test.gd
```

For the live editor check, configure the five required search/tangent/extent/clearance settings on the `Main` root Inspector in `scenes/main.tscn`, run the project with **F5**, press **F3** to analyse the current `RoadGraph`, then inspect the automatically framed diagnostics and use **F4** to refit after moving the camera; **F12** hides/shows the generated boundary overlay. The overlay lifts rendered strokes 0.18 m in world-up only (no source geometry is moved). Inspect a simple T-junction, a four-way junction, a curved approach, a sloped approach, and two junctions connected by a short continuous road. Read `node_errors` from the Output panel; a missing or failed adjacent junction scan must not be presented as an accepted cross-section. The run is synchronous and read-only.

Direct dependencies:

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_setback_constraint_validator_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_setback_placer_test.gd
godot --headless --path . --script res://scripts/tests/junction_adjacent_boundary_clearance_validator_test.gd
godot --headless --path . --script res://scripts/tests/junction_boundary_candidate_selector_test.gd
godot --headless --path . --script res://scripts/tests/junction_lane_pair_enumerator_test.gd
godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd
godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
```

B1 requires callers to supply `maximum_junction_extent_m` and `minimum_remaining_road_length_m`; B2 requires `minimum_adjacent_junction_clearance_m`. The rebuild plan has not selected project-wide values, so do not invent or hard-code production defaults. B1 checks each boundary station independently. B2 requires placement/enumeration snapshots for both junctions, matches their reverse `VirtualRoadPath` chains by exact source segment identity, and checks the usable section between the two boundaries. Positive stations consume chain length; negative inward-tangent stations consume none of the physical road chain. Step 7C requires an accepted B1 record for each placed approach plus the complete B2 scan result set, with `adjacent_pair_scan_complete = true`. It rebuilds the live `VirtualRoadPath`, checks segment order and endpoint continuity, validates every lane's per-segment mapping/curve/UID/station snapshots, then calculates horizontal road/lane edges and reports grade without banking. A negative station lies on the inward tangent and has no native curve station. Steps 7A through 7C remain read-only and do not modify roads, nodes, junction meshes, or lane connectors, so no in-editor check is required. Step 7D-A adds a read-only ImmediateMesh overlay. Step 7D-A2 adds a schematic road/lane surface, grid/axes/labels, and independent visibility toggles. Its camera keyboard bindings mirror the original `OrbitCamera.gd`: W/A/S/D move camera-relative, Q/E rotate, R/F tilt, T/G zoom; mouse wheel zoom and middle-mouse drag pan. Ctrl/Shift/Alt suppress keyboard camera navigation, matching the main camera. Right-drag orbit, Shift+right-drag pan, Home reset, and V top view are extra viewport conveniences. F1-F9 toggle visual layers so 1-9 remain available for the main game's road-type bindings. The legend uses colored RichTextLabel spans. Run both renderer and viewport-demo tests and perform the explicit F6 check. The renderer must safely fall back when optional reference tangents are malformed and must not infer an unknown candidate-side label. The main scene has an F3 one-shot live graph-analysis action, automatic diagnostic-bounds framing, an F4 refit action and an F12 visibility toggle, plus `set_junction_boundary_debug_results(...)` / `clear_junction_boundary_debug_results()` APIs. The Step 7D-B pipeline requires caller-supplied search/tangent/extent and B1/B2 policy values; do not invent project-wide defaults.

### Step 5 geometry regression suite

Run these when changes touch the bounded geometry solvers or their orchestration:

```powershell
godot --headless --path . --script res://scripts/tests/bounded_geometry_intersections_test.gd
godot --headless --path . --script res://scripts/tests/bounded_offset_curve_intersections_test.gd
godot --headless --path . --script res://scripts/tests/bounded_offset_curve_curve_intersections_test.gd
godot --headless --path . --script res://scripts/tests/bounded_offset_curve_closest_pair_test.gd
godot --headless --path . --script res://scripts/tests/bounded_offset_curve_tangent_closest_pair_test.gd
```

Step 5A and 5B share the `bounded_offset_curve_intersections_test.gd` test file. Step 5C uses `bounded_offset_curve_curve_intersections_test.gd`.

## 5. Development principles and scope boundaries

- Work in small, testable increments. Avoid large opaque rewrites.
- Inspect the latest source and project documentation before changing code. When an uploaded ZIP is older than the latest commits, use the current Git branch/source as the baseline or request a fresh ZIP.
- Preserve the separation between mathematical geometry utilities, read-only candidate evaluation, and live junction/road construction.
- Preserve source identities and provenance through calculations: approach, lane, road segment, source Bezier span, parameter, and virtual-path station where applicable.
- Use the existing `OffsetCurveGeometry` evaluator and bounded Step 5 solvers rather than approximating mathematical offset geometry with render samples.
- Be careful with reversed virtual-road traversal: native curve direction and native signed lateral offset are not the same as path-oriented left/right metadata. Do not change offset signs without tracing the evaluator's convention.
- Keep intersections, closest approaches, and coincident intervals semantically distinct. Preserve horizontal and vertical separation independently; do not collapse grade-separated geometry into a 2D coincidence.
- Keep each boundary stage separate: Step 7A selects reference candidates; Step 7B-A applies and samples the setback station; Step 7B-B1 checks local extent/remaining-road limits; Step 7B-B2 checks paired adjacent-junction boundary clearance; Step 7C calculates read-only centreline/road/lane cross-sections. Step 7D adds visual diagnostics; meshes, connectors, and road-graph changes remain later stages.
- Prefer complete individual functions with exact file locations for small changes; use patches when changes span multiple functions/files.
- Be transparent about whether Godot was actually run. Patch application and `git diff --check` are not substitutes for runtime tests.

## 6. Current verified project checkpoint

Based on the user's latest reports:

- **Step 5A–5C:** complete and tested.
- **Step 5D1:** complete and tested, including parallel-continuum handling.
- **Step 5D2-A:** complete and tested.
- **Step 5D2-B:** complete and tested, including the grade-separation test fixture correction. The project default vertical tolerance was retained; the test fixture was adjusted to exceed it.
- **Step 5D2-C:** documentation closeout prepared; the user moved on to Step 6.
- **Step 6A:** lane-pair enumeration; all tests passed, committed and pushed by the user.
- **Step 6B-A:** lane-path geometry primitives; all tests passed and the user reported moving on.
- **Step 6B-B:** lane-pair geometry evaluator; all tests passed and committed/pushed by the user.
- **Step 6C:** lane-candidate consolidation and validation; all tests passed (including the corrected fixture) and committed/pushed by the user.
- **Step 7A:** centreline projection and reference-candidate selection; user confirmed tests passed and changes were committed/pushed.
- **Step 7B-A:** chain-based setback station placement; user confirmed the focused and dependency tests passed.
- **Step 7B-B1:** local maximum-extent and minimum-remaining-road validation; user confirmed tests passed and changes were committed/pushed.
- **Step 7B-B2:** paired adjacent-junction boundary clearance; user confirmed focused and dependency tests passed and committed/pushed.
- **Step 7C:** read-only boundary cross-section calculation; user confirmed tests passed and committed/pushed.
- **Step 7D-A/A2:** read-only diagnostic renderer and interactive synthetic viewport. User reports the final RichTextLabel compatibility correction is in place and the viewport looks good; final commit/push status was not explicitly reported.
- **Step 7D-B:** live graph-wide read-only pipeline is running on the user's saved level. The latest run found 14 junctions, completed 13 through Step 7C, and reported one cross-section failure on node 33 due to a one-sided B2 reverse-path match record. The current unverified patch attributes those B2 records correctly, lifts diagnostic strokes to reduce z-fighting, automatically frames all diagnostic bounds after F3, and adds F4 refit. It adds tests for the B2 attribution, world bounds, and OrbitCamera framing. Headless and editor re-verification remain pending.


Step 6 is complete and Step 7 is in progress on the existing `junction-geometry-step7` development branch. Confirm local branch/HEAD before applying patches. Do not create a new branch for each substep.

### Step 7D-B live diagnostic follow-up

The latest real-level F3 run reported 34 graph nodes, 14 junctions, 13 completed Step 7C snapshots, and one cross-section failure at node 33: `adjacent_clearance_pair_has_no_approach_identity_for_this_junction`. Step 7B-B2 intentionally emits one-sided rejected pair-match records; when the current junction has no direct approach ID, `candidate_reverse_approach_ids` belongs to the current side. The Step 7C builder now maps those candidate IDs to local approaches, blocks only implicated candidates, and safely ignores a one-sided rejection whose local candidate list is empty. Missing attribution metadata and unknown approach IDs still fail closed.

The debug visualizer now offsets rendered stroke endpoints by 0.18 m in world-up (render-only), uses material render priority 10 while retaining normal depth testing, exposes `get_debug_bounds()` over all stored strokes, and refreshes camera-facing ribbons after camera movement. After F3, Main calls `OrbitCamera.focus_on_bounds()` to fit the full diagnostic extent. **F4** repeats that fit after manual navigation; **F12** remains the visibility toggle. Source cross-section coordinates and road/junction geometry are not changed by the lift.

New regressions: one-sided B2 records with no local reverse candidates do not invalidate the unrelated side; ambiguous local reverse candidates block the implicated approach; unknown reverse IDs are rejected; visualizer world bounds span multiple distant/elevated junctions; orbit-camera focus bounds are checked independently. The user must rerun the affected Step 7C/visualizer/pipeline tests and inspect a real level after F3, checking ground-level junctions, z-fighting, full-network framing, and F4 refit.

### Latest implementation scope (Step 7D-B)

`JunctionBoundaryLiveDiagnosticPipeline.analyze_nodes(graph_nodes, options)` performs a deterministic, read-only scan of a supplied snapshot of `RoadGraph.nodes`. It skips valid non-junction nodes, retains invalid/indeterminate enumeration errors, and runs Steps 6A, 6B-B, 6C, 7A, 7B-A, 7B-B1, 7B-B2, and 7C for each valid junction. The per-junction search disk is centred at `RoadNode.position`.

The Main root exposes required Inspector settings for maximum search radius, tangent extension, maximum junction extent, minimum remaining road length, and minimum adjacent-junction clearance. The search/extent/clearance values intentionally have invalid unset sentinels; do not invent project-wide values. The established setback and grade tolerances remain configurable with 2 m and 5 m defaults. **F3** runs the synchronous analysis once and automatically frames the resulting diagnostic bounds; **F4** refits after manual navigation; **F12** toggles the overlay. The camera may extend its runtime zoom-out allowance to fit the diagnostic network, without changing the exported gameplay `max_distance`. The process does not run every frame and does not modify graph topology, node positions, curves, road or junction meshes, or connectors. All outputs remain `is_read_only = true` and `ready_for_patch = false`.

Adjacent-junction checks are prefiltered by exact `VirtualRoadPath.stop_node` topology and then validated by the existing Step 7B-B2 reverse-chain matcher. If an opposite endpoint is unresolved or its pipeline fails, affected cross-sections are blocked rather than treating the missing B2 result as approved. Result statuses distinguish `no_junctions`, `classification_incomplete`, `analysis_failed`, `partially_analyzed`, and `complete`.

Focused test:

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_live_diagnostic_pipeline_test.gd
```

The editor check is required: configure the Main root's Inspector values, run the project with F5, press F3, inspect the auto-fitted network, and use F4 to refit after camera movement; F12 toggles visibility. Inspect the Output summary/errors and the visual overlay on a representative T-junction, four-way junction, curved/sloped approach, and two junctions connected by a continuous road. Confirm both ground-level and elevated junctions are in frame and that diagnostic strokes no longer z-fight with junction surfaces. This pipeline remains diagnostic only; no patch/perimeter materialization is authorized.

## 7. Starting a new ChatGPT conversation

Provide these items:

1. A **fresh ZIP of the current project working tree** from the latest `junction-geometry-step7` HEAD (or the current development branch if its name differs). Include source, tests, and project documentation. The ZIP need not contain `.git` metadata if you also provide the Git status/log output below.
2. This workflow handoff document.
3. The output of:

   ```powershell
   git status --short --branch
   git log --oneline --graph --decorate -20
   git branch -avv
   ```

4. Any latest test output or failure that has not yet been resolved.

Suggested opening message:

> Continue the Godot interchange project from the uploaded current project ZIP and this workflow handoff. We are using Godot 4.7.2. The project root is `D:\interchange_versions\interchange2\interchange_v02`, and Git patches go in `D:\interchange_versions\interchange2\git_patches`. Steps 1–7C are complete and user-tested. Step 7D-A/A2 is the read-only diagnostic renderer and navigable synthetic viewport; the user reports the editor appearance is acceptable. We are implementing Step 7D-B, the live graph-wide read-only diagnostic pipeline, and its follow-up for one-sided B2 attribution, render-only surface lift, automatic full-network framing, and F4 refit. Use one `junction-geometry-step7` development branch for all Step 7 substeps; do not create a branch per substep. First inspect the plan, source, tests, Git status/log, and this handoff. Continue test-first in small increments; include `docs/DEVELOPMENT_WORKFLOW.md` in every patch, provide exact PowerShell apply/test/commit/push commands, and tell me explicitly when to commit.

---

**Reminder:** This file is a workflow and continuity note, not proof of the current working-tree state. Always verify the fresh ZIP, actual Git output, and latest test results before making changes.


## Step 7D-A visual diagnostic note

The F6 demo scene uses an orthographic camera activated after it enters the scene tree. The read-only overlay is rendered as camera-facing triangle ribbons, not GPU one-pixel line primitives. Check `active camera confirmed` in the Output panel and inspect `render_mesh_surface_count`, `render_mesh_vertex_count`, and `line_render_width_m` in the diagnostic summary. Optional numeric fields that are unavailable are shown as `null`; they must not be emitted as `NaN`.
