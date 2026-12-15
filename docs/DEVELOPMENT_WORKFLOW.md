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

F12 in the normal main scene toggles a supplied overlay, but no live pipeline currently injects real snapshots. Keep the headless renderer and viewport-demo tests passing, and perform the F6 navigation/visibility check before committing this editor-only increment.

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

B1 requires callers to supply `maximum_junction_extent_m` and `minimum_remaining_road_length_m`; B2 requires `minimum_adjacent_junction_clearance_m`. The rebuild plan has not selected project-wide values, so do not invent or hard-code production defaults. B1 checks each boundary station independently. B2 requires placement/enumeration snapshots for both junctions, matches their reverse `VirtualRoadPath` chains by exact source segment identity, and checks the usable section between the two boundaries. Positive stations consume chain length; negative inward-tangent stations consume none of the physical road chain. Step 7C requires an accepted B1 record for each placed approach plus the complete B2 scan result set, with `adjacent_pair_scan_complete = true`. It rebuilds the live `VirtualRoadPath`, checks segment order and endpoint continuity, validates every lane's per-segment mapping/curve/UID/station snapshots, then calculates horizontal road/lane edges and reports grade without banking. A negative station lies on the inward tangent and has no native curve station. Steps 7A through 7C remain read-only and do not modify roads, nodes, junction meshes, or lane connectors, so no in-editor check is required. Step 7D-A adds a read-only ImmediateMesh overlay. Step 7D-A2 adds a schematic road/lane surface, grid/axes/labels, and independent visibility toggles. Its camera keyboard bindings mirror the original `OrbitCamera.gd`: W/A/S/D move camera-relative, Q/E rotate, R/F tilt, T/G zoom; mouse wheel zoom and middle-mouse drag pan. Ctrl/Shift/Alt suppress keyboard camera navigation, matching the main camera. Right-drag orbit, Shift+right-drag pan, Home reset, and V top view are extra viewport conveniences. F1-F9 toggle visual layers so 1-9 remain available for the main game's road-type bindings. The legend uses colored RichTextLabel spans. Run both renderer and viewport-demo tests and perform the explicit F6 check. The renderer must safely fall back when optional reference tangents are malformed and must not infer an unknown candidate-side label. The main scene has an F12 visibility toggle plus `set_junction_boundary_debug_results(...)` / `clear_junction_boundary_debug_results()` APIs, but the live graph-wide pipeline caller is deferred to Step 7D-B. Do not invent values for the B1/B2 policy inputs.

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
- **Step 7D-A:** read-only diagnostic renderer, main-scene F12 toggle/result-injection API, and synthetic visual demo scene. User confirmed the ImmediateMesh compatibility correction removed the runtime API error.
- **Step 7D-A2:** current pending increment; adds interactive navigation, road/lane context, grid/axes, labels, and diagnostic visibility toggles. The new renderer/category and viewport-demo tests plus F6 verification still need Godot 4.7.2 execution.


Step 6 is complete and Step 7 is in progress on the existing `junction-geometry-step7` development branch. Confirm local branch/HEAD before applying patches. Do not create a new branch for each substep.

### Latest implementation scope (Step 7D-A2)

`JunctionBoundaryCandidateSelector` (Step 7A) projects candidate side points onto their source approach centrelines and selects one reference candidate per physical approach. It preserves candidate kind and lane-pair provenance; it is read-only.

`JunctionBoundarySetbackPlacer` (Step 7B-A) computes `boundary_station = reference_station + D` with a configurable default `D = 2.0 m`. Negative stations use the finite inward port tangent; non-negative stations sample the full `VirtualRoadPath` using true 3D arc length, including across ordinary waypoints. It records source segment/span and remaining-distance diagnostics. It is read-only and does not construct the final cross-section or modify topology.

Step 7B-B1 validates caller-configured maximum junction extent and minimum remaining road length independently for each approach. Step 7B-B2 compares paired placements at both ends of an exact reverse-matched `VirtualRoadPath` chain and checks the usable gap between adjacent junction boundaries. Its required `minimum_adjacent_junction_clearance_m` input has no project-wide default. Step 7B-B2 is user-verified and committed/pushed. Step 7C is user-verified and committed/pushed. `JunctionBoundaryCrossSectionBuilder` requires B1 acceptance and the complete B2 adjacent-pair scan, rebuilds and verifies the live virtual-path chain, checks every lane's per-segment curve/UID/direction/index/offset/station snapshot, then emits road and lane edge coordinates, local tangent, grade and orientation basis. Tangent-extension stations remain outside native source-curve stationing. The output is read-only and sets `ready_for_patch = false`. The current increment is **Step 7D-A2**, which improves the 7D-A read-only `ImmediateMesh` diagnostic renderer with orbit/pan/zoom navigation, mouse-independent keyboard panning, reset/top-down views, a synthetic asphalt road/lane context with strong ground contrast and labels, a metre grid/axes, per-category stroke counts, and independent diagnostic category visibility. The live graph-wide calculation/injection pipeline is deferred to Step 7D-B.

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

> Continue the Godot interchange project from the uploaded current project ZIP and this workflow handoff. We are using Godot 4.7.2. The project root is `D:\interchange_versions\interchange2\interchange_v02`, and Git patches go in `D:\interchange_versions\interchange2\git_patches`. Steps 1–7C are complete and user-tested; Step 7D-A is the read-only diagnostic renderer and Step 7D-A2 is the current interactive viewport/visualization improvement. Use one `junction-geometry-step7` development branch for all Step 7 substeps; do not create a branch per substep. First inspect the plan, source, tests, Git status/log, and this handoff. Continue test-first in small increments; include `docs/DEVELOPMENT_WORKFLOW.md` in every patch, provide exact PowerShell apply/test/commit/push commands, and tell me explicitly when to commit.

---

**Reminder:** This file is a workflow and continuity note, not proof of the current working-tree state. Always verify the fresh ZIP, actual Git output, and latest test results before making changes.


## Step 7D-A visual diagnostic note

The F6 demo scene uses an orthographic camera activated after it enters the scene tree. The read-only overlay is rendered as camera-facing triangle ribbons, not GPU one-pixel line primitives. Check `active camera confirmed` in the Output panel and inspect `render_mesh_surface_count`, `render_mesh_vertex_count`, and `line_render_width_m` in the diagnostic summary. Optional numeric fields that are unavailable are shown as `null`; they must not be emitted as `NaN`.
