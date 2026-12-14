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
- Use one development branch for a larger sequential phase. The current development line was created as `junction-geometry-step6`.
- Keep `main` as the stable integration branch.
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

At the time of the latest handoff, `junction-geometry-step6` is the expected working branch. Confirm this locally before applying a patch. The last supplied Git graph showed `main` and `origin/main` at `e735a08` (Step 5D2); Step 6 work was subsequently committed and pushed on the Step 6 development branch. Do not assume the current Step 6 HEAD hash from this document.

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

### Current Step 6 test scripts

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
- Do not start junction-boundary selection, setback, connector construction, or mesh generation until the prerequisite candidate data is tested and reliable.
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
- **Step 6B-B:** lane-pair geometry evaluator; all tests passed and the user explicitly confirmed it was committed and pushed.

Step 5 is the stable baseline on `main`; the Step 6 work is being developed on the single `junction-geometry-step6` branch. Verify actual local branch/HEAD before continuing.

### Latest implementation scope (Step 6B-B)

The read-only lane-pair evaluator orchestrates the existing Step 5 solvers across incoming/outgoing lane span combinations and keeps candidate provenance. It does not yet select a final junction boundary, calculate final setbacks, construct lane connectors, or modify road geometry.

The expected next work item from the preceding discussion is **Step 6C: consolidate and validate candidate results across lane pairs**, including candidate identity, duplicates at shared span boundaries, and repeated crossings. Before implementing it, reopen the current project plan and relevant source/docs from the fresh ZIP/current branch and confirm that this remains the intended next increment.

## 7. Starting a new ChatGPT conversation

Provide these items:

1. A **fresh ZIP of the current project working tree** from the latest `junction-geometry-step6` HEAD. Include source, tests, and project documentation. The ZIP need not contain `.git` metadata if you also provide the Git status/log output below.
2. This workflow handoff document.
3. The output of:

   ```powershell
   git status --short --branch
   git log --oneline --graph --decorate -20
   git branch -avv
   ```

4. Any latest test output or failure that has not yet been resolved.

Suggested opening message:

> Continue the Godot interchange project from the uploaded current project ZIP and workflow handoff. We are using Godot 4.7.2. The project root is `D:\interchange_versions\interchange2\interchange_v02`, and Git patches go in `D:\interchange_versions\interchange2\git_patches`. Use the existing `junction-geometry-step6` development branch; do not create a branch for every substep. Step 6A, 6B-A, and 6B-B have passed tests and are committed/pushed. First inspect the current plan, source, tests, Git status/log, and this handoff. Continue with the next small, test-first increment; provide patch files and exact PowerShell commands, and tell me explicitly when to commit and push.

---

**Reminder:** This file is a workflow and continuity note, not proof of the current working-tree state. Always verify the fresh ZIP, actual Git output, and latest test results before making changes.
