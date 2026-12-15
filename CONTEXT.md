# Interchange — Project Context

Master handoff document. **Read this first in every new chat.** Deeper reference lives in `docs/`.

## 1. Project Goal & Vision

A level-based traffic puzzle game built in Godot 4. The player receives entry/exit roads, a demand matrix, a budget, and a time limit. The player builds roads, junctions, interchanges, and traffic lights to route every vehicle from its entry to its exit before time runs out, without exceeding budget.

The game focuses exclusively on the traffic management and road-building aspects of Cities: Skylines (especially CS2), without city-building overhead.

## 2. Core Pillars

1. **Readable** — Every lane, connection, and movement must be legible at a glance.
2. **Forgiving** — Slightly unrealistic slope and clearance values are acceptable if they make building easier.
3. **Deterministic** — Same level + same build = same result. Seeded RNG, fixed timestep.
4. **Fast to iterate** — Build → Play → Fail → Edit in under a minute.

## 3. Technical Stack & Constraints

- **Engine**: Godot 4.4+ (Standard, not .NET).
- **Language**: GDScript.
- **Platform**: Offline PC (Windows) primary target.
- **Simulation rate**: 60 Hz fixed step, render-decoupled.
- **Max vehicles**: 200.
- **Driving side**: Right (US).
- **Terrain**: Flat ground; terrain features exist only as blockers around the play area.
- **Road elevation**: Ground, elevated (overpasses), sunken (underpasses with retaining walls). Maximum grade 10%. Minimum clearance 5.0 m.
- **Constraints**: Zero budget, no international payments (based in Nepal). All tools, assets, and services must be free. AI is doing all coding.
- **Assets**: Kenney (CC0) kits for vehicles and props. Flat stylized materials.

## 4. Document Map

| File                   | Purpose                                   | When to read                                      |
| ---------------------- | ----------------------------------------- | ------------------------------------------------- |
| `context.md` (this)    | High-level master handoff                 | Every new chat                                    |
| `CHANGELOG.md`         | Phase-by-phase log of what shipped        | "What did we just do?" / regression triage        |
| `docs/architecture.md` | Subsystem deep-dive, algorithms, math     | Before touching an unfamiliar subsystem           |
| `docs/decisions.md`    | Non-obvious design choices with rationale | Before proposing a change to an existing decision |
| `docs/pitfalls.md`     | Known bugs and traps with cause + fix     | Before editing the affected area                  |
| `docs/step5d2_curve_tangent_closest_pair.md` | Step 5D2 API, algorithm, test coverage, and limitations | Before using or extending curve/tangent closest pairs |
| `docs/DEVELOPMENT_WORKFLOW.md` | Local paths, Git branch/patch workflow, test commands, and chat handoff | Every new ChatGPT conversation or when preparing a patch |
| `docs/junction_boundary_setback_placement_step7b_a.md` | Step 7B-A setback station API, path sampling, limits, and tests | Before extending boundary setback calculations |
| `docs/junction_boundary_setback_constraints_step7b_b1.md` | Step 7B-B1 explicit local extent/remaining-road constraints and B2 boundary-pairing boundary | Before extending setback constraint validation |
| `docs/junction_adjacent_boundary_clearance_step7b_b2.md` | Step 7B-B2 reverse-chain matching and paired boundary-to-boundary clearance | Before extending adjacent-junction spacing validation |
| `docs/junction_boundary_cross_sections_step7c.md` | Step 7C cross-section frame, lane/edge positions, source validation, and limitations | Before extending boundary cross-section calculations |
| `docs/junction_boundary_debug_visualization_step7d_a.md` | Step 7D-A overlay renderer, colour/key conventions, API, demo scene, and limits | Before extending diagnostic visualization |
| `docs/junction_boundary_debug_viewport_step7d_a2.md` | Step 7D-A2 interactive camera, road-context demo, grid, labels, and visibility toggles | Before extending the diagnostic viewport |

## 5. Architecture Summary

Full details in `docs/architecture.md`. Short version:

- **Core Graph** — `RoadGraph` (autoload) owns `nodes: Array[RoadNode]` and `segments: Array[RoadSegment]`.
  - `RoadNode`: position + attached segment ends + flags (is_entry, is_exit, is_waypoint, forced_junction).
  - `RoadSegment`: `Curve3D` + `RoadType` + start/end nodes + stable uid.
  - `RoadType`: defined by `lane_layout_string` (e.g. `"FB"`, `"FFBB"`). Lane index 0 is rightmost when facing forward.
- **Lane Graph** — `LaneGraph` (autoload) rebuilds lanes and arcs on `graph_changed`.
  - `Lane`: single lane along a segment (offset curve), from/to nodes, direction, trimmed at junctions.
  - `LaneArc`: directed connection between two lanes with Bezier curve, length, enabled flag, conflicting_arcs.
- **Junction Arc Algorithm** — `LaneArcAlgorithm` (3-phase: promise matrix → surplus commits → clockwise exit ordering) wrapped by `LaneArcBuilder`. Only algorithm-approved arcs are enabled; disabled ones remain for manual override via `JunctionEditor`. Pass-throughs are handled by the algorithm itself.
- **Routing** — `LanePathfinder`: A\* on the lane graph, penalizes lane changes.
- **Simulation** — `VehicleManager` handles spawn, occupancy, IDM, MOBIL, junction arc reservations. `Vehicle` moves kinematically along `path: Array[PathStep]`, no physics bodies.
- **Build Tools** — `RoadBuilder` (straight/curve/S-curve placement), `SnapResolver`, `JunctionEditor`, `MarkerEditor`.

## 6. Saved Format

Levels are saved as JSON in `user://levels/`:

- `version`, `bounds`, `budget`, `time_limit`
- `blockers`, `fixed_roads`, `props`
- `demand matrix`, `vehicle_order`
- Arc overrides via `ArcOverrides`, serialized alongside.

## 7. Current Implementation State

- **Junction Geometry Rebuild:** Steps 1–3, Step 4A–4B3, Steps 5A–5D2, Steps 6A–6C, and Steps 7A–7C have passed user runtime tests on Godot 4.7.2; the user reports those milestones committed/pushed. Step 7D-A/A2 provides a read-only renderer and navigable synthetic diagnostic viewport. The user has confirmed the A2 visual appearance is satisfactory after the Godot 4.7.2 compatibility fixes; the final commit status was not explicitly reported. **Step 7D-B is the current increment:** connect the completed Step 6–7 calculation stages to the actual `RoadGraph.nodes`, using explicit Inspector-supplied search extents and B1/B2 policy thresholds. F3 runs one synchronous analysis, automatically fits the camera to all diagnostic bounds; F4 refits after manual navigation; F12 toggles the overlay. The pipeline is read-only, does not mutate roads/nodes/curves/meshes/connectors, and always returns `ready_for_patch = false`. It is not run per frame. Search disks are centred at each logical `RoadNode.position`. Valid non-junctions are skipped; invalid/indeterminate nodes and failed adjacent-junction pairs are retained as errors and block affected cross-section acceptance. The latest user run found 14 junctions, 13 completed Step 7C, and one failure at node 33 due to one-sided B2 approach attribution; the current patch addresses that case and improves render-space lift, world bounds, and camera framing. Re-run the cross-section/visualizer/focus tests and inspect the real level before committing. See `docs/junction_geometry_rebuild_plan.md`, `docs/junction_boundary_live_diagnostics_step7d_b.md`, `docs/DEVELOPMENT_WORKFLOW.md`, and the Step 7D-A/A2 references.

- **Working**:
  - Road drawing (straight), snapping, T-junctions on straight segments, junction meshes.
  - Custom arc algorithm, lane connector tool.
  - IDM car following, vehicle despawning.
  - Entry/exit markers, demand matrix.
  - Save/load (F9/F10 quick save + named saves via buttons).
  - Curved road drawing (C-curves and S-curves) via multi-click placement + road shape sub-menu on the Road tool.
- **In progress — curve roads & elevation (Phase 1 → 6)**:
  - [x] **Phase 1-5 — Curves, Split, Hit Detection, Move It, Lanes.**
  - [x] **Phase 6 — Elevation.** Sloped roads, bridges, pillars, dynamic cost, 3D Move It, height snapping, correct mesh normals.
  - [ ] **Phase 7 — Traffic Lights & Signage.** 
  - [ ] **Phase 8 — Junction Mesh Polish.** (Fixing clipping on slopes)
- **Known pending issues**: see `docs/pitfalls.md` (`Status: open` entries).

## 8. Workflow & Conventions

### Phase structure

Work is organized into **phases**. One phase = one commit. Header format:

```
Phase N/M — Short title

<body: what changed, why, what breaks if reverted>
```

Examples:

- `Phase 1/4 — Fix curve geometry`
- `Phase 2/4 — Curve-aware hit detection`
- `Phase 1/1 — Add CONTEXT docs split` (non-phased work still uses a phase header, so `git log --oneline` sorts cleanly)
- `Hotfix — <title>` (out-of-phase urgent fix; flagged explicitly)

### Per-phase commit includes

1. Code changes (full functions, no stubs).
2. `CHANGELOG.md` — new entry at the top.
3. `context.md` §7 — Current Implementation State.
4. `docs/architecture.md` — if the phase changed a subsystem's contract.
5. `docs/pitfalls.md` — entry if the phase fixed a bug worth remembering.
6. `docs/decisions.md` — entry if the phase introduced/revised a non-obvious choice.

### Verification gate

No phase is committed until the in-game test protocol for that phase passes. If it fails, we iterate on the phase before committing.

### Docs update timing

Default cadence is per-phase. Exception: if a phase uncovers a fact that would mislead a future reader if left unrecorded for hours, we update the relevant doc **mid-phase** as a micro-commit. Flag it explicitly in the commit header.

## 9. Rules for the AI

1. **Do not guess the code state.** Always ask for the file contents if a patch depends on code not shown in the current chat context.
2. **Provide full functions, not snippets**, when modifying more than a few lines. If a change touches >3 files, break it into subphases.
3. **Break changes into small, testable phases.** Do not generate 5 large files at once.
4. **Explain the _why_ before the code**, especially for math-heavy work. User is a CE grad and understands math, but is rusty at coding.
5. **Challenge redundancy, inefficiency, and wrong assumptions.** Say so directly.
6. **Recovery protocol**: if the game breaks (parse errors, crashes), guide through clearing `.godot/` and restarting Godot before other debugging.
7. **Git**: Provide a commit message after every successful phase (header line + full body).

## 10. Glossary

- **Segment** — a `RoadSegment`: a single road slab between two `RoadNode`s. Long roads are made of many segments.
- **Lane** — a single drivable lane along a segment.
- **Arc** — a `LaneArc`: directed connection from one lane to another across a junction or pass-through.
- **Waypoint** — a `RoadNode` on the interior of a logical road. Splits it into segments. Not a real intersection.
- **Pass-through** — a waypoint where no lane-to-lane change happens (e.g. boundary between two collinear segments). Can be "promoted" to a real junction via `JunctionEditor`.
- **Junction** — a `RoadNode` with ≥3 attached segments where turns happen.
- **Chord** — the straight line between `segment.start_node.position` and `segment.end_node.position`. Valid geometry for straight segments only. **Do not use for projection on curved segments** (see `docs/pitfalls.md`).


## Step 5B tangency correction

- Godot's `Vector3`/`Curve3D` coordinate precision can represent an ideal double root as a microscopic two-root crossing. A dedicated `tangent_contact_tolerance_m` (default 1e-7 m) coalesces that double root into one stationary contact. Adjacent sign-change brackets are suppressed for the same contact, including when the stationary point lands exactly on a coarse sample. Genuine close roots with a larger stationary excursion remain independently refined; 0.5 mm near-misses remain rejected.
- Added regression coverage for both off-sample and sampled tangent contacts.


## Step 5C — bounded offset-curve/offset-curve intersections

- Added `BoundedGeometryIntersections.intersect_bounded_offset_curves(...)` for one cubic offset span against another, using the Step 1 `OffsetCurveGeometry` evaluator.
- Uses bounded uniform sampling and chord broad-phase candidates, damped two-parameter Newton refinement for transverse crossings, and nested bounded closest-distance minimization for tangent/nearly-parallel contacts.
- Returns distinct roots with both Bezier parameters and 3D positions; coincident projected intervals receive a separate classification and retain vertical-separation range. Parameter bounds and maximum search radius are enforced.
- Closest-pair fallback queries are implemented in Steps 5D1 and 5D2. Aggregation over all `VirtualRoadPath` spans remains future work. This is still standalone calculation code; no live road/junction integration or in-editor check is part of Step 5C.
- Runtime verification on Godot 4.7.2 passed in the user-side headless test suite. See `docs/junction_geometry_rebuild_plan.md` and `docs/architecture.md`.

- Step 5C follow-up: tangent-contact results are explicitly classified. Duplicate tangent candidates from adjacent chord cells are consolidated using half-cell parameter tolerances; transverse roots retain strict duplicate rules so close genuine crossings are preserved.


## Step 5C tangent classification refinement

- Separated the tangency classification threshold from the near-parallel refinement threshold. Refinement still treats tangent sine <= 0.01 as numerically near-parallel, but a result is labelled a tangency only when there was no chord crossing and tangent sine <= 0.0001. This prevents shallow genuine crossings (the close-root regression has tangent sine around 0.0025) from being misclassified.
- Each intersection and the overall result now report the classification threshold for diagnostics.
- Added a regression assertion that both close genuine roots remain above the classification threshold.


## Step 5C tangent deduplication correction

The strict tangent-sine label threshold is not reliable as the sole deduplication key on a float32 flat double root: adjacent non-crossing chord seeds can refine to slightly different tangents, with some candidates falling just above the label threshold. Every isolated result now retains `chord_crossing_seed`. Deduplication merges nearby results only when both came from non-crossing chord pairs and their parameters are within half a source sample cell. If one representative is explicitly classified as tangent, retain it; otherwise retain the lower-residual representative. Chord-crossing roots remain protected by strict duplicate tolerances.


## Step 5D1 — bounded offset curve/curve closest pairs (user-verified)

- Added `BoundedGeometryIntersections.closest_bounded_offset_curve_pair(...)` for one mathematical offset cubic span against another.
- The query reuses Step 5C to preserve true bounded intersections as actual intersections. For non-intersecting spans, it samples a bounded two-parameter grid, groups connected local-minimum cells into basins, and independently refines each basin with bounded alternating golden-section minimization.
- Parallel/coincident continua are represented as one connected basin, with the selected pair resolved nearest the requested search centre. Both positions must lie inside the search disk; source parameter bounds are respected.
- Result distinguishes actual intersections, coincident projected intervals, and ordinary separated closest pairs; includes both parameters/positions, horizontal and vertical separation, elevation compatibility, and local-minimum diagnostics.
- New test: `scripts/tests/bounded_offset_curve_closest_pair_test.gd`. The user confirmed the Step 5D1 tests pass on Godot 4.7.2. No in-editor check is required because this is isolated calculation code.
- Scope is Step 5D1 only: one cubic span per side. VirtualRoadPath span enumeration/aggregation is not yet integrated.


## Step 5D2 — bounded offset curve/tangent closest pairs (user-verified)

- Added `BoundedGeometryIntersections.closest_bounded_offset_curve_line_pair(...)` for one mathematical offset cubic span against one finite tangent path. Each offset-curve point is projected analytically onto the tangent's finite XZ station interval; the tangent's 3D grade is preserved when evaluating its position.
- Reuses Step 5B for validation and actual intersections. The query returns real intersections distinctly, retains all sampled/refined disconnected minima, and uses a deterministic search-centre representative for parallel and coincident continua.
- Both pair positions must remain inside the horizontal search disk. Curve parameter and finite tangent station bounds are enforced. Horizontal and vertical separation remain independent; projected coincidence does not imply equal elevation. The default grade-separation threshold is 5.0 m, with separation greater than or equal to the threshold classified as grade-separated.
- New test: `scripts/tests/bounded_offset_curve_tangent_closest_pair_test.gd`. The user confirmed the Step 5D2 and Step 5 regression tests pass on Godot 4.7.2. No in-editor check is required because this is isolated calculation code.
- Scope is one cubic span per call. VirtualRoadPath span enumeration/aggregation is not integrated. The next planned step is Step 6 lane-pair enumeration.


## Step 7D-A editor visual verification follow-up

The first 7D-A headless tests passed, but the F6 synthetic demo displayed only a narrow ground strip and the printed summary contained optional `NaN` values. A render-correction patch is being prepared: use an explicitly activated orthographic camera after adding it to the scene tree; render diagnostic segments as camera-facing triangle ribbons rather than one-pixel line primitives; populate all synthetic demo station/setback metrics; and report missing/non-finite optional diagnostic numbers as `null`. The corrected demo must be rerun with F6 in Godot 4.7.2 before committing the completed 7D-A milestone.


### Step 7D-A2 camera parity and legend follow-up (user visually verified)
The synthetic F6 demo now mirrors the original `scripts/camera/orbit_camera.gd` keyboard bindings: W/A/S/D move relative to the active camera's flattened forward/right basis; Q/E yaw; R/F pitch; T/G zoom; mouse wheel zoom; middle-mouse drag pan. Ctrl/Shift/Alt suppress keyboard camera movement as in the main game. Right-button drag orbit, Shift+right pan, Home reset, and V top-down remain extra demo-only controls. Diagnostic visibility toggles use F1-F9 (not 1-9) so the main game's road-type shortcuts remain free. The HUD uses a BBCode RichTextLabel with colour words rendered in their matching colours. The user reported the F6 viewport looks good after the RichTextLabel compatibility correction. The next increment is 7D-B: live graph-wide injection of real Step 6/7 results with explicit caller-supplied search and B1/B2 policies. The final A2 commit/push status was not explicitly reported.


### Step 7D-A2 camera/legend follow-up (user visually verified)
The current patch corrects keyboard movement directions and continuously matches the original `scripts/camera/orbit_camera.gd` bindings: W/A/S/D camera-relative movement, Q/E yaw, R/F pitch, T/G zoom, mouse wheel zoom, middle-mouse pan. Ctrl/Shift/Alt suppress keyboard camera movement. Right-drag orbit, Shift+right-drag pan, Home reset, and V top view are demo-only extras. Visual layer toggles use F1-F9, leaving 1-9 free for road-type shortcuts. The legend uses coloured BBCode spans in a RichTextLabel. The user confirmed the final F6 scene appearance is satisfactory after the RichTextLabel correction. Step 7D-B is now being implemented: live graph-wide result orchestration/injection, with caller-supplied search and B1/B2 constraints. The final A2 commit/push status was not explicitly reported.


### Step 7D-B real-level diagnostic follow-up

Latest user F3 run: 34 graph nodes; 14 junctions; 13 full pipeline/cross-section results; one cross-section failure at node 33 (`adjacent_clearance_pair_has_no_approach_identity_for_this_junction`). The B2 validator emits one-sided rejected matches with `candidate_reverse_approach_ids`; Step 7C now maps those reverse candidate IDs to the current junction's local approach set. Empty local candidate lists do not block unrelated approaches; unknown IDs remain errors.

The diagnostic visualizer's rendered strokes now receive a render-only 0.18 m world-up lift, not applied to source data. It retains depth testing, has all-stroke world bounds, refreshes camera-facing ribbons as the camera moves, and Main automatically fits those bounds after F3. F4 refits later; F12 toggles visibility. Current patch includes four B2 attribution regressions, multi-node/elevated AABB coverage, and an OrbitCamera focus-bounds test. Godot 4.7.2 headless and editor verification are pending.
