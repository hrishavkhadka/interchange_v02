## 2026-12-15 — Junction Geometry Rebuild — Step 7D-B (Live graph-wide diagnostics)
**Commit:** pending user Godot 4.7.2 verification
**Files:** `scripts/core/junction_boundary_live_diagnostic_pipeline.gd`, `scripts/main.gd`, `scripts/tests/junction_boundary_live_diagnostic_pipeline_test.gd`, `docs/junction_boundary_live_diagnostics_step7d_b.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `docs/architecture.md`, `docs/junction_geometry_rebuild_plan.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Run the already-tested Step 6–7 calculation stages against the actual `RoadGraph` and feed matching snapshots into the Step 7D-A visualizer, without changing road or junction geometry.
**What:**
- Added deterministic read-only graph-wide orchestration for enumeration, geometry evaluation, candidate consolidation, boundary selection, setback placement, local setback constraints, adjacent-junction clearance, and cross-section calculation.
- Added exact topology prefiltering for adjacent junction pairs and fail-closed handling when an opposite endpoint is unresolved or its pipeline does not produce a complete B2 snapshot.
- Added caller-configured Inspector fields on `Main`; F3 runs a one-shot analysis and F12 toggles the resulting overlay. No search/extent/clearance policy defaults are invented.
- Added tests for options validation, empty/non-junction graphs, real three-approach and adjacent-junction graphs, duplicate IDs, read-only behaviour, and malformed forced-junction classification.
- Corrected result status so malformed/unresolved nodes are never reported as a clean `no_junctions` scan; all-failed junction runs report `analysis_failed`, partial runs report `partially_analyzed`.
**Tested:** Source inspection, reconstructed-baseline patch checks and whitespace checks only. Godot 4.7.2 headless tests and F3 inspection on representative real levels are pending user execution. The pipeline is read-only and always returns `ready_for_patch = false`.

## 2026-12-15 — Junction Geometry Rebuild — Step 7D-A2 (Interactive inspection viewport)
**Commit:** awaiting user confirmation; user reports the viewport looks good after the compatibility fixes
**Files:** `scripts/core/junction_boundary_debug_visualizer.gd`, `scripts/tests/junction_boundary_debug_visualizer_test.gd`, `scripts/tests/junction_boundary_debug_visualizer_demo.gd`, `scripts/tests/junction_boundary_debug_viewport_demo_test.gd`, `docs/junction_boundary_debug_viewport_step7d_a2.md`, `docs/junction_boundary_debug_visualization_step7d_a.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `docs/architecture.md`, `docs/junction_geometry_rebuild_plan.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Improve the synthetic Step 7D-A inspection scene so a user can navigate it and recognize a road, its lanes, boundary cross-section, candidate markers, and coordinate frame instead of interpreting an unlabelled collection of diagnostic strokes.
**What:**
- Matched the original game camera keyboard bindings: W/A/S/D camera-relative movement, Q/E rotation, R/F pitch, and T/G zoom; retained mouse-wheel zoom and middle-mouse pan. Added right-mouse orbit, Shift+right-mouse pan, Home reset, and V near-top-down as demo-only conveniences. Ctrl/Shift/Alt suppress keyboard camera motion just like the main OrbitCamera.
- Added a visibly contrasted dark-asphalt 10 m sloped synthetic road surface, two lane markings, lane labels, physical-port/boundary/direction labels, a lighter ground plane, ground grid, metre ticks, X/Y/Z axes, and an on-screen colour legend/navigation guide. This remains schematic demo geometry, not a generated project road or junction patch.
- Added F1-F9 toggles for the road surface, lane markings, grid, and six diagnostic categories, leaving number keys 1-9 free for the main game's road-type shortcuts. The renderer retains source stroke records when a category is hidden and rebuilds only the visible ribbons; stored and visible stroke counts are broken down by category in the HUD.
- Added `set_category_enabled()`, `get_category_visibility()`, `refresh_view_facing_ribbons()`, and a visible-stroke count in the renderer summary. Camera orbit refreshes ribbon orientation so strokes remain camera-facing after navigation.
- Added category-filter and demo-scene tests for camera activation, each WASD movement direction, Q/E yaw, R/F pitch, T/G zoom, modifier suppression, mouse pan/orbit, reset/top-down, F1-F9 visibility toggles, and the coloured RichTextLabel legend. Added this step reference and updated the workflow handoff.
**Tested:** User reported the headless command tests passed and accepted the F6 viewport appearance after the RichTextLabel compatibility correction. Commit/push status was not explicitly reported. No live graph pipeline, road mutation, junction patch, or connector construction is added.

## 2026-12-15 — Junction Geometry Rebuild — Step 7D-A (Read-only boundary diagnostics renderer)
**Commit:** pending user runtime and editor visual verification
**Files:** `scripts/core/junction_boundary_debug_visualizer.gd`, `scripts/tests/junction_boundary_debug_visualizer_test.gd`, `scripts/tests/junction_boundary_debug_visualizer_demo.gd`, `scenes/test_junction_boundary_debug_visualizer.tscn`, `scripts/main.gd`, `docs/junction_boundary_debug_visualization_step7d_a.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Make the Step 6–7 candidate and boundary calculations visually inspectable without connecting them to junction patch construction or mutating the road graph.
**What:**
- Added a read-only ImmediateMesh renderer for supplied per-node Step 7C cross-sections and optional Step 7A selection, Step 7B-A placement, and Step 6C consolidation snapshots.
- Draws candidate-side points and centreline projections, selected references and physical-port station guides, setback vectors/final boundary markers, road outer cross-sections, unique lane edges/centres, tangent arrows, and grade indicators.
- Draws rejected candidate source points/reasons, grade-separated candidate pairs, and rejected/not-evaluated approaches using distinct diagnostic colours. Numeric stations and rejection reasons remain accessible through `get_debug_summary()`.
- Integrated the visualizer node into the main scene, exposed result-injection/clear methods, and assigned F12 as an overlay visibility toggle. No automatic graph-wide calculation pipeline or project policy defaults are added in this increment.
- Added a headless renderer test and a synthetic Godot demo scene for an in-editor visual check. Added `docs/junction_boundary_debug_visualization_step7d_a.md` and updated the workflow handoff.
**Tested:** Source review and patch application checks only; Godot 4.7.2 runtime tests and the in-editor demo check are pending user verification. The increment is read-only; no road, node, curve, junction mesh, or lane connector is modified.

## 2026-12-14 — Junction Geometry Rebuild — Step 7C (Boundary cross-section calculation)
**Commit:** user confirmed tests passed and changes were committed/pushed
**Files:** `scripts/core/junction_boundary_cross_section_builder.gd`, `scripts/tests/junction_boundary_cross_section_builder_test.gd`, `docs/junction_boundary_cross_sections_step7c.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Convert the boundary stations accepted by both Step 7B-B1 local constraints and the complete Step 7B-B2 adjacent-junction scan into verified road/lane cross-section geometry, without constructing a junction patch.
**What:**
- Added read-only `JunctionBoundaryCrossSectionBuilder.build(...)`, requiring matching placement/enumeration/B1 snapshots and an explicit `adjacent_pair_scan_complete` flag with the full set of B2 results.
- Samples non-negative stations from the original `VirtualRoadPath` using true 3D arc length and evaluates negative stations on the finite inward tangent. Tangent-extension points are explicitly outside the native source curve and carry no native curve station/path-entry index.
- Validates current virtual-path entry lengths/continuity and rebuilds the live path to detect changed chain topology/profile termination; validates physical port/tangent identity, boundary segment/span/parameter metadata, live road-profile width/lane-count snapshots, and every lane's per-segment curve/UID/direction/source-index/offset/station/span mapping.
- Calculates road outer edges, lane centres/edges, ordered shared lane boundaries, signed grade and a right-handed cross-section basis. Lateral offsets remain horizontal at centreline elevation, consistent with existing road/lane geometry; no banking, shoulders, mesh, or materialization is included.
- Explicitly preserves missing references as not evaluated and rejected placements as rejected. B1 failures and B2 rejected/not-evaluated results block cross-section output. The result remains read-only and sets `ready_for_patch = false`.
- Added 32 test routines covering straight/curved/sloped/reversed paths, multiple lane layouts, waypoint and exact-waypoint sampling, negative tangent extensions, B1/B2 gates, stale path/profile/Bezier/lane snapshots, malformed B2 provenance/read-only records, and input immutability.
- Updated the architecture, rebuild plan, context handoff, and workflow guide.
**Tested:** User confirmed the focused and dependency Godot 4.7.2 tests passed and committed/pushed this increment. This increment is read-only; no in-editor check was required.

## 2026-12-14 — Junction Geometry Rebuild — Step 7B-B2 (Adjacent-junction boundary clearance)
**Commit:** user confirmed focused and dependency tests passed and committed/pushed
**Files:** `scripts/core/junction_adjacent_boundary_clearance_validator.gd`, `scripts/tests/junction_adjacent_boundary_clearance_validator_test.gd`, `docs/junction_adjacent_boundary_clearance_step7b_b2.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Complete the paired setback-constraint check that Step 7B-B1 deliberately deferred. A single junction's remaining path length is not the usable road gap between two adjacent junction boundaries.
**What:**
- Added read-only `JunctionAdjacentBoundaryClearanceValidator.validate_pair(...)`, accepting a Step 7B-A placement result plus its Step 6A enumeration snapshot for each of two distinct junction nodes.
- Matches adjacent approaches only when their `VirtualRoadPath` objects terminate at the opposite junction and contain the same live source `RoadSegment` objects in exact reverse order/direction, with matching segment lengths and mirrored cumulative 3D stations.
- Keeps parallel chains separate; spatially coincident but unrelated paths are never treated as the same continuous road. Ambiguous/asymmetric matches are rejected, non-adjacent paths are reported separately, and missing placements remain not evaluated.
- Calculates signed usable length as `L - max(0, s_A) - max(0, s_B)`. Negative stations are on the inward tangent and consume no physical road-chain length. Reports overlap separately from non-negative usable length, and always rejects a negative gap even when the overlap is smaller than the 1 cm minimum-comparison tolerance.
- Requires caller-supplied finite non-negative `minimum_adjacent_junction_clearance_m`; no project-wide threshold default is invented. The B2 result does not authorize cross-section construction.
- Added tests for reversed path matching, threshold equality, short gaps, overlap, exact boundary touch, sub-tolerance overlap, negative stations, multi-waypoint chains, parallel chains, non-adjacent paths, mismatched source identity, missing placements, invalid snapshots/options, and read-only behaviour.
- Updated the workflow handoff, architecture, rebuild plan, and current context.
**Tested:** User confirmed the focused and dependency Godot 4.7.2 tests passed and committed/pushed this increment. No in-editor check was required for this read-only calculation.

## 2026-12-14 — Junction Geometry Rebuild — Step 7B-B1 (Local setback constraints)
**Commit:** user confirmed tests passed and changes were committed/pushed
**Files:** `scripts/core/junction_boundary_setback_constraint_validator.gd`, `scripts/tests/junction_boundary_setback_constraint_validator_test.gd`, `docs/junction_boundary_setback_constraints_step7b_b1.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Add explicit, caller-configured bounds to the read-only Step 7B-A boundary stations without inventing project-wide thresholds.
**What:**
- Added a read-only validator requiring explicit `maximum_junction_extent_m` and `minimum_remaining_road_length_m` options. No production defaults are supplied because the rebuild plan leaves both policy values open.
- Measures junction extent as the absolute boundary station from the physical port, so both outward road consumption and negative tangent-side extent are bounded.
- Checks the remaining continuous virtual-path length from the boundary to the chain terminus. It preserves unplaced approach records as not evaluated and reports per-approach failures without discarding the original placement data.
- Explicitly reports adjacent-junction boundary separation as not evaluated and prevents the result from claiming readiness for cross-section construction. Paired boundary results are required for Step 7B-B2.
- Added tests for both constraints, equality boundaries, negative stations, combined failures, missing/invalid options, malformed records, duplicate IDs, read-only behaviour, and the explicit B2 deferral.
- Updated the workflow document, architecture, rebuild plan, context handoff, and this changelog.
**Tested:** User confirmed the focused and dependency Godot 4.7.2 tests passed and committed/pushed this increment. This increment is read-only; no in-editor check was required.

## 2026-12-14 — Junction Geometry Rebuild — Step 7B-A (Chain-based setback station placement)
**Commit:** user confirmed all focused and dependency tests passed on Godot 4.7.2
**Files:** `scripts/core/junction_boundary_setback_placer.gd`, `scripts/tests/junction_boundary_setback_placer_test.gd`, `docs/junction_boundary_setback_placement_step7b_a.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Apply the initial configurable setback to the selected Step 7A reference station and evaluate it on the actual continuous approach geometry, including compatible waypoint chains.
**What:**
- Added a read-only placer that computes `boundary_station_m = reference_station_m + setback_distance_m`, with an initial 2.0 m default and a non-negative configurable override.
- Evaluates negative stations on the finite inward tangent continuation and non-negative stations using `VirtualRoadPath.sample_at_distance()` with true 3D arc length. Setbacks can cross ordinary waypoints without modifying or absorbing them.
- Validates matching Step 7A/Step 6A node, approach, physical segment, endpoint, port, tangent, and path-length snapshots.
- Retains the selected candidate identity/kind and reports sampled position/tangent, source segment/span/parameter, crossed-waypoint count, remaining path length, and remaining first-segment length. Out-of-tangent and out-of-chain placements are rejected per approach.
- Added focused tests for default/configurable setback, waypoint-chain crossing, reversed traversal, negative tangent stations, tangent-to-path transition, path-end rejection, sloped 3D stationing, missing reference, invalid inputs, identity mismatch, and read-only guarantees.
- Updated the workflow handoff and included `docs/DEVELOPMENT_WORKFLOW.md` in the patch.
**Tested:** User confirmed the focused and dependency Godot 4.7.2 tests passed. This increment is read-only; no in-editor check was required. Local maximum-extent and minimum-remaining-road checks are implemented in Step 7B-B1; paired adjacent-junction boundary clearance is Step 7B-B2.

## 2026-12-14 — Junction Geometry Rebuild — Step 7A (Centreline projection and reference selection)
**Commit:** user confirmed tests passed and changes were committed/pushed on `junction-geometry-step7`
**Files:** `scripts/core/junction_boundary_candidate_selector.gd`, `scripts/tests/junction_boundary_candidate_selector_test.gd`, `docs/junction_boundary_candidate_selection_step7a.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Establish the prescribed per-approach reference-candidate selection before applying setback or constructing boundary cross-sections.
**What:**
- Added a read-only selector that independently projects each incoming/outgoing candidate side onto its own physical approach centreline. Offset-curve candidates use their source centreline Bezier span; finite port-tangent candidates use the approach's centreline outward tangent.
- Converted projections to continuous virtual-path station, preserving reversed native traversal, waypoint-chain stationing, the original candidate point, and lateral/perpendicular/elevation residuals.
- Applied the plan's exact rule: choose the furthest-inside candidate when any candidate lies in the physical port segment; otherwise choose the candidate nearest the physical segment interval, breaking ties by smaller perpendicular residual. Deterministic final ties prefer intersection, coincident interval, closest approach, then candidate ID.
- Only elevation-compatible candidates can be selected. Grade-separated candidates remain diagnostic; candidate kinds and lane-pair provenance remain distinct.
- Added tests for inside/outside selection, residual ties, tangent continuation, reversed traversal, waypoint-chain mapping, curved-centreline projection, grade-separated diagnostic passthrough, provenance, malformed candidate accounting, and invalid/empty inputs. Updated the plan, architecture, workflow handoff, and context.
**Tested:** User confirmed the focused Step 7A test and dependency regressions passed on Godot 4.7.2; the changes were committed and pushed on `junction-geometry-step7`. No in-editor geometry check was required.

## 2026-12-14 — Junction Geometry Rebuild — Step 6C (Candidate consolidation and validation)
**Commit:** user confirmed tests passed and changes were committed/pushed on the Step 6 development branch
**Files:** `scripts/core/junction_lane_candidate_consolidator.gd`, `scripts/tests/junction_lane_candidate_consolidator_test.gd`, `docs/junction_lane_candidate_consolidation_step6c.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `docs/DEVELOPMENT_WORKFLOW.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Validate the Step 6B candidate set and organize it across physical approach pairs without losing lane-pair-specific geometry or grade-separation information.
**What:**
- Added a read-only consolidator that checks candidate identity, lane/approach source ownership, movement roles, source span/tangent references, finite 3D positions, search-radius bounds, separation metrics, candidate-kind semantics, and elevation classification.
- Grouped accepted candidates by ordered incoming/outgoing approach pair while retaining every candidate and its lane-pair/geometry-pair provenance. Different lane pairs and repeated path visits are not spatially collapsed.
- Kept projected grade-separated intersections and coincident intervals in the diagnostic set with an explicit grade-separated classification; they are not treated as elevation-compatible.
- Added tests for grouping, preserved same-position candidates from different lane pairs, grade-separated projected coincidence, malformed provenance, search-bound rejection, metric mismatch, duplicate IDs, and direct compatibility with Step 6B-B evaluator output.
- Updated the rebuild plan, architecture, context handoff, and included `docs/DEVELOPMENT_WORKFLOW.md` in the patch.
**Tested:** User confirmed all Step 6C tests passed after correcting the same-position candidate test fixture. The increment is read-only; no in-editor check was required.

## 2026-12-12 — Junction Geometry Rebuild — Step 5D2 (Bounded curve/tangent closest pairs)
**Commit:** pending user commit
**Files:** `scripts/core/bounded_geometry_intersections.gd`, `scripts/tests/bounded_offset_curve_tangent_closest_pair_test.gd`, `docs/step5d2_curve_tangent_closest_pair.md`, `docs/step5d_curve_curve_closest_pair.md`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `CONTEXT.md`, `CHANGELOG.md`
**Why:** Complete the standalone bounded closest-pair calculations for both curve/curve and curve/tangent lane-offset approaches before lane-pair enumeration.
**What:**
- Added `closest_bounded_offset_curve_line_pair(...)`, using analytic projection onto a finite tangent station interval and bounded one-dimensional multi-basin minimization along a mathematical offset span.
- Reused Step 5B for validation and actual intersections. Added deterministic centre-nearest handling for straight parallel continua and Step 5B coincident projected intervals, including reversed direction and grade-separated projected coincidence.
- Enforced curve-parameter bounds, finite tangent stations, and the horizontal search disk for both pair positions. Preserved tangent grade and reported horizontal and vertical separation independently.
- Added regression coverage for interior and endpoint projections, bounds, radius, tangent grade, actual intersections, multiple minima, parallel/coincident continua, reversed direction, grade separation, and invalid input.
- Completed the Step 5D handoff documentation. Step 5D2 and Step 5A–5D1 regression tests were confirmed by the user on Godot 4.7.2.
- The solver remains one cubic span per call; `VirtualRoadPath` span enumeration/aggregation and live junction integration are not included. Step 6 lane-pair enumeration is next.
**Tested:** User confirmed the new Step 5D2 test and the previous Step 5 regression tests pass on Godot 4.7.2. No in-editor check was required because the code is calculation-only.

## 2026-12-12 — Junction Geometry Rebuild — Step 5D1 (Bounded curve/curve closest pairs)
**Commit:** pending user verification
**Files:** `scripts/core/bounded_geometry_intersections.gd`, `scripts/tests/bounded_offset_curve_closest_pair_test.gd`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `docs/step5d_curve_curve_closest_pair.md`, `CONTEXT.md`
**Why:** Add a reliable bounded closest-approach fallback for two mathematical lane-offset curves when no isolated intersection exists, especially for parallel/offset approaches.
**What:**
- Added `closest_bounded_offset_curve_pair(...)`, reusing Step 5C validation/intersection results and preserving actual intersections as actual intersections.
- For non-intersecting spans, samples a bounded two-parameter distance grid, identifies disconnected local-minimum components, and independently refines each component with bounded alternating golden-section minimization.
- Groups connected flat-minimum grid cells into one basin so parallel/coincident spans do not emit arbitrary collections of equally close pairs. The representative is selected nearest the search centre.
- Requires both positions in the pair to lie inside the horizontal search disk and respects both source Bezier parameter ranges. Reports horizontal separation, vertical separation, elevation compatibility, local minima, and search diagnostics.
- Added tests for parallel offsets and centre tie-breaking, true intersections, two disconnected endpoint minima, parameter bounds, search radius, grade separation, and invalid inputs.
- This substep is one source cubic span per side. Curve/tangent closest pairs and virtual-path multi-span aggregation remain later work. No live geometry/placement integration or in-editor check is included.
**Tested:** Source review, independent numerical grid checks for the parallel continuum and two-endpoint-minima fixtures, and patch-application verification only. Godot 4.7.2 runtime tests are pending user verification.

# Changelog

Append-only log of every phase commit. **Newest entries at the top.**

## 2026-12-12 — Junction Geometry Rebuild — Step 5C (Bounded offset-curve/offset-curve intersections)
**Commit:** pending user verification
**Files:** `scripts/core/bounded_geometry_intersections.gd`, `scripts/tests/bounded_offset_curve_curve_intersections_test.gd`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `CONTEXT.md`
**Why:** Add the lane-to-lane mathematical intersection primitive before enumerating incoming/outgoing lane pairs or constructing junction boundaries.
**What:**
- Added bounded XZ intersection queries between two mathematical offset Bezier functions, one cubic source span per side, using `OffsetCurveGeometry` as the authoritative position/derivative evaluator.
- Added uniform bounded sampling, chord bounding-box/closest-pair candidate seeding, damped two-parameter Newton refinement for transverse crossings, and nested bounded closest-distance refinement for tangent/nearly-parallel contacts.
- Retained multiple isolated intersections, ordered by curve A parameter and de-duplicated using both geometric position and both source parameters. Records preserve both 3D positions, span indices, Bezier parameters, lateral offsets, residual, junction-centre distance, and vertical-separation diagnostics.
- Added separate coincident/overlapping projected-interval classification with source interval and vertical-separation range; no arbitrary discrete roots or fabricated closest-pair fallback are emitted for coincident/parallel geometry.
- Enforced parameter-domain and search-radius bounds. Closest-pair fallbacks and virtual-path span aggregation remain later work.
- Added tests for straight and offset crossings, multiple roots, tangent contact, two close genuine roots, near misses, parallel offsets, coincident full/partial intervals, grade separation, parameter/radius bounds, elevation diagnostics, and invalid inputs.
- Corrected curve/curve candidate handling after the first Godot run: finite chord crossings are retained as shallow-angle root seeds, and candidate windows are narrowed to 0.25 sample-step padding so distinct nearby intersections are not collapsed by one closest-pair minimization. Tangencies without chord crossings still use the bounded minimizer; diagnostics and regression assertions distinguish the two paths.
**Tested:** Source review, independent numerical spot-checks, and patch-application verification only. Godot 4.7.2 runtime tests are pending user verification. No live road-building or rendering integration is included; no in-editor geometry check is required for this standalone utility.


## 2026-12-12 — Junction Geometry Rebuild — Step 5B (Bounded offset-curve/tangent intersections)
**Commit:** pending user verification
**Files:** `scripts/core/bounded_geometry_intersections.gd`, `scripts/tests/bounded_offset_curve_intersections_test.gd`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `CONTEXT.md`
**Why:** Add the first solver that intersects the project's mathematical lane-offset functions with finite tangent continuations, without relying on sampled render polylines.
**What:**
- Added bounded offset-curve/tangent intersection for one source cubic Bezier span, using the Step 1 `OffsetCurveGeometry` evaluator and the Step 5A finite tangent-path contract.
- Added parameter-interval sampling and numerical root refinement for ordinary crossings, stationary-point refinement for tangential contacts, and stationary-point interval splitting to detect two close roots within one coarse interval.
- Returns all distinct accepted candidates ordered by source parameter, retaining curve span/parameter, lateral offset, tangent station, source/tangent 3D positions, horizontal residual, search-centre distance, vertical separation, and rejection diagnostics.
- Enforces source parameter limits, finite tangent station limits, junction search radius, residual tolerance, and duplicate-root tolerance. Collinear/coincident intervals are distinguished from isolated intersections and checked against finite tangent/search bounds.
- Added standalone tests for straight/curved offsets, multiple intersections, close roots, tangency without sign change, near misses both between and exactly on coarse samples, finite bounds, endpoint hits, elevation, parallel non-intersection, coincident overlap/disjointness, and invalid inputs.
- Tightened root acceptance so the 1 mm residual tolerance only validates a refined result; it cannot promote a sub-millimetre near miss at a sampled stationary point or curve endpoint into an intersection.
- Fixed Step 5B tangential-contact detection: coalesce microscopic double-root splitting from Curve3D/Vector3 precision using a dedicated 0.1-micrometre contact tolerance, while preserving 0.5 mm near-miss rejection and genuine close-root pairs. Added off-sample and sampled tangency regressions.
**Tested:** Patch application and independent numerical spot-checks only; Godot runtime tests and in-editor checks are pending user verification. No live road-building or rendering integration is included, so no in-editor geometry test is required.

## 2026-12-12 — Junction Geometry Rebuild — Step 5A (Bounded tangent intersections)
**Commit:** pending user verification
**Files:** `scripts/core/bounded_geometry_intersections.gd`, `scripts/tests/bounded_geometry_intersections_test.gd`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`, `CONTEXT.md`
**Why:** Establish a small, independently testable bounded intersection foundation before adding curve/tangent and curve/curve solvers.
**What:**
- Added a finite tangent-path contract using an origin, 3D direction, and signed horizontal station bounds.
- Added bounded XZ tangent/tangent intersection with explicit finite-path and junction-radius rejection.
- Preserved both 3D path positions and reported vertical separation/elevation compatibility separately from horizontal intersection.
- Added a bounded closest-pair query for parallel, near-parallel, collinear, and non-intersecting finite paths. Parallel tie cases prefer the pair nearest the search centre.
- Kept actual intersections distinct from closest-pair fallbacks.
**Tested:** The user confirmed the new test and regression suite pass on Godot 4.7.2. No live road-building or rendering integration is included, so no in-editor geometry test was required.

## 2026-12-11 — Junction Geometry Rebuild — Step 4B2 (Physical footprint overlap)
**Commit:** pending user verification
**Files:** `scripts/core/road_segment.gd`, `scripts/core/road_geometric_interaction_detector.gd`, `scripts/tests/road_footprint_overlap_test.gd`, `docs/junction_geometry_rebuild_plan.md`
**Why:** Centreline crossings alone miss same-level interactions between parallel or laterally offset roads whose physical road surfaces overlap.
**What:**
- Extracted `RoadSegment.build_footprint_xz()` so cached existing-road footprints and proposed-road candidate footprints share the same cross-section and sampling convention.
- Added read-only polygon intersection detection with broad-phase bounds, connected overlap regions, area reporting, and configurable minimum area/effective-thickness filters to ignore boundary-contact slivers (0.25 m² and 0.05 m defaults).
- Added interior overlap elevation sampling by projecting XZ points to each road's baked centreline; classified same-level, grade-separated, and mixed-elevation overlap regions using the existing 5.0 m clearance policy.
- Added diagnostics for rejected segments, duplicate inputs, ignored slivers, unclassified regions, overlap area, vertical-separation statistics, and approach stations.
**Tested:** Source-level review and patch-application check only; Godot runtime tests are pending user verification.
**Follow-ups:** Verify parallel offset overlaps, perpendicular overlaps, grade-separated and mixed-elevation footprints, sliver filtering, then Step 4B3 existing-junction entry and nearby-junction separation.

## 2026-12-11 — Junction Geometry Rebuild — Step 4B1 (Centreline interaction candidates)
**Commit:** pending user verification
**Files:** `scripts/core/junction_interaction_detector.gd`, `scripts/core/road_geometric_interaction_detector.gd`, `scripts/tests/junction_interaction_detector_test.gd`, `scripts/tests/road_geometric_interaction_detector_test.gd`, `docs/junction_geometry_rebuild_plan.md`, `docs/architecture.md`
**Why:** Establish geometric road-interaction candidates before lane-offset intersections or junction construction, while keeping the calculation read-only.
**What:**
- Replaced the Step 4A segment-tangent fallback with safe `CurveMath` evaluation so zero-length fixture curves remain indeterminate without triggering Godot's zero-target-vector engine warning.
- Added coarse centreline crossing candidate detection with Bezier-curve refinement, distinct-crossing de-duplication, both source identities/stations, and local vertical-separation classification.
- Kept collinear/parallel near misses, physical footprint overlap, and existing-junction entry out of this substep for separate verification gates.
**Tested:** Patch application and source-level numerical checks only; Godot headless and in-editor tests are pending user verification.
**Follow-ups:** Step 4B2 physical footprint overlap, then Step 4B3 existing-junction entry and nearby-junction separation.

## 2026-10-22 — Phase 6 — Elevation (Bridges and Slopes)
**Commit:** `<sha>` — `Phase 6 — Elevation (Bridges and Slopes)`
**Files:** `scripts/build/road_builder.gd`, `scripts/build/build_settings.gd`, `scripts/ui/hud.gd`, `scripts/game/game_state.gd`, `scripts/core/road_ops.gd`, `scripts/core/road_segment.gd`, `scripts/core/road_node.gd`, `scripts/core/road_mesh.gd`, `scripts/sim/lane_graph.gd`, `docs/architecture.md`, `docs/decisions.md`, `docs/pitfalls.md`, `context.md`
**Why:** The game needed 3D elevation to support bridges, sunken roads, and overpasses, a core requirement for traffic puzzles.
**What:**
- Added `_current_elevation` and keyboard controls (`PageUp/Down`, `Shift+W/S`) for building at different heights. Added step size to `BuildSettings`.
- Enforced a 25% maximum grade for slopes in `RoadOps.is_placement_valid`.
- Enforced a 5.0m vertical clearance for overlapping roads (bridges).
- Updated `RoadSegment.cost()` to scale dynamically with average elevation.
- Added procedural pillar generation under elevated nodes, with cleanup on deletion.
- Fixed Move It tool to raycast correctly against 3D geometry, allowing selection and dragging of elevated nodes and segments.
- Implemented CS2-style height snapping: hovering over an elevated node/segment automatically adopts its elevation.
- Fixed tangent handle dragging to preserve Y-axis slopes (preventing wavy roads).
- Fixed `RoadMesh` generation to prevent road slabs from twisting like propellers on slopes, and applied correct slope normals for lighting.
**Tested:** Building elevated/sunken roads, bridging, grade limits, vertical clearance, Move It on elevated nodes, Alt-mirroring on sloped handles, save/load of elevated roads.
**Follow-ups:** Junction mesh clipping on slopes (Phase 7), Traffic Lights, Signage.

## 2026-10-19 — Phase 5 — Curve-aware Lane Generation & Simulation
**Commit:** `<sha>` — `Phase 5 — Curve-aware Lane Generation & Simulation`
**Files:** `scripts/sim/lane_graph.gd`, `context.md`, `CHANGELOG.md`, `docs/pitfalls.md`
**Why:** Lane generation for curved roads was broken at junctions because `_outward_dir` used the straight chord to calculate angles instead of the actual curve tangents. This caused incorrect lane trimming at junctions with curves.
**What:**
- Updated `LaneGraph._outward_dir` to sample the `Curve3D` tangent at the junction node rather than the straight chord.
- Confirmed that the minimum radius check in `RoadBuilder` prevents inner lanes from self-intersecting during offset generation.
- Verified that vehicle kinematics (`sample_baked`) correctly traverse the generated lane polylines.
**Tested:** Vehicles pathfind, drive, and turn at junctions connecting curved and straight roads. Lane trimming correctly matches the visual curves.
**Follow-ups:** Phase 6 (Elevation).

## 2026-10-19 — Phase 4/4 — Move It Tool & Save/Load Fix
**Commit:** `<sha>` — `Phase 4/4 — Move It Tool & Save/Load Fix`
**Files:** `scripts/build/road_builder.gd`, `scripts/ui/main_toolbar.gd`, `scripts/core/road_ops.gd`, `scripts/game/level_io.gd`, `context.md`, `CHANGELOG.md`, `docs/architecture.md`, `docs/decisions.md`, `docs/pitfalls.md`
**Why:** Players needed to adjust placed roads without rebuilding. Dragging segment middles allowed infinite handle growth, causing loops. Saving and reloading levels broke curves by converting them to polylines.
**What:**
- Added `Mode.MOVE`. Selecting a node/segment shows 3D gizmos for dragging.
- **Node Dragging:** Translates node and updates curve endpoints.
- **Handle Dragging:** Rotates handles, preserving magnitude. `Alt` mirrors to adjacent segments.
- **Segment Bowing:** Adds perpendicular offset to both handles (U-shape). Magnitude is mathematically clamped to `chord_len / 3.0` to make loops impossible.
- **Save/Load (v2):** `level_io.gd` now serializes exact `Curve3D` positions and in/out handles, preserving perfect Bézier geometry across reloads. Old v1 polyline saves fall back safely.
**Tested:** Node translation, handle rotation, bowing (with loop clamping), save/load curves and Move It on reloaded roads.
**Follow-ups:** Phase 5 (Lane Generation & Simulation).

## 2026-10-19 — Phase 4/4 — Move It Tool (Node/Handle/Segment Dragging)
**Commit:** `<sha>` — `Phase 4/4 — Move It Tool (Node/Handle/Segment Dragging)`
**Files:** `scripts/build/road_builder.gd`, `scripts/ui/main_toolbar.gd`, `scripts/core/road_ops.gd`, `context.md`, `CHANGELOG.md`, `docs/architecture.md`, `docs/decisions.md`, `docs/pitfalls.md`
**Why:** Players needed the ability to adjust placed roads (Move It mod style) to fine-tune interchanges without demolishing and rebuilding.
**What:**
- Added `Mode.MOVE` and a toolbar button.
- Clicking a node or segment selects it and shows 3D gizmos (spheres and lines) for the entity and its tangent handles.
- **Node Dragging:** Translates the node and shifts the connected curve endpoints. Handles translate automatically to preserve curve tension.
- **Handle Dragging:** Rotates the tangent handle around the node while preserving its magnitude. Holding `Alt` mirrors the rotation to the adjacent segment for smooth continuous roads.
- **Segment Bowing:** Adds a perpendicular offset to both handles, bowing the road without moving the endpoints.
- **Straight Road Support:** Synthesizes temporary handles for straight roads so they can be grabbed and dragged into a curve.
- **Validation:** On mouse release, the moved geometry is checked against other roads using `RoadOps.is_placement_valid`. If it collides, the move reverts automatically.
**Tested:** Node translation, handle rotation, bowing, Alt-mirroring, straight-to-curve dragging, invalid move reversion. Handles and nodes render consistently on straight and curved roads.
**Follow-ups:** Elevation (raised/sunken roads) for nodes and handles. Undo/Redo system for edits.

## 2026-10-19 — Phase 2 & 3/4 — Curve hit detection and preserving split
**Commit:** `<sha>` — `Phase 2 & 3/4 — Curve hit detection and preserving split`
**Files:** `scripts/core/road_ops.gd`, `scripts/build/road_builder.gd`, `scripts/build/snap_resolver.gd`
**Why:** Hitboxes used straight chords, allowing roads to be built over curves. Splitting a curve at a T-junction converted it back to straight lines. Absorbing waypoints near curves flattened them.
**What:**
- Implemented `_get_closest_point_on_curve()` in `RoadOps`. Snapping, hovering, and demolishing now project onto the actual `Curve3D`.
- `is_placement_valid` now samples curves into 5m segments to accurately detect collisions against curved geometry.
- `_split_existing_segment` now calculates the exact bake distance, and uses `CurveMath.slice` to create two perfect curved sub-segments.
- Fixed `_absorb_waypoint` curve detection. It now checks handle lengths instead of `point_count` (since our curves are 2-point cubics).
- Absorbing a waypoint on a curve now builds a 3-point spline (`other_a → w → other_b`) preserving the original tangents. The splitter then slices this smoothly.
**Tested:** Snapping and building over curves. T-junctions on curves remain curved. Absorbing waypoints near curves preserves the curve and moves the junction smoothly.
**Follow-ups:** S-curve preview degeneracy (Phase 4), Move It tool (Phase 4).

## 2026-10-19 — Phase 1/4 — Curve geometry and builder
**Commit:** `<sha>` — `Phase 1/4 — Curve geometry and builder`
**Files:** `scripts/build/road_builder.gd`, `scripts/core/road_node.gd`, `scripts/core/curve_math.gd`, `scripts/core/road_graph.gd`
**Why:** The initial curve implementation created polyline approximations instead of Beziers, lacked straight-preview updates, placed junctions at waypoints, caused node-mesh desync on snapped curves, and allowed broken mesh inversion on sharp curves.
**What:**
- Fixed curve construction: C-curves use quadratic control points with a 0.5522 factor for perfect circular arcs. S-curves use proper cubic handles.
- Fixed `_update()` to render straight road previews (added missing `STRAIGHT_END` stage).
- Added exact tangent checks in `RoadNode.is_pass_through()`, ensuring tight curves remain waypoints rather than junctions.
- Upgraded `CurveMath.slice()` to guarantee perfect start/end tangents, eliminating the mesh/node desync that caused invisible remnants (A1/A2/A3).
- Added minimum radius validation. If the curve turns tighter than `half_width + 1.5 * lane_width`, the preview turns red and placement is blocked.
- Centralized placement validation to `_is_placement_valid()` to ensure red previews cannot be placed.
- Reduced curve waypoint density to 16 lanes (~51m). Equalized spacing so there are no tiny remnant segments.
- Enabled demolishing of tiny segments.
**Tested:** C-curves, S-curves, straight roads. Snapping works relative to the previous point. Free-placed points no longer shift. Tight curves do not become junctions. Red previews block placement. Demolish cleans up completely. Mesh perfectly aligns with waypoints.
**Follow-ups:** Curve-aware hit detection (Phase 2), curve-preserving splitting (Phase 3), Move It tool (Phase 4).




## Entry format

```
## YYYY-MM-DD — Phase N/M — Short title
**Commit:** `<sha>` — `<header line>`
**Files:** `path/a.gd`, `path/b.gd`, `docs/...`
**Why:** one-line reason this phase existed
**What:**
- concrete change 1
- concrete change 2
**Tested:** what passed in-game, and how
**Follow-ups:** known remaining issues (or "none")
```

---

<!-- No phases committed yet. First entry appears below once Phase 1/4 passes the in-game test protocol. -->

- Step 5C tangent-contact deduplication: merge duplicate non-crossing tangent candidates discovered from adjacent sample cells, retain the lowest-residual contact, and preserve strict deduplication for transverse roots.


- Step 5C classification follow-up: separate the strict tangency label threshold (0.0001 tangent sine) from the broader near-parallel numerical refinement threshold (0.01). Shallow true crossings continue to use robust near-parallel refinement but are not labelled tangencies. Expose the applied classification threshold in result diagnostics and test it.


## Step 5C tangent deduplication correction

- Preserve `chord_crossing_seed` on each accepted intersection. Flat tangencies can produce several non-crossing chord-pair candidates whose refined tangent-sine values straddle the strict classification threshold; deduplicate this family by half-sample-cell parameter proximity regardless of the final tangent label. Prefer a correctly classified tangent representative, then the lowest residual.
- Keep chord-crossing candidates on the strict position/parameter duplicate path so distinct genuine transverse roots remain separate.
- Extend regressions to verify seed provenance on tangent and close-crossing outputs.


## Step 5C chord-crossing evidence association correction

- Associate each refined curve/curve result with finite-chord crossing seeds from the same local source-parameter neighborhood (both parameters within half a sample cell). A chord approximation can cross at a slightly shifted parameter from its underlying Bezier root, so the best refined candidate may originate from a non-crossing chord pair even when the actual root has nearby crossing-chord evidence.
- Keep the parameter association local enough that the two close-root regression intersections retain separate seed evidence. Expose `nearby_chord_crossing_seed_count` per intersection and `locally_associated_crossing_evidence_count` in query diagnostics.
- Extend the close-root regression to verify both roots are individually associated with nearby crossing seeds.


## Step 5C shallow chord-crossing seed correction

- For finite sampled chords that genuinely cross, initialize the curve/curve refinement from their direct 2D line-intersection fractions instead of the closest-segment-pair result. The latter deliberately treats sufficiently small determinants as parallel, which can give a poor seed for shallow yet real chord crossings.
- Continue using closest-pair fractions only for non-crossing chord candidates. Expose the actual refinement seed parameters on accepted results for diagnostics.
- Keep local crossing-evidence association bounded by half a parameter sample step on BOTH source curves, preserving independent evidence for the two close-root regression intersections.


## Step 5D1 parallel-continuum selection correction

- Resolve straight, parallel offset spans with overlapping longitudinal projection intervals analytically instead of relying on coordinate descent along a flat diagonal minimum valley.
- Select the common longitudinal station nearest the junction/search centre, invert each span's monotonic offset-station mapping to recover Bezier parameters, and preserve both 3D positions and vertical separation.
- Keep curved, non-parallel, non-monotonic, and non-overlapping spans on the general bounded multi-basin solver.
- Add a reversed-span regression to verify direction-independent centre selection.


### Step 7D-A visual rendering correction (pending user verification)
- Replaced one-pixel ImmediateMesh line primitives with camera-facing triangle ribbons for a legible diagnostic overlay.
- Made the synthetic demo camera explicitly current after entering the scene tree and changed to an orthographic framing.
- Populated missing demo diagnostic fields and changed unavailable/non-finite optional metrics to `null` instead of `NaN`.
- Added headless checks for render-mesh vertex counts and null handling.


## Step 7D-A2 camera-binding and colour-legend follow-up (pending user verification)
- Matched camera keyboard bindings to the main game's `OrbitCamera.gd`: W/A/S/D camera-relative movement, Q/E yaw, R/F pitch, and T/G zoom. Corrected the WASD movement direction by deriving forward/right from the active camera basis, flattening Y, and applying the same signs as the main camera.
- Matched modifier handling so Ctrl, Shift, or Alt suppresses keyboard camera navigation and does not steal modified shortcuts. Preserved middle-mouse pan and mouse-wheel zoom; right-drag orbit, Shift+right-drag pan, Home reset, and V top view remain demo-only conveniences.
- Moved demo visibility toggles from number keys to F1-F9 so the main game's 1-9 road-type bindings remain unobstructed.
- Replaced the plain HUD Label with a BBCode-enabled RichTextLabel and rendered each diagnostic colour name in its corresponding colour.
- Expanded viewport headless tests for each movement direction, rotate/tilt/zoom binding, modifier suppression, function-key toggles, and coloured legend rendering.


## Step 7D-A2 — main-game camera binding and coloured legend follow-up (pending user verification)
- Corrected WASD direction and movement model to match the original `scripts/camera/orbit_camera.gd`: continuous camera-relative forward/right movement based on the flattened active-camera basis. W moves along `-camera.basis.z`, S reverses it, A moves opposite `camera.basis.x`, and D follows it. Pan speed scales with the demo orthographic size for precision.
- Added the original Q/E yaw, R/F pitch, and T/G zoom key bindings. Mouse wheel zoom and middle-mouse pan remain. Ctrl/Shift/Alt suppress camera keyboard navigation, matching the main camera.
- Kept right-drag orbit, Shift+right-drag pan, Home reset and V near-top-down as demo-only conveniences. Moved display toggles to F1-F9 so number keys 1-9 remain free for main-game road-type selection.
- Replaced the legend's plain text with a BBCode-enabled RichTextLabel and colour-coded all diagnostic colour names. Added headless coverage for direction, rotation, tilt, zoom, modifiers, function-key toggles, and legend markup.


## Step 7D-B live diagnostic follow-up

- Attributed one-sided B2 reverse-path rejection records to candidate local approaches without invalidating an unrelated opposite-side junction. Unknown candidate approach IDs remain fail-closed.
- Added regression coverage for unmatched, ambiguous, and unknown reverse-path candidate attribution.
- Lifted diagnostic strokes 0.18 m in render space, preserving normal depth testing, to reduce z-fighting with road/junction surfaces.
- Added all-diagnostic world bounds and automatic camera framing after F3; F4 refits after manual navigation.
- Rebuilds camera-facing ribbons as the camera moves.
- Added OrbitCamera focus-on-bounds test.

## Step 7D-B — live graph-wide diagnostic orchestration (implementation prepared)

- Added `JunctionBoundaryLiveDiagnosticPipeline` to run the read-only Step 6A → 6B-B → 6C → 7A → 7B-A → 7B-B1/B2 → 7C chain over a snapshot of actual `RoadGraph.nodes`.
- Adjacent B2 scans use exact virtual-path endpoint topology to select possible junction pairs, then rely on the existing reverse-source-chain validator. Incomplete/indeterminate adjacent junction pipelines prevent affected cross-sections from being treated as accepted.
- Added exported, caller-configured values on the Main scene root and an F3 one-shot analysis action. F12 continues to toggle the populated overlay. The graph search is not run every frame.
- Added read-only pipeline tests for required settings, empty/non-junction graphs, a real three-approach junction, adjacent junction-chain detection, duplicate IDs, and graph/source-curve immutability.
- Requires Godot 4.7.2 headless tests and an F3 inspection on an actual saved level. No road, node, Curve3D, mesh, or connector is modified; `ready_for_patch` remains false.


## Step 7D-B live-level diagnostics follow-up

- Step 7C now attributes one-sided B2 reverse-path rejection records through `candidate_reverse_approach_ids`. Empty candidate lists do not invalidate an unrelated approach at the opposite junction; ambiguous candidates are explicitly rejected and unknown IDs remain fail-closed.
- Added regression cases for one-sided empty, ambiguous, and unknown reverse-approach IDs.
- Diagnostic stroke endpoints are lifted 0.18 m along world-up in render space only; normal depth testing remains enabled to reduce z-fighting without making the overlay visible through unrelated geometry.
- Added all-stroke world-space bounds, camera-motion ribbon refresh, automatic fit after F3, and F4 re-fit.
- Added multi-node/elevated diagnostic bounds coverage and an OrbitCamera focus-bounds test.
