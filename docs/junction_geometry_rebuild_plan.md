# Junction Geometry Rebuild — Planning and Implementation Specification

**Status:** Steps 1–3, Step 4A–4B3, Steps 5A–5D2, Steps 6A–6C, and Steps 7A–7C have been user-verified on Godot 4.7.2. Step 7D-A/A2 synthetic diagnostic viewport is user-inspected. Step 7D-B live graph-wide read-only orchestration is running on a real saved level; the latest run completed 13 of 14 junctions, with one Step 7C failure from one-sided B2 approach attribution. Its attribution/render-lift/auto-framing follow-up is awaiting user verification. No final junction patch, connector, or road modification is constructed.
**Source snapshot used for this implementation sequence:** uploaded project snapshot `c4b1f674a66a06d415170d35e55769a2ec7b3211`, incrementally reconstructed with the user-verified Step 5D1 parallel-continuum fix and the Step 5D2A/5D2B patches.
**Important:** The plan describes the overall target architecture. A checked `[x]` item has passed its stated verification gate. Calculation-only steps are not connected to live road building until explicitly stated.

## 1. Objective

Replace the current fragile, sample-driven junction calculations with a consistent geometry layer that can answer, independently of rendering:

- whether roads form a junction and which approaches belong to it;
- where each lane's mathematical offset path is;
- where incoming and outgoing lane paths intersect or come closest;
- where each approach's junction boundary should be placed;
- how junction boundaries and lane connectors should be constructed;
- whether nearby junctions are distinct, connected, or must be merged.

The implementation must be incremental. Each step must have a narrow scope, deterministic tests, visible diagnostics where geometry is involved, and an explicit pass/fail gate before the next step begins.

## 1.1 Current source observations (reconstructed Phase 4D tree)

These are observations from the uploaded project snapshot plus the discussed Phase 4C/4D patches, not assumptions about any unuploaded local edits:

- `LaneBuilder.build_lane_curve()` samples the centreline by baked distance, approximately one sample every 2 m, estimates the horizontal tangent with a `DELTA` of 0.2 m, shifts the samples laterally, and stores the result as a point-only `Curve3D`.
- `RoadMesh` similarly builds road-side surfaces from sampled cross-sections (approximately 2 m spacing, with a minimum sample count). This visual sampling can remain initially.
- `JunctionBoundaryCalculator` currently reduces each approach/entry-exit role to its extreme lane records. It estimates each lane tangent from the physical endpoint and a sample about 0.35 m inward; it does not evaluate all lane pairs over continuous multi-segment approach paths.
- The current boundary selector chooses the smallest positive station among intersections on the segment (the candidate nearest the junction-side edge), not the furthest-inside candidate now specified in Section 7. The current outside-segment choice is based on the absolute projected station.
- The current parallel fallback constructs a virtual point using a width-scaled flare (`PARALLEL_BOUNDARY_FLARE_FACTOR = 1.25`). That can make a straight-through offset patch too long. The planned closest-pair candidate must replace this heuristic rather than merely retune its multiplier.
- Current per-port trim is capped at 40% of one segment. This prevents the agreed boundary station from naturally traversing a chain of compatible segments and must be reconsidered when chain-based boundary stations are implemented.
- `JunctionMesh` derives a convex hull from endpoint and trimmed cross-sections, then fills it with a centroid triangle fan. This is not a true concave/compound junction perimeter.
- Step 2 replaces the approximate slicer with true 3D arc-length mapping and exact De Casteljau subdivision across all intersected source spans. The user reports that Step 2 headless and in-editor checks passed; the geometry foundation is now verified in the project.
- `LaneGraph._make_transition()` creates a cubic with the same `distance / 3` handle length at both ends, then samples it into a point-only `Curve3D`. Connector-handle quality is a later stage, after boundaries are trustworthy.
- `RoadNode.is_pass_through()` currently uses an outward-direction angle threshold of 150 degrees (up to 30 degrees deviation from straight). The proposed 15-degree junction-formation criterion is a new classification policy and must be implemented deliberately, without applying it between segments of the same continuous road.

## 2. Guiding architectural decisions

### 2.1 Separate topology, calculation geometry, and rendering geometry

Use three distinct layers:

1. **Road topology:** `RoadGraph`, `RoadNode`, and `RoadSegment` describe connectivity and road ownership.
2. **Calculation geometry:** mathematical Bezier evaluation, lane-offset functions, virtual approach chains, tangent extensions, intersections, closest approaches, and boundary stations.
3. **Rendering geometry:** the existing multipoint `Curve3D` data, mesh vertices, UVs, lane surfaces, and junction triangles.

The calculation layer must not depend on the density of the rendered polyline. Rendering may continue to use sampled points and triangles; it must consume geometry decisions produced by the calculation layer.

### 2.2 Do not fit offset Beziers as the source of truth

A constant offset of a cubic Bezier is generally not another exact cubic Bezier. We will therefore evaluate offsets directly from the original centreline cubic and its derivatives. We do **not** need adaptive Bezier approximations for offset calculations.

For a centreline `C(t)` in the horizontal XZ plane:

- `T(t)` is its normalized horizontal tangent;
- `R(t) = T(t) × UP` is the right-hand unit normal, matching the existing lane-offset sign convention;
- `d` is the signed lateral lane/edge offset;
- `O_d(t) = C(t) + d R(t)` is the offset position, with the centreline's Y value retained.

The offset derivative is calculated analytically by differentiating the normalized tangent and normal. This supplies an accurate offset tangent without estimating it from two baked samples. A degenerate horizontal tangent or offset cusp must be reported as invalid rather than silently inventing a direction.

### 2.3 Preserve the existing visual representation initially

Do not rewrite road mesh generation, textures, or lane visual tessellation as part of the first geometry work. Keep their multipoint representation until the calculation layer is independently tested. Later visual changes should be driven by a demonstrated need, not bundled into the mathematical rewrite.

### 2.4 No topology mutation just to obtain geometry

Use virtual chaining of compatible road segments through ordinary waypoints to evaluate a continuous approach. Do not absorb waypoints merely to make an intersection calculation possible. Absorption is a later topology/materialization operation, performed only when the calculated junction boundary actually consumes a waypoint or when the graph needs a structural simplification.

## 3. Junction detection and membership

Junction detection must happen before lane-pair intersection and boundary calculations. It determines the interaction being calculated and prevents two nearby but unrelated intersections from being treated as one.

### 3.1 Potential interaction types

When a road is placed or edited, search for nearby graph geometry and identify these candidate interactions:

1. **Explicit endpoint attachment:** a new endpoint attaches to an existing endpoint, waypoint, or junction port.
2. **Same-level centreline intersection:** the new road crosses or intersects an existing road away from an endpoint.
3. **Same-level physical footprint overlap:** the road surfaces overlap sufficiently to represent a real connection or collision.
4. **Directional change between independent approaches:** the deviation from a straight-through continuation exceeds the junction angle threshold.
5. **Offset pass-through:** two nominally straight, same-type approaches share a logical connection but their physical ports, road edges, or lane positions do not align within continuity tolerances.
6. **Road-profile/type transition:** connected approaches have incompatible road types, lane layouts, lane widths, or other profile properties. Working policy: treat this as a junction/transition region even if the centreline directions align; confirm the exact compatibility rules before implementation.
7. **Existing-junction entry:** a new endpoint or road footprint enters an existing junction's permitted attachment region. This should extend that junction, not create an unrelated nearby one.

Being close to another road is not, by itself, enough to create a junction.

### 3.2 Angle convention

Measure the angle between the two **outward-facing approach directions** at their interaction. Opposing vectors represent a straight-through continuation. Define:

`deviation_from_straight = 180 degrees - angle_between_outward_vectors`

The proposed initial threshold is **15 degrees**: an independent-approach connection with a deviation greater than this is junction-forming. This must not be applied between consecutive segments of the same continuous road through an ordinary waypoint. The value should be a named setting, not a hidden literal.

### 3.3 Elevation compatibility

Perform horizontal interaction detection in XZ, but validate elevation at the actual candidate interaction location before creating a junction. A bridge/underpass crossing must not connect merely because its top-down footprints overlap. The exact allowable vertical difference and how to evaluate sloped approaches at the interaction point remain configuration decisions to finalize before this stage is integrated.

### 3.4 Junction membership

A road approach belongs to a junction when it has an explicit graph attachment to that junction, or when a valid same-level road interaction has been committed into that junction. A junction owns its logical reference position, connected approaches/ports, calculated boundary stations, patch, and lane connections.

A road segment may have different junction memberships at its two endpoints. Membership must therefore be associated with a segment endpoint/approach (and, where needed, a segment interval), not globally assigned to the whole segment.

### 3.5 Keep nearby junctions separate

Do not group junctions merely because their centres or tentative boundary polygons are close. Keep two junctions separate when a real road section or independent network connection exists between them. Do not merge them solely because their generated patches overlap.

Merge two junction entities only when same-level connectivity and the actual physical interaction area demonstrate that they are one continuous intersection, with no meaningful road section separating them. Where two distinct junctions are close, constrain their boundary extents so that a usable connecting road section remains. The minimum usable section length and exact merge test are still to be selected.

## 4. Continuous approach and lane-offset geometry

### 4.1 Single-segment offset evaluation

A `RoadSegment` stores a `Curve3D`. Each adjacent pair of Curve3D control points defines a cubic span:

- `P0`: first point position;
- `P1`: first point plus its outgoing handle;
- `P3`: next point position;
- `P2`: next point plus its incoming handle.

Evaluate the cubic position, first derivative, and second derivative at parameter `t`. Calculate the horizontal offset and its derivative from those values. Lane and road-edge offsets use the same evaluator with different signed lateral distances.

### 4.2 Lane paths at junction ports

For each road approach, generate the mathematical offset path for every lane that participates in an incoming or outgoing movement. Use the untrimmed source centreline and lane offset, not the rendered/truncated lane polyline.

Where a lane's physical segment ends at the junction, continue its offset path into the junction using the tangent of the mathematical offset at that physical port. The continuation is finite and bounded by the maximum junction search/attachment extent; it is not an infinite line.

The visible lane may remain trimmed at its junction boundary. Calculation geometry must remain independent of that trim to avoid circular boundary calculations.

### 4.3 Virtual chaining through waypoints

Compatible degree-two ordinary waypoint segments should be treated as one virtual continuous approach. The chain preserves each segment's actual Bezier geometry and parameter range. A chain stops at a real junction, forced/auto-promoted junction, entry/exit, labelled or demand node, road-profile transition, incompatible oriented lane configuration, invalid endpoint registration, or incompatible physical/elevation port boundary.

An eligible chain waypoint must be explicitly marked as a waypoint, have exactly two registered segment ends, remain unforced and unlabelled, have no entry/exit or demand role, and have physical ports aligned with each other and the logical waypoint centre. The chain builder must **not** use `RoadNode.is_pass_through()` as its eligibility test: that method also applies a straightness-angle cutoff, which would incorrectly stop a curved same-road path at a sharp bend. Geometry continuity is determined by topology/profile/port compatibility, not by the bend angle at an ordinary waypoint.

The chain is built read-only from a chosen physical endpoint and traverses away from that endpoint. Each entry stores its source segment, native traversal direction, true 3D arc-length interval, and cumulative path station. Sampling at a station returns the exact source-segment position and a tangent oriented in virtual-path travel direction. At an internal waypoint station, sampling is right-continuous and selects the next segment; the final path station selects the final endpoint. For a reversed source segment, the native curve distance and tangent are reversed, and the right-offset sign is inverted for future lane-offset evaluation.

A straight-through road with several waypoints can therefore supply offset geometry beyond the first segment adjacent to the junction. Curved chains are also supported; their local tangent changes naturally as the chain advances. The chain does not smooth a genuine tangent discontinuity, absorb waypoints, alter graph connections, reverse source curves, or replace rendering geometry.

### 4.4 Exact curve preservation

Step 2 completed this prerequisite: `CurveMath.slice()` now uses true 3D arc-length mapping and exact De Casteljau subdivision, including slices that cross multiple source spans. The user has confirmed the console tests and in-editor split/save-load checks passed. Virtual chains can therefore retain each original source segment and sample it without refitting or altering its geometry.

## 5. Lane-path candidate generation

For each junction, enumerate the incoming lane paths and outgoing lane paths belonging to different approaches. Preserve approach, segment, endpoint, lane index, travel direction, and candidate-type metadata for every result.

Candidate geometry types:

1. **Offset-curve / offset-curve intersection:** both paths are defined by their source cubic offsets.
2. **Offset-curve / tangent intersection:** one lane path has reached its physical port and is continued by its endpoint tangent.
3. **Tangent / tangent intersection:** both paths are in their finite tangent continuations.
4. **Bounded closest approach:** used when paths do not intersect, especially for parallel or nearly parallel offsets.

Do not restrict the calculation to only the two outermost lanes. The agreed direction is to consider all relevant incoming/outgoing lane pairs; if later profiling shows this is excessive, optimize the candidate enumeration without changing its geometric meaning.

## 6. Bounded intersections and non-intersecting paths

### 6.1 Bounded solve, not infinite intersection followed by clipping

All curve and tangent searches operate within a finite region around the logical junction and within finite approach-chain/tangent limits. Do not calculate a remote or infinite intersection and then drag it back into the junction.

For curve/curve intersections, use a staged numerical method: coarse bounded interval subdivision, candidate interval detection, then numerical refinement and residual validation. Retain multiple valid intersections with their parameters. For curve/line and line/line, use their corresponding bounded solvers.

Every candidate must pass:

- parameter/extension bounds;
- geometric residual tolerance;
- elevation classification (grade-separated projected candidates remain diagnostic records and are never eligible as same-level connections);
- maximum junction extent;
- approach ownership checks.

### 6.2 Parallel and non-intersecting paths

Parallel tangent lines have no finite intersection. Do not fabricate a distant intersection or apply an arbitrary width-scaled flare as though it were real. Calculate a bounded closest pair of points instead and retain both points, their separation, and the fact that this is a closest-approach candidate.

For curved paths that do not intersect, use the bounded closest-pair calculation only where it is meaningful to the relevant approaches. The exact rule for selecting the representative closest pair (junction-centre reference, approach direction, and maximum separation) must be finalized in the intersection-design step.

A missing intersection for one lane pair does not automatically invalidate the whole junction. Reject or restrict placement only when a required approach/boundary cannot be constructed within the allowed region or when the resulting geometry violates the junction limits.

## 7. Boundary candidate selection and placement

This section records the agreed selection rule. It replaces the current implementation's “nearest-to-port” selection where that differs.

### 7.1 Coordinate for each approach

For each physical approach port, define an outward coordinate along its continuous approach path:

- station `s = 0` is the physical road-end cross-section at the junction;
- positive `s` travels away from the junction and into the road;
- negative `s` travels into the junction along the finite tangent continuation.

Project each candidate onto the **road-centreline approach tangent/path** for station selection. Keep the original two-dimensional candidate point and its lateral/perpendicular residual as separate data.

### 7.2 Select one reference candidate per segment/approach

1. If one or more valid candidates project inside the physical target segment, choose the candidate **furthest inside that segment** (the greatest positive station measured from the junction-side physical end).
2. If no valid candidate lies inside the physical segment, project its station onto the centreline tangent and choose the candidate with the smallest longitudinal distance to the physical segment interval `[0, segment_length]` (distance to the junction-side edge for a negative station, or to the far edge for a station beyond the segment). If tied, choose the smaller perpendicular/lateral residual.
3. Actual intersections and closest-approach fallbacks remain distinguishable. The implementation must not silently treat a closest pair as a true intersection.
4. Candidate selection is per approach/segment; one side's candidate must not be reused as though it were the other side's physical boundary point.

### 7.3 Place the boundary

Starting from the selected reference station, move **outward from the junction and into the road** by a fixed setback distance `D` along the continuous approach chain (finite tangent → current segment → subsequent compatible segments as needed). Evaluate the actual centreline/offset path at that resulting station and construct the boundary cross-section using its local tangent and road width.

The previous Phase 4A/4C/4D value of 2.0 m is the initial proposed default for `D`, not an unchangeable constant. It must be validated in the debug overlay and made configurable. Do not retain the old 40%-of-one-segment cap as an unexplained substitute for the agreed chain-based setback. Replace it with explicit maximum junction extent, minimum remaining road length, and adjacent-junction separation constraints.

If the boundary station crosses an ordinary waypoint, the geometry layer must still evaluate it correctly. Materializing that boundary into the road graph may require splitting/absorbing the consumed waypoint, but that topology operation occurs only after the calculated station has been accepted.

## 8. Junction patch construction

The selected boundary cross-sections define the approach openings. The patch must connect those openings with a valid perimeter and triangulation.

The current `JunctionMesh` takes endpoint/trimmed cross-section points, builds a convex hull, and fans triangles from a centroid. This is a known limitation: it can overfill concavities and make compound or closely spaced junctions visually wrong. The target design should construct the actual perimeter from the approach boundary edges and suitable connecting boundary curves, then triangulate that polygon robustly. It must detect self-intersections, collapsed edges, inverted winding, and overlap with neighbouring junctions.

The exact perimeter-connection algorithm and triangulation approach remain to be selected after boundary stations are verified independently.

## 9. Lane-transition construction

Only after the approach boundaries are correct should the lane connectors be rebuilt/tuned.

Each connector must use:

- exact lane positions at its start and end boundary;
- mathematical offset tangents at those endpoints;
- an independently selected handle length at each end (not one shared `distance / 3` value by default);
- curvature/turning constraints to prevent loops and excessive curvature;
- lane ordering and conflict checks to prevent unintended crossings.

The current lane graph and arc-approval algorithm should be preserved initially. Replace only connector geometry generation after the new boundary and endpoint data have passed visual tests.

## 10. Waypoint absorption and topology lifecycle

Virtual chaining is the normal mechanism for geometry calculations. Absorption is not a prerequisite for calculating an extended junction.

Absorb only ordinary degree-two pass-through waypoints whose adjacent segments have compatible road profiles and whose geometry can be preserved exactly. Never automatically absorb forced junctions, entry/exit nodes, labeled/demand nodes, road-type/profile transitions, or offset physical ports that are actually junctions.

If a calculated junction boundary consumes an intermediate waypoint, materialize the accepted geometry by a dedicated, validated operation. Preserve the original cubic geometry exactly (using exact subdivision/curve concatenation where applicable), update endpoint membership, lane graph, costs, pillars, caches, and save/load data atomically. A failed absorption must leave the original network unchanged and must not silently straighten a curved road.

## 11. Snapping, placement, and editing integration

These issues must be addressed after the geometric model is stable, but they remain explicit requirements:

- Node/waypoint/junction-centre snapping must remain reliably available near junctions.
- Lane snapping must remain available along approach offsets and inside junction patches; node and lane snap targets need a deliberate, visible priority rule rather than dead zones that make targets disappear.
- Lane connector arcs remain selectable as their own targets.
- A new segment may attach when its endpoint is inside the valid 3D junction attachment volume, preserving the cursor's offset physical port.
- Starting a new road inside an existing junction must not require an artificially long segment. Permit only overlap that is genuinely contained in the selected junction's attachment region; do not relax unrelated road collision checks.
- Placement preview validity and commit-time target materialization must use the same classification and validation rules.
- Short road sections between adjacent junctions must be protected by an explicit minimum usable length, not accidental minimum road length or broad overlap exceptions.

## 12. Working implementation sequence

Each numbered step is a separate review/test milestone. Do not bundle later stages into earlier patches.

### Step 0 — Baseline and regression capture

- Confirm the user's actual current branch/commit and working tree before applying code.
- Reproduce or document the current Phase 4D behavior with fixed test layouts.
- Capture current diagnostic output for snapping, junction boundaries, short-arm rejection, and lane connectors.
- Add a debug view/diagnostic format before complex geometry work, without altering geometry behavior.

### Step 1 — Pure offset-curve evaluator (first implementation step)

- Add a standalone helper that evaluates one cubic span's exact centreline position, first/second derivatives, right normal, offset position, and offset tangent.
- Match the existing `RoadType.lane_right_offset()` and `LaneBuilder` sign convention exactly.
- Add headless deterministic tests for straight offsets, positive/negative offset signs, zero offset, curved offsets, derivative accuracy, endpoints, and degenerate horizontal tangents.
- Do not connect it to `LaneBuilder`, `JunctionBoundaryCalculator`, snapping, meshes, or lane arcs yet.

### Step 2 — Exact cubic subdivision and parameter/arc-length mapping

- [User verified] Replace the approximate `CurveMath.slice()` with true 3D arc-length mapping and exact De Casteljau subdivision.
- [User verified] Sliced segments reproduce original single- and multi-span curves and preserve endpoint tangents/handles.
- [User verified] Road splits and save/load remain shape-preserving in the user's Godot 4.7 project.

### Step 3 — Virtual continuous approach chains

- [User verified] Build a read-only chain through compatible ordinary degree-two waypoints, deliberately independent of the existing angle-based `is_pass_through()` predicate.
- [User verified] Evaluate exact positions/tangents across segment boundaries using Step 2 true 3D arc-length mapping.
- [User verified] Preserve source segment direction metadata and provide the native offset-sign correction for reversed traversal.
- [User verified] Headless tests and in-editor/parser checks passed, covering straight and curved multi-segment roads, sharp waypoint bends, reversed segment direction, elevation, profile changes, forced junctions, entry/exit, labelled/demand nodes, physical port discontinuities, and read-only behavior.
- [Note] The verbose headless test reports ObjectDB/Resource exit warnings from temporary test fixtures. They are process-local cleanup noise and do not persist into the game or subsequent Godot processes; fixture cleanup can be improved separately.
- Do not absorb or mutate graph topology.

### Step 4 — Junction interaction detection and membership

This stage is split into small read-only substeps before any placement or topology integration.

#### Step 4A — Existing-node and proposed-endpoint topology classification

- [User verified] Classify an existing node as an ordinary waypoint, continuous connection, direction-change junction, offset-port junction, profile-transition junction, forced/promoted junction, or multi-approach branch junction.
- [User verified] Classify a proposed road endpoint explicitly attached to a node as a terminal attachment, continuous connection, direction-change/profile/offset junction, branch junction, or extension of an existing junction.
- The 15-degree rule is strict: deviation **greater than** 15 degrees forms a direction-change junction; exactly 15 degrees remains a continuation.
- The angle rule applies only to independent approaches. A compatible ordinary degree-two waypoint is same-road curvature and is not angle-tested.
- Road-profile compatibility uses the same oriented layout/profile fields as `VirtualRoadPath`: profile id (or display name fallback), direction-normalized lane layout, lane width, speed limit, and slab thickness.
- [User verified] Classification is read-only and returns stable classification/reason strings plus useful diagnostics. No existing RoadBuilder placement, RoadGraph, JunctionMesh, or snapping behavior is changed.
- This substep does not yet detect free-space curve crossings or footprint overlaps.

#### Step 4B — Geometric interaction candidates and junction membership

Implement this in independent read-only gates:

**Step 4B1 — Centreline crossings and local elevation classification**
- [User verified] Detect projected centreline intersections between a proposed Curve3D and supplied existing RoadSegments. Use a coarse distance-spaced polyline only to find candidate intervals, then refine the intersection against the original Bezier curves with a bounded numerical solve.
- Retain every distinct crossing with both 3D points, both arc-length stations, source Bezier span/parameter, residual, and existing segment identity.
- Use the existing 5.0 m clearance policy at the refined crossing location: clearance >= 5.0 m is reported as grade-separated (not a junction candidate); less than 5.0 m is a same-level crossing candidate.
- Do not treat parallel/nearby paths as centreline crossings in this gate. Collinear overlap and physical footprint overlap are handled in Step 4B2.
- This gate is read-only and does not split roads, create graph nodes, promote junctions, or alter placement decisions.

**Step 4B2 — Physical road-footprint overlap**
- [User verified] Detect polygonal footprint overlap beyond centreline crossings, retain overlap area/regions, and evaluate elevation at points inside each overlap region.
- Reuse one `RoadSegment.build_footprint_xz()` implementation for the existing-segment spatial cache and proposed-road candidate footprint, so both sides use the same half-width, horizontal cross-section convention, and 2.0 m sampling.
- Use `Geometry2D.intersect_polygons()` after a polygon-bounds broad phase. Each returned connected overlap region is retained independently.
- Ignore regions smaller than the provisional `0.25 m^2` minimum area or `0.05 m` area/perimeter effective-thickness threshold. The second threshold is specifically to reject extremely long, shallow boundary slivers that could pass an area-only test. Boundary-only contact and close parallel near misses must not become candidates.
- Evaluate road height at interior overlap samples by projecting each XZ sample onto a baked centreline height polyline (default 0.5 m spacing). Apply the same 5.0 m vertical-clearance threshold as Step 4B1: samples below the threshold are same-level; samples at/above it are grade-separated. A region containing both classes is reported as `mixed_elevation_footprint_overlap` and remains a candidate because part of its area is same-level.
- Return overlap polygons, area, representative point, approximate approach stations, min/max/average vertical separation, sample counts, and existing-segment identity. This gate is diagnostic only: it does not decide placement approval, merge candidate events, or mutate topology.
- The current footprint polygon follows the project's existing sampled spatial footprint. Self-crossing road footprints and robust union of adjacent overlap cells remain follow-ups for explicit testing before integration.

**Step 4B3 — Existing-junction entry and nearby-junction separation**
- Identify proposed endpoints/road portions entering an existing junction attachment footprint and return the exact target junction node identity.
- Keep different junctions separate by graph identity and explicit connectivity. Spatial proximity or overlapping broad-phase bounds alone must never merge them.
- Return candidate relationships/reasons in read-only diagnostics. Merging/extension decisions remain a later membership/materialization stage.

Implementation contract for this substep:
- `RoadGeometricInteractionDetector.detect_junction_region_entries()` checks both candidate endpoints and polygonal overlap between the candidate road footprint and each classified junction's current `JunctionMesh` footprint.
- Endpoint height is checked against the actual visible patch surface. Patch height is sampled from the same centroid triangle-fan used by `JunctionMesh.build()`, using barycentric interpolation across the fan triangles. It is not approximated solely by `RoadNode.position.y`.
- Initial configurable attachment defaults are 3.5 m vertical tolerance and 0.25 m endpoint-to-boundary tolerance. The 3.5 m value is provisional and intentionally below the existing 5.0 m grade-separation clearance; it requires later in-editor validation before placement integration.
- Road-footprint entry uses the Step 4B2 provisional sliver filters (0.25 m² area and 0.05 m effective thickness). Endpoint attachment can still be reported independently of the overlap-area filter.
- Every matching junction is returned as a separate record. When one endpoint falls within multiple attachment volumes, it is marked ambiguous; no nearest-centre tie-break or automatic merge is performed. If the candidate's two endpoints uniquely target different junction nodes, `connects_distinct_junctions` reports that relationship without merging them.
- `analyze_junction_separation()` reports close/overlapping patch pairs and direct connector segments while always preserving distinct node identities. Its 100 m pair radius is diagnostic only, not a merge radius. Even overlapping footprints and direct connector segments preserve both junction identities.
- The detector is read-only and not connected to `RoadBuilder`, placement validation, or graph mutation. It intentionally tests the current convex-hull patch footprint; replacing that footprint is Step 7.

Add fixed tests for crossings, near misses, physical overlap, grade separation, existing-junction entry, and two nearby independent junctions across the relevant gates.

### Step 5 — Bounded lane-path intersections and closest pairs

Build and validate the solvers independently before enumerating lane pairs or connecting them to junction construction.

#### Step 5A — Bounded tangent/tangent intersections and closest pairs
- [x] Implemented a finite line/tangent input contract: origin, 3D direction (its XZ projection defines horizontal station), and signed minimum/maximum horizontal stations.
- [x] Solve the unique intersection of two non-parallel tangent paths, accepting it only when both stations are within their finite path bounds and the point is within the configured junction search radius.
- [x] Preserve both 3D path positions/heights at a projected XZ intersection and report vertical separation/elevation compatibility separately from the horizontal intersection.
- [x] Treat parallel and collinear paths as having no unique intersection. Provide a separate bounded closest-pair query that retains two points and their separation rather than fabricating an intersection.
- [x] For the continuum of equally close pairs between parallel paths, choose the pair nearest the logical junction search centre.
- [x] Standalone tests passed for intersecting, finite-bound rejection, search-radius rejection, parallel/near-parallel, collinear, reversed direction, sloped paths, vertical separation, and invalid inputs.
- This step is calculation-only. No curve, road, graph, placement, lane, or junction code is modified. Runtime tests were confirmed by the user on Godot 4.7.2.

#### Step 5B — Bounded offset-curve/tangent intersections
- [x] Intersect one cubic mathematical offset-curve span with a finite tangent continuation, using the same finite tangent dictionary and XZ horizontal-station convention as Step 5A.
- [x] Sample a bounded parameter interval, refine sign-changing roots against the true `OffsetCurveGeometry.evaluate()` function, and use stationary-point refinement to find tangent contacts that do not change sign. Coalesce microscopic double-root splitting caused by Vector3/Curve3D precision using a separate 0.1-micrometre tangency tolerance.
- [x] Split a coarse interval at a detected stationary point so two close crossings inside one sample interval are not missed merely because the interval endpoints have the same sign.
- [x] Return all distinct accepted intersections ordered by source parameter, retaining span index, source parameter, lateral offset, tangent station, both 3D positions, horizontal residual, search-centre distance, and vertical-separation diagnostics.
- [x] Enforce curve parameter bounds, finite tangent station bounds, maximum junction search radius, residual tolerance, and duplicate-root tolerance. Preserve rejected root diagnostics.
- [x] Classify a curve/tangent coincident interval separately instead of emitting arbitrary sample points; verify that the coincident portions overlap the finite tangent and search disk before reporting bounded overlap.
- [x] Add tests for straight and curved offsets, three intersections, two close roots within one coarse interval, off-sample and sampled even-multiplicity tangent contacts returned exactly once, sub-millimetre near-misses both between samples and exactly on a sampled stationary point, near-parallel paths with no sampled false roots, curve/tangent bound rejection, search-radius rejection, endpoint roots, elevation diagnostics, parallel non-intersection, coincident overlap/disjointness, and invalid inputs.
- The current API evaluates one source Bezier span per call. A virtual road path is handled by invoking it for each compatible source span and aggregating/de-duplicating results in a later step; this method does not modify any source curve or graph topology.
- This step is calculation-only. No live lane, road, graph, placement, junction, or rendering code is modified. The user confirmed the headless test suite passed on Godot 4.7.2; no in-editor geometry check is required for this standalone solver.

#### Step 5C — Bounded offset-curve/offset-curve intersections
- [x] `intersect_bounded_offset_curves(...)` intersects two mathematical offset functions, each from one source cubic Bezier span. It evaluates positions and derivatives through `OffsetCurveGeometry`; rendered/sample lane polylines are not used as calculation geometry.
- [x] Generate bounded parameter-pair candidates using uniform samples, expanded chord bounds, and finite chord closest-pair tests. Keep each candidate's parameter window local to its chord interval (0.25 sample-step padding by default), so nearby roots do not enter one unimodal minimization window. Tag finite chord crossings as root seeds even at shallow angles; use the bounded nested closest-distance minimizer for non-crossing tangent candidates.
- [x] Return all distinct isolated intersections, ordered by curve A parameter, preserving both source span indices, parameters, lateral offsets, independently evaluated 3D positions, horizontal residual, search-centre distance, and vertical-separation/elevation diagnostics.
- [x] De-duplicate only when both geometric position and both source parameters match within tolerance, so separate parameterized intersections at the same geometric location are not silently collapsed.
- [x] Detect shared/coincident projected intervals separately and return an explicit interval classification instead of arbitrary discrete roots. Retain minimum/maximum vertical separation so coincident XZ paths at different heights remain grade-separated or mixed-elevation diagnostics rather than at-grade intersections.
- [x] Enforce caller parameter bounds and maximum junction search radius. Distinguish true isolated intersections, coincident intervals, rejected candidates, and no-intersection results. The solver does not return closest-pair fallbacks; those are Step 5D.
- [x] Add tests for straight crossings, offset sign convention, three intersections on an S-shaped span, a tangential contact, two close distinct roots, sub-millimetre near-miss rejection, parallel offsets, full/partial coincident intervals, grade-separated coincidence, parameter and search-radius rejection, vertical diagnostics, and invalid input.
- The first implementation uses bounded uniform sampling (96 samples by default, configurable up to 256) to seed interval-pair candidates. It is deliberately one source cubic span per side per call. Virtual-path span enumeration and result aggregation remain separate work; highly curved/custom spans may require a higher sample count until an adaptive broad-phase is justified by tests.
- This step is calculation-only. No road, lane, graph, placement, junction, or rendering code is modified. The user confirmed the headless test suite passed on Godot 4.7.2; no in-editor geometry check is required for this standalone solver.

#### Step 5D — Unified bounded closest-pair solver

##### Step 5D1 — Bounded curve/curve closest pairs

- [x] Add `closest_bounded_offset_curve_pair(...)` for two mathematical offset spans. Reuse Step 5C validation and return an actual bounded intersection as the closest pair when one exists; never downgrade a true intersection to a proximity fallback.
- [x] For non-intersecting spans, sample a bounded two-parameter distance grid, identify disconnected local-minimum basins, and refine each basin independently with bounded alternating one-dimensional minimization.
- [x] Group connected grid minima into one basin for continuum cases such as parallel straight offsets. For strictly straight, parallel spans with overlapping longitudinal projection intervals, resolve the continuum analytically by projecting the search centre onto the shared interval and inverting each span's station-to-parameter mapping.
- [x] Bound both positions of the pair inside the horizontal search disk, respect both source-parameter intervals, and report horizontal and vertical separation independently.
- [x] Return the selected global closest pair plus distinct local-minimum candidates and diagnostics. Actual intersections, coincident projected intervals, and separated closest pairs have distinct relationship/status fields.
- [x] Add tests for parallel offsets and centre tie-breaking, reversed spans, actual intersections, disconnected minima, parameter bounds, search radius, grade separation, and invalid input.
- The implementation evaluates one source cubic span per side. It does not enumerate or aggregate all `VirtualRoadPath` spans.
- This is calculation-only. No road, lane, graph, placement, junction, or rendering integration is changed. The user confirmed the Step 5D1 tests pass on Godot 4.7.2; no in-editor geometry check is required for this isolated solver.

##### Step 5D2 — Bounded curve/tangent closest pairs

- [x] Add `closest_bounded_offset_curve_line_pair(...)` for one mathematical offset Bezier span and one finite tangent path. The tangent point is computed by analytic XZ projection of each curve point, clamped to the tangent's finite station interval and the horizontal search disk.
- [x] Reuse Step 5B as the validation/intersection authority. A true bounded curve/tangent intersection is returned as `closest_pair_at_intersection` with `is_actual_intersection = true`, rather than being relabelled as a proximity fallback.
- [x] For separated paths, search the bounded curve-parameter interval using one-dimensional samples, group adjacent local-minimum samples into connected basins, and refine each basin independently with bounded golden-section minimization.
- [x] Resolve strictly straight, parallel offset spans analytically when their finite longitudinal intervals overlap. Select the common station nearest the search centre and invert the monotonic station-to-parameter mapping. Resolve Step 5B coincident projected intervals from their explicit overlap-station range using the same centre-nearest rule.
- [x] Respect the curve parameter interval, finite tangent station interval, and horizontal search-radius constraints for both pair positions. Report horizontal and vertical separation independently; a projected coincident interval may still be grade-separated.
- [x] Return the selected pair, all retained disconnected local minima, basin/sample diagnostics, the tangent station, and distinct statuses for actual intersections, ordinary closest pairs, coincident intervals, and no-pair outcomes.
- [x] Add tests for interior projections, both finite tangent endpoints, curve-parameter bounds, search-radius rejection, sloped tangent elevation, actual intersections, disconnected local minima, parallel continua, finite overlap, reversed direction, grade-separated coincident intervals, and invalid input.
- The implementation evaluates one source cubic span per call. `VirtualRoadPath` span enumeration and cross-span result aggregation remain outside Step 5D2 and must be implemented before a caller can treat this API as a whole-road query.
- This is calculation-only. No road, lane, graph, placement, junction, snapping, or rendering integration is changed. The user confirmed the Step 5D2 and Step 5 regression tests pass on Godot 4.7.2; no in-editor geometry check is required.

Only after 5A–5D pass independently should Step 6 enumerate incoming/outgoing lane pairs across distinct approaches, evaluate their bounded geometry, and validate the resulting candidate set.

### Step 6 — Lane-pair candidate generation and validation

- **6A — Lane-pair enumeration:** enumerate every incoming/outgoing lane pair across distinct physical approaches. Preserve lane, approach, segment, direction, and pair identity.
- **6B-A — Lane-path geometry primitives:** enumerate source-preserving Bezier spans across virtual approaches and create finite inward junction-port tangents.
- **6B-B — Bounded geometry evaluation:** invoke the Step 5 intersection and closest-pair solvers for every curve/curve, curve/tangent, tangent/curve, and tangent/tangent combination. Preserve all returned candidate provenance.
- **6C — Candidate consolidation and validation:** verify candidate identities, source ownership, finite positions, search bounds, separation metrics, candidate-kind semantics, and elevation classification. Group records by ordered approach pair while retaining every lane-pair-specific candidate. Do not spatially merge different lane pairs or repeated visits solely because they share an XZ position.
- Keep this entire stage read-only. It must not select boundaries, calculate setbacks, modify road topology, construct connectors, or render junction geometry.

### Step 7 — Boundary candidate selection and setback

- **7A — Centreline projection and reference selection:** project each lane-pair candidate side onto its own physical approach centreline/path. Preserve the original candidate point and perpendicular/lateral residual. Per approach, choose the valid elevation-compatible candidate furthest inside the physical port segment; if none lies inside, choose the one nearest the physical segment interval, breaking ties by smaller perpendicular residual. Keep intersection, coincident-interval, and closest-approach kinds distinct.
- **7B-A — Continuous-chain setback:** from the selected reference station, move outward from the junction into the road by configurable setback `D` along the virtual approach chain. Handle the finite inward tangent for negative stations and cross compatible waypoint segments without flattening/re-fitting curves.
- **7B-B1 — Local extent/remaining-road constraints:** validate `abs(boundary_station_m)` against an explicitly supplied maximum junction extent and `remaining_path_length_m` against an explicitly supplied minimum remaining-road length. No project-wide defaults are selected in this increment.
- **7B-B2 — Adjacent-junction boundary clearance:** compare paired placement/enumeration results at both ends of a continuous road chain. Match paths by the same source `RoadSegment` object references in exact reverse order and direction, verify mirrored 3D arc-length station snapshots, and ensure the usable road section between boundaries meets an explicitly supplied non-negative minimum. Positive boundary stations consume physical chain length; negative inward-tangent stations consume none. Keep parallel source chains separate, reject ambiguous/mismatched reverse paths, and leave missing boundary pairs not evaluated. A one-junction placement result is insufficient for this check.
- **7C — Boundary cross-section calculation:** after 7B-B1 and 7B-B2 accept the boundary stations, evaluate the centreline and lane/road edges at each station using the local tangent, grade, and road width. Validate the resulting cross-section geometry and edge ordering; do not repeat or bypass the setback/adjacent-junction constraints.
- **7D-A — Read-only diagnostic renderer:** consume supplied Step 7C cross-sections and their upstream Step 7A/7B/6C snapshots. Render candidate-side points, projected centreline points, rejected candidates/reasons, selected reference, physical-port/reference station guide, setback vector, final station, road/lane cross-section, grade-separated candidates, and rejected/not-evaluated approaches. Provide an explicit overlay toggle and a synthetic scene for visual checks. Do not mutate roads or build the final patch.
- **7D-B — Live diagnostic orchestration:** run the Step 6–7 read-only pipeline over actual graph junctions, with caller-configured search/tangent extents and explicit Step 7B-B1/B2 policy values, then provide matching snapshots to the renderer. The live pipeline uses the logical `RoadNode.position` as each search-disk centre and a topology-derived prefilter for adjacent-junction B2 scans. Do not invent project-wide extent/clearance defaults. Do not build the final patch until actual junctions pass the geometric test matrix.
- Grade-separated candidates remain diagnostic data and cannot become at-grade boundary references. This stage stays read-only until a later integration step explicitly materializes accepted geometry.

### Step 8 — Junction perimeter and patch triangulation

- Replace the convex-hull fan as the authoritative patch outline.
- Build and validate perimeter geometry from boundary cross-sections.
- Test T, cross, acute, obtuse, offset straight-through, concave/compound, and nearby separate junction cases.

### Step 9 — Lane connector geometry

- Generate connectors from the verified boundary lane endpoints and mathematical tangents.
- Tune independent handles/curvature constraints and ensure no loops or lane-order violations.
- Preserve the existing lane-arc selection/approval logic initially.

### Step 10 — Waypoint materialization/absorption

- Implement only where accepted boundary stations consume waypoints.
- Preserve exact curve geometry and update topology atomically.
- Test rollback on validation failure.

### Step 11 — Snapping, short-arm placement, cache/performance integration

- Integrate offset paths and connector paths as snap targets.
- Finalize node/lane/region priority and 3D junction attachment volume.
- Align preview and commit-time validation.
- Add targeted cache invalidation and benchmark many-road/many-junction scenes.

### Step 12 — Regression, save/load, and final documentation

- Run the complete regression matrix, update `CHANGELOG.md`, `CONTEXT.md`, `docs/architecture.md`, `docs/decisions.md`, and `docs/pitfalls.md` as applicable.
- Commit only after parser, math, visual, editing, and save/load checks pass.

## 13. Required regression matrix

At minimum, every relevant geometry phase must preserve these scenarios:

1. Straight T-junction and four-way junction.
2. Same-type straight-through aligned continuation (no unnecessary junction).
3. Same-type straight-through lateral offset (junction with a controlled patch width).
4. Different road-type/profile transition.
5. Independent approaches at deviations just below, at, and above 15 degrees.
6. A curved road split into several ordinary waypoints.
7. Two nearby but separate junctions with a short connecting road section.
8. Two same-level roads crossing and two grade-separated roads crossing.
9. Parallel and nearly parallel offset approaches.
10. Acute and obtuse three-way/four-way junctions.
11. Short fourth-arm addition from inside and outside the junction attachment region.
12. Waypoint absorption on curved/elevated roads and failed-absorption rollback.
13. Lane snapping near the junction centre, at approach lanes, within the patch, and on connector arcs.
14. Move It edits, road deletion, save/reload, and graph rebuild.

## 14. Decisions still requiring explicit values or confirmation

Do not bury these in implementation literals:

- Maximum junction radius/extent and finite tangent-extension length.
- Elevation compatibility tolerance and how sloped crossings are sampled.
- Physical-overlap threshold that distinguishes a real intersection from mere proximity.
- Road-type/profile compatibility additions beyond the Step 4A baseline (profile identity, oriented lane layout, lane width, speed limit, and slab thickness).
- Maximum allowed closest-approach separation for a parallel/non-intersecting lane pair.
- Boundary setback `D` (2.0 m is the initial default inherited from earlier phases).
- Minimum usable road length between separate junctions.
- Rule for merging junction entities when their same-level physical areas overlap.
- How to materialize a boundary that crosses one or more waypoints (multi-segment clipping versus validated absorption).
- Exact patch-perimeter construction and triangulation algorithm.
- Lane-connector curvature limits and independent handle-length policy.

## 15. Verification discipline

For every implementation step:

1. State the exact hypothesis and expected behavior before editing.
2. Change the smallest possible number of code files.
3. Add a deterministic test or diagnostic for that specific behavior.
4. Run a Godot parser/headless test where applicable; then run the in-editor visual test for geometry.
5. Report exactly what passed, failed, and was not tested. Do not claim runtime verification without running Godot.
6. Do not proceed to the next step until the user confirms the current test gate.
7. Create a Git commit only after the step passes. Keep each milestone independently revertible.

The current implementation checkpoint is Step 7C: calculate read-only road/lane cross-sections at the boundary stations that passed both Step 7B-B1 local constraints and the complete Step 7B-B2 adjacent-junction scan. Do not construct junction patches or connect these calculations to live placement until the cross-sections and their ordering have passed the geometric test matrix.

### Step 7B-A implementation note — chain-based setback station placement

`JunctionBoundarySetbackPlacer.place(selection_result, enumeration_result, options)` applies the configurable setback to the selected Step 7A reference station for each approach. The initial default is `D = 2.0 m`; callers may override it through `options.setback_distance_m`. The resulting station is `s_boundary = s_reference + D`, because positive station points outward from the junction and into the road.

Negative resulting stations are evaluated on the finite inward tangent continuation. Non-negative stations are sampled from the original `VirtualRoadPath` using true 3D arc length, including across compatible ordinary waypoints. The result reports the sampled position/tangent, owning source segment and span, boundary station, consumed waypoint count, remaining path length, and remaining distance on the first physical segment. It is read-only and validates the Step 7A/Step 6A node and approach identity snapshots.

This increment deliberately records extent/remaining-length diagnostics without selecting provisional thresholds. Step 7B-B1 validates caller-supplied maximum-junction-extent and minimum-remaining-road values. Step 7B-B2 compares paired boundary results to validate the usable section between adjacent junctions. Step 7C now evaluates the accepted stations as read-only centreline/road/lane cross-sections. Debug overlays and patch construction remain subsequent steps.


### Step 7B-B1 implementation note — local setback constraints

`JunctionBoundarySetbackConstraintValidator.validate(placement_result, options)` is a separate read-only pass. It requires `options.maximum_junction_extent_m` (finite and > 0) and `options.minimum_remaining_road_length_m` (finite and >= 0). The maximum extent is `abs(boundary_station_m)` from the physical approach port. The remaining-road metric is the placer’s `remaining_path_length_m`, measured along the continuous virtual path from the boundary to the chain terminus. Unplaced approaches remain not evaluated; malformed metrics and failed limits are reported per approach. No default policy thresholds are encoded.

B1 does not test the gap between two separate junction boundaries. The next substep, 7B-B2, must receive matching placement results for both junctions and subtract both boundary stations from their shared continuous approach length. Cross-section construction remains out of scope.


### Step 7B-B2 implementation note — paired adjacent-junction clearance

`JunctionAdjacentBoundaryClearanceValidator.validate_pair(placement_a, enumeration_a, placement_b, enumeration_b, options)` receives the Step 7B-A placement result and Step 6A enumeration snapshot for each of two distinct junction nodes. The validator pairs approaches only when each `VirtualRoadPath.stop_node` is the other junction and both paths contain the same source `RoadSegment` instances in exact reverse order with opposite traversal direction. It verifies per-entry lengths and mirrored cumulative stations. Parallel roads remain distinct, while a path that only occupies the same coordinates as another path is not considered the same physical chain.

The required `options.minimum_adjacent_junction_clearance_m` is finite and non-negative; it has no project-wide default. For chain length `L` and boundary stations `s_A`, `s_B`, the usable signed road length is `L - max(0, s_A) - max(0, s_B)`. A negative station is on the inward tangent and consumes no physical road chain. A negative result indicates overlap and is always rejected, even when smaller than the 1 cm tolerance used to compare the required minimum. Exactly touching boundaries can pass only when the caller requests zero minimum clearance. Missing/unplaced boundaries are not evaluated, and ambiguous/asymmetric reverse matches are rejected rather than guessed. This is read-only and does not authorize Step 7C cross-section construction by itself. The user has confirmed the B2 focused and dependency tests passed and committed/pushed the milestone.


### Step 7C implementation note — boundary cross-section calculation

`JunctionBoundaryCrossSectionBuilder.build(placement_result, enumeration_result, local_constraint_result, adjacent_clearance_results, options)` calculates a read-only cross-section for each placed physical approach. It requires matching Step 6A enumeration and Step 7B-A placement snapshots, an accepted Step 7B-B1 result for each placed approach, and `options.adjacent_pair_scan_complete = true` with the complete set of Step 7B-B2 results for all neighbouring-junction checks. An empty B2 array is valid only when the caller confirms the scan is complete and no adjacent pair exists. Rejected or not-evaluated B1/B2 checks block cross-section output. A missing reference remains not evaluated; an explicitly rejected placement remains rejected.

For a non-negative station the builder resamples the original `VirtualRoadPath` at true 3D arc length; for a negative station it evaluates the finite inward tangent extension. Tangent-extension cross-sections are explicitly marked as outside the native curve (`boundary_path_entry_index = -1` and no native segment station). It checks that the path chain can be rebuilt from the current live road graph with the same segment order/directions/termination, verifies current curve lengths and cumulative stations, and checks every lane's per-segment curve/UID/direction/source-index/lateral-offset/station/span snapshots. It also compares the selected boundary position/tangent and Bezier metadata with the accepted placement result.

The horizontal lateral convention matches `RoadType`/`LaneBuilder`: `right = horizontal_tangent × UP`; path-oriented lane offsets are derived from the native source lane index and reversed traversal sign. Road edges are at `±road_width / 2`, and lane centres/edges are placed at the profile's lane offsets and half-widths. Grade is reported separately; lateral edge offsets remain horizontal at the centreline elevation, with no banking or roll. A right-handed orientation basis is returned for later consumers. The builder verifies lane-index mapping and contiguous edge ordering, including the shared boundary between adjacent lanes.

The result is read-only and sets `ready_for_patch = false`. It does not create meshes, draw debug overlays, change waypoints, modify curves, or materialize the junction perimeter. Step 7D remains the visual/debug validation stage before patch construction. New test: `scripts/tests/junction_boundary_cross_section_builder_test.gd`. The user must run Godot 4.7.2 focused and dependency tests; no in-editor check is needed for this calculation-only increment.


### Step 7D-A implementation note — read-only diagnostic renderer

`JunctionBoundaryDebugVisualizer.set_diagnostic_results(cross_section_results, selection_results, placement_results, consolidated_results)` accepts unique read-only per-node snapshots and checks that selection/placement approach identities belong to the matching Step 7C node. Step 7C built approaches are rendered from their road outer-edge positions, ordered `lateral_edges`, lane centre positions, local 3D tangent, horizontal right vector, and grade. Step 7A candidate side points are connected to their projected centreline points; the chosen side is emphasized, projection-rejected sides are separately marked when their source position is available, and a physical-port-to-reference guide is drawn. Step 7B-A boundary positions are marked and the reference-to-boundary setback is shown as a straight visual chord (not an exact curved-path sample). Step 6C rejected candidate source positions/reasons and grade-separated pairs are drawn separately; Step 7C rejected/not-evaluated approaches are marked at their physical ports. `get_debug_summary()` retains numeric reference/setback/final station values, cross-section grade/orientation, and rejection details for the editor output panel. A horizontal cross-section orientation arrow and sign-aware uphill/downhill indicator are also drawn. The main scene attaches the renderer and uses F12 to toggle visibility once data has been injected through `set_junction_boundary_debug_results(...)`. Projection-rejected candidate sides are marked when the source candidate point can be recovered from Step 6C; grade-exclusion sides are left to the separate magenta grade-separated layer.

The synthetic editor demo scene `scenes/test_junction_boundary_debug_visualizer.tscn` checks the overlay's visual conventions without requiring a generated road graph. Step 7D-A introduced the renderer/API layer; Step 7D-B now calculates and supplies real junction snapshots using explicit caller settings for the required geometry search extents and B1/B2 thresholds. F3 runs the live analysis and automatically frames all stored diagnostic bounds; F4 repeats the fit after manual navigation, and F12 toggles the overlay. The current live-level follow-up adds one-sided B2 attribution, render-only surface lift, world-bounds coverage, and camera-fit tests; user runtime verification remains pending. Do not use the demo geometry as a project policy default. This stage is read-only; visual/editor verification is required because it adds rendering.


### Step 7D-A2 — interactive diagnostic viewport

The synthetic diagnostic scene has the original game camera bindings (W/A/S/D camera-relative movement, Q/E yaw, R/F pitch, T/G zoom, wheel zoom, and middle-mouse pan), plus right-drag orbit, Shift+right-drag pan, Home reset, and V near-top-down as demo conveniences. It has a schematic 10 m road/lane surface with stronger contrast against the ground, metre grid and axes, road/lane/coordinate labels, per-category stroke counts, F1-F9 visibility toggles, and a BBCode colour legend. The reported stroke count is a low-level draw count, not a count of unique geometry objects; marker crosses and arrows expand into several strokes and can overlap. This is only a visualization harness; it does not create a project road, junction patch, or live graph-wide Step 6–7 pipeline.


### Step 7D-B implementation note — live graph-wide diagnostics

`JunctionBoundaryLiveDiagnosticPipeline.analyze_nodes(graph_nodes, options)` snapshots the current graph-node array and processes actual junctions in deterministic node-ID order. For each valid junction it runs Step 6A enumeration, Step 6B-B geometry evaluation, Step 6C consolidation, Step 7A reference selection, Step 7B-A setback placement, and Step 7B-B1 local constraint validation. It then scans only junction pairs whose `VirtualRoadPath.stop_node` topology indicates a possible direct shared chain, calls Step 7B-B2 once per such pair, and runs Step 7C with the complete relevant paired-clearance results. A failed/indeterminate opposite endpoint or an adjacent junction whose pipeline failed blocks the affected cross-section from being reported as accepted; it is not silently omitted from B2.

The main scene exposes caller-configured settings on the `Main` node Inspector and runs the pipeline on **F3**. Required values are maximum search radius, tangent extension, maximum junction extent, minimum remaining road length, and minimum adjacent-junction clearance. Their unset sentinels intentionally fail validation; no policy defaults are invented. Setback defaults to the established 2 m placer value and vertical tolerance defaults to the established 5 m classification value, both configurable. The per-junction search disk is centred at `RoadNode.position`. F3 computes and injects matching cross-section/selection/placement/consolidation snapshots, then fits the camera to all diagnostic strokes; **F4** repeats the fit and **F12** toggles the overlay. The camera's runtime zoom-out allowance expands only as far as required to frame a large diagnostic bounds box, while the exported gameplay `max_distance` remains unchanged. The pipeline is synchronous and manual-triggered, not run every frame. It returns per-node stage errors and summaries, is read-only, and always reports `ready_for_patch = false`. New focused test: `scripts/tests/junction_boundary_live_diagnostic_pipeline_test.gd`. The live pipeline must be tested on a representative actual saved level in the editor before any patch/perimeter materialization is considered.


### Step 7D-B live diagnostic follow-up — adjacent attribution and map framing

The B2 paired validator emits one-sided reverse-path rejection records when an approach at one junction has zero or multiple reverse candidates at the other endpoint. For the side whose direct approach ID is empty, `candidate_reverse_approach_ids` contains the candidate IDs from that current side. Step 7C must attribute the rejection to those local IDs. An empty list means no local approach at this junction is implicated; it must not invalidate an unrelated opposite-side junction. Missing candidate arrays or unknown local IDs remain invalid.

For real graph inspection, the visualizer applies a 0.18 m world-up lift to its copied diagnostic stroke coordinates only. It retains normal depth testing, exposes bounds over all stored strokes, and rebuilds camera-facing ribbons when the camera moves. After F3, the Main scene automatically fits the orbit camera to the full diagnostic bounds. F4 repeats this framing after manual pan/zoom; F12 continues to toggle overlay visibility. No road or junction geometry is moved.
