# Step 7D-A — Read-only boundary diagnostic visualization

## Purpose and scope

`JunctionBoundaryDebugVisualizer` is a read-only renderer for already-calculated Step 6–7 result snapshots. It does not run geometry solvers, choose new candidates, apply setbacks, mutate road nodes/curves, create lane connectors, or build a junction patch.

The renderer is attached to the main scene and accepts snapshots through `Main.set_junction_boundary_debug_results(...)`. F12 toggles the overlay after data has been injected. `clear_junction_boundary_debug_results()` clears the snapshot.

There is not yet a live graph-wide caller that computes and injects these snapshots. In the main scene, F12 therefore reports that no diagnostic snapshot has been loaded until Step 7D-B supplies the orchestration. The standalone demo scene uses synthetic data solely to inspect the renderer.

## Input API

```gdscript
set_diagnostic_results(
    cross_section_results: Array,
    selection_results: Array = [],
    placement_results: Array = [],
    consolidated_results: Array = []
) -> Dictionary
```

The four arrays contain per-node results from:

- Step 7C: required road/lane cross-sections and approach status.
- Step 7A: optional selected candidate-side points, centreline projections, physical ports, and rejected candidate-side diagnostics.
- Step 7B-A: optional boundary positions, stations, setback distance, and sample source.
- Step 6C: optional rejected candidate records and grade-separated candidate pairs.

Snapshots must be valid and read-only. Node IDs must be unique per collection. Selection and placement approach IDs must exist in that node's Step 7C approach set; duplicate or stale approach IDs are rejected. Invalid input does not replace the currently displayed snapshot.

The renderer does not deep-copy and rewrite upstream solver results. It stores only the generated line primitives and a diagnostic summary.

## Visual legend

| Colour | Meaning |
|---|---|
| Cyan | Road cross-section and outer road edges |
| Yellow | Lane boundary/edge ticks |
| Green | Lane centre ticks |
| Blue | Local 3D path tangent |
| Bright green | Selected reference candidate side |
| Light grey | Other eligible candidate sides |
| Light cyan | Projected centreline positions |
| Orange | Setback/boundary marker and grade direction |
| Red | Rejected candidate sides, rejected candidate pairs, rejected approaches |
| Amber | Not-evaluated approach ports |
| Magenta | Grade-separated candidate pair and vertical connector |
| White | Physical approach port |

The horizontal cross-section orientation arrow points along the returned `right_vector`. The grade arrow points upward or downward according to the sign of `grade_percent`.

## Geometry rendered

For each built Step 7C approach the renderer draws:

- A road-width line between `road_left_edge_position` and `road_right_edge_position`.
- A centreline marker and an arrow along the full 3D `path_tangent`.
- A separate cross-section orientation arrow along `right_vector`.
- Ticks at every unique `lateral_edges` position and short transverse marks at each lane centre.
- An up/down grade indicator when grade is non-zero.

For Step 7A it draws each eligible candidate side at `candidate_position`, the projected centreline point at `projected_centerline_position`, and the connector between them. The selected candidate side is highlighted. The physical port is marked and connected to the selected projection with a short station-guide chord and ticks. Candidate-side projection rejections are counted and, where the original candidate position is available from Step 6C, marked in red. Unknown side labels are retained in diagnostics but are not guessed as incoming or outgoing. A malformed optional candidate tangent safely falls back to the approach outward tangent, then to a stable world-right direction. Grade-exclusion records are not double-marked as red; their source pair is shown in magenta by the Step 6C diagnostic layer.

For Step 7B-A it draws the final boundary position and an arrow from the selected projected centreline point to that boundary. **This is a straight visual chord**, not a sampled curve-following path. The authoritative setback distance and boundary station are numeric values in `get_debug_summary()`; the renderer must not imply that the chord is the exact route along a curved `VirtualRoadPath`.

For Step 6C it draws the incoming/outgoing source points of rejected candidates with a red connector and preserves their rejection reasons in the summary. Grade-separated candidates are shown separately in magenta, including the connector that indicates their vertical separation.

For Step 7C approaches with `rejected` or `not_evaluated` status, the physical port is marked red or amber respectively. Any available rejected boundary position is also marked.

## Diagnostics API

- `has_diagnostic_data() -> bool`
- `set_overlay_enabled(enabled: bool) -> void`
- `clear_diagnostic_results() -> void`
- `get_debug_summary() -> Dictionary`

The summary includes counts for rendered nodes, built cross-sections, candidate sides, selected references, physical ports, setbacks, rejected/grade-separated candidates, rejected/not-evaluated approaches, lane edges/centres, tangent/orientation/grade arrows, and rendered line segments. The line mesh is now generated as camera-facing triangle ribbons (rather than one-pixel line primitives), with explicit surface/vertex counts and rendered width in the summary. Missing or non-finite optional numeric diagnostics are represented as `null`, not `NaN`. `station_diagnostics` retains the candidate ID/side/kind, reference station, lateral residual, setback distance, final boundary station/position, sample source, and remaining path length where available. `cross_section_diagnostics` retains approach boundary station, grade percent/angle/direction, cross-section width, tangent and right vector. Rejection and grade-separation reason arrays remain available in the summary.

## Demo and verification

Open `scenes/test_junction_boundary_debug_visualizer.tscn` in Godot 4.7.2 and run the current scene (F6). Step 7D-A2 builds a schematic 10 m sloped straight approach with an asphalt surface, two lane marking bands, a boundary stripe, metre grid/ticks, labelled X/Y/Z axes, lane labels, physical-port and boundary labels, plus the diagnostic overlay. The scene uses synthetic data; it verifies renderer/viewport conventions, not real junction geometry or actual road mesh generation. The demo uses an explicitly activated orthographic camera and prints its active-camera check plus `get_debug_summary()` to the Output panel. Its synthetic records populate optional metrics so the example diagnostics do not contain missing-value `NaN`s.

Viewport controls are: right-drag to orbit, middle-drag to pan, Shift+right-drag to pan, wheel to zoom, F to reset, and Escape to release the mouse. Keys 1–3 toggle road surface, lane markings, and grid/axes. Keys 4–9 toggle the renderer categories (cross-section, lanes, candidates, setback, status, orientation). The HUD reports current visibility and visible/raw diagnostic stroke counts. Marker crosses and arrowheads are composed of several strokes, so 67 raw line segments means 67 drawable strokes, not 67 separate high-level geometry objects. Camera orbit rebuilds the camera-facing ribbon quads to preserve their visible width after rotation.

The headless test also covers invalid optional tangent fallback and confirms that an unknown rejected-side label is not misdrawn as the outgoing lane. Step 7D-A2 adds category filtering: cross-section, lanes, orientation, candidates, setback, and status strokes can be independently enabled/disabled without deleting the underlying source diagnostics. The ribbon mesh is rebuilt when the camera or category visibility changes.

Headless test:

```powershell
godot --headless --path . --script res://scripts/tests/junction_boundary_debug_visualizer_test.gd
```

The normal main scene exposes F12 and the result-injection API, but without the Step 7D-B live pipeline no real project snapshot is loaded automatically. This demo therefore verifies rendering conventions and controls, not the correctness of real junction candidate calculations.

## Explicit limitations

- No live graph enumeration or automatic Step 6–7 pipeline orchestration yet.
- No project-wide search radius, tangent extension, maximum junction extent, minimum remaining-road, or adjacent-clearance defaults are chosen here.
- The synthetic demo includes world-space labels for road/lane context. The general renderer does not yet annotate every live candidate with persistent scene labels; exact values and reasons remain available in the summary/output panel.
- Setback and port-to-reference guides are straight visual chords; they do not represent a curved path sample.
- No junction patch triangulation, lane connector generation, collision geometry, road mutation, or topology changes.
