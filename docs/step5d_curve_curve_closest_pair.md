# Step 5D1 — Bounded offset-curve/offset-curve closest pairs

## Purpose

Find the closest horizontal pair between two mathematical lane-offset curves when Step 5C does not find an isolated projected intersection. This is particularly important for parallel or laterally displaced straight-through approaches.

## API

`BoundedGeometryIntersections.closest_bounded_offset_curve_pair(...)`

The arguments mirror `intersect_bounded_offset_curves(...)`: each side supplies a `Curve3D`, source span index, lateral offset, and a bounded Bezier parameter interval. The query also receives a 3D search centre, maximum horizontal search radius, and optional tuning values.

## Result semantics

- `status = closest_pair_at_intersection`: Step 5C found one or more bounded isolated intersections. The result selects the intersection nearest the search centre and sets `is_actual_intersection = true`.
- `status = closest_pair`: no isolated intersection was found; the result is a closest pair with non-zero or near-zero horizontal separation and `is_actual_intersection = false`.
- `status = closest_pair_on_coincident_interval`: the projected paths share an interval. A deterministic closest-to-centre representative is returned, but the interval is explicitly marked rather than presented as an isolated root.
- `status = no_pair_within_search_radius`: no sampled parameter pair places both positions inside the horizontal search disk.

Every pair retains `t_a`, `t_b`, `position_a`, `position_b`, `midpoint_3d`, horizontal separation, vertical separation, elevation compatibility, and whether it is an actual intersection.

## Non-intersection algorithm

1. Evaluate both offset spans on a bounded two-parameter grid (48 subdivisions per side by default).
2. Reject grid pairs unless both evaluated XZ positions lie inside the search disk.
3. Mark grid cells that have no lower-valued 8-neighbour as local-minimum seeds.
4. Group 8-connected seed cells into components. This deliberately collapses a flat/continuous set of equal minima (parallel straight offsets are the key case) into one basin.
5. Within each component, select the grid seed with the lowest separation, breaking ties by proximity of its pair midpoint to the search centre.
6. Refine that basin within one grid step of the seed using alternating bounded one-dimensional golden-section minimization over `t_a` and `t_b`.
7. Keep the refined candidate only if both positions remain inside the search disk; otherwise retain the in-bounds seed.
8. Select the global best among the refined local minima by horizontal separation, then search-centre distance.

## Tuning options

- `closest_pair_sample_count` — default 48, clamped to 8–192.
- `closest_pair_grid_minimum_epsilon_m2` — tolerance for grouping flat local-minimum grid cells.
- `closest_pair_tie_tolerance_m` — separation tie tolerance; equal minima prefer the candidate nearer the search centre.
- `closest_pair_refinement_iterations` — golden-section iterations per coordinate pass.
- `closest_pair_coordinate_rounds` — alternating `t_a`/`t_b` minimization rounds.
- `vertical_tolerance_m` — used only to report elevation compatibility; closest-pair minimization itself is in XZ.
- `search_radius_tolerance_m` — small linear tolerance applied to the radius before squaring it.

## Limitations and next steps

- This first substep evaluates one cubic span per side. It does not yet enumerate every compatible span in a `VirtualRoadPath`.
- The grid resolution bounds how many distinct basins can be detected. Increase `closest_pair_sample_count` for unusually curved spans or closely spaced local minima; a future adaptive broad phase may be warranted after test/performance evidence.
- Step 5D2 is now implemented and user-verified. See `docs/step5d2_curve_tangent_closest_pair.md` for the bounded curve/tangent closest-pair API, result semantics, algorithm, tests, and remaining one-span limitation.
- This is standalone calculation code. It does not modify road topology, meshes, lane curves, junction patches, snapping, or placement.
