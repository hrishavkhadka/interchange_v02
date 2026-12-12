JUNCTION GEOMETRY REBUILD — STEP 5D1
Bounded offset-curve / offset-curve closest pairs

SCOPE
-----
This patch adds a standalone closest-pair query for two mathematical offset cubic
spans. It does not change road construction, junction membership, junction
boundaries, meshes, lane connectors, snapping, placement, or rendering.

The new API is:

  BoundedGeometryIntersections.closest_bounded_offset_curve_pair(...)

It reuses Step 5C to preserve an actual bounded projected intersection as an
actual intersection. If Step 5C finds no isolated intersection, it samples a
bounded two-parameter grid, identifies disconnected local-minimum basins, groups
connected flat minima (for example, parallel straight offsets), and refines each
basin independently using bounded alternating golden-section minimization.

Both positions of a closest pair must lie inside the horizontal search disk. The
source Bezier parameter bounds are retained. Horizontal separation and vertical
separation are reported independently. Coincident projected intervals remain
explicitly classified as coincident intervals.

APPLY
-----
First ensure the verified Step 5C chord-evidence-association state is committed
and your working tree is clean. Then, from the project root:

  git status --short
  git switch -c junction-geometry-step5d1-curve-curve-closest-pair

  git apply --check "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5d1_curve_curve_closest_pair.patch"
  git apply "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5d1_curve_curve_closest_pair.patch"
  git diff --check
  git diff --stat

TEST
----
Run the new test first:

  godot --headless --path . --script res://scripts/tests/bounded_offset_curve_closest_pair_test.gd

Expected:

  [bounded_offset_curve_closest_pair] PASS: all tests passed

Then run the previous intersection tests:

  godot --headless --path . --script res://scripts/tests/bounded_geometry_intersections_test.gd
  godot --headless --path . --script res://scripts/tests/bounded_offset_curve_intersections_test.gd
  godot --headless --path . --script res://scripts/tests/bounded_offset_curve_curve_intersections_test.gd

And retain the earlier geometry foundation regressions:

  godot --headless --path . --script res://scripts/tests/offset_curve_geometry_test.gd
  godot --headless --path . --script res://scripts/tests/curve_math_test.gd
  godot --headless --path . --script res://scripts/tests/virtual_road_path_test.gd

WHAT THE NEW TEST COVERS
------------------------
- Parallel offset paths: correct separation and deterministic centre-nearest pair.
- Continuum of parallel minima is one connected minimum basin.
- A true projected curve/curve intersection remains an actual intersection.
- Two disconnected endpoint minima are both retained and refined.
- Both source parameter intervals are enforced.
- Both pair positions must lie inside the search radius.
- Vertical separation is reported independently from XZ closest distance.
- Null input is rejected.

EDITOR CHECKS
-------------
No in-editor check is required for this substep. The helper is not integrated into
live road or junction geometry. This step is purely mathematical and read-only.

LIMITATIONS
-----------
- One source cubic span per curve per call. VirtualRoadPath span enumeration and
  result aggregation are not included yet.
- Grid resolution determines how many disconnected minima can be seeded. The
  default is 48 subdivisions per span (49 samples each); `closest_pair_sample_count`
  can be raised up to 192 for unusually curved spans or closely spaced minima.
- Curve/tangent closest-pair queries are Step 5D2, not included in this patch.

RUNTIME NOTE
------------
This patch was source-reviewed and its numerical fixtures were independently
checked, but Godot 4.7.2 is not available in the patch-building environment. The
headless GDScript tests above must pass in the user's project before committing.
