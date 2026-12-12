JUNCTION GEOMETRY REBUILD — STEP 5D1 FOLLOW-UP
Parallel closest-pair continuum selection

PURPOSE
-------
Fixes deterministic selection for two straight, parallel offset spans whose
projected longitudinal intervals overlap. Such spans have a one-dimensional
continuum of equal horizontal closest pairs. The generic 2D parameter-grid /
coordinate-descent path can remain at an arbitrary point on the flat diagonal
minimum valley, even when the requested junction/search centre identifies a
better representative.

IMPLEMENTATION
--------------
Before the general grid solver, the query now attempts a deliberately narrow
analytic path:

1. Evaluate five points on each bounded offset span.
2. Confirm each projected offset lies on its endpoint chord within a configurable
   straightness tolerance (default 0.1 mm).
3. Confirm the two chord directions are parallel within a strict configurable
   sine tolerance (default 1e-6).
4. Confirm both offset spans progress monotonically along their respective lines.
5. Find the overlap of their longitudinal projection intervals.
6. Project the search centre onto that shared interval.
7. Invert the station-to-Bezier-parameter mapping independently for each span by
   bounded bisection, including reversed traversal.
8. Validate both resulting positions against the search radius and return the
   selected pair as one connected minimum basin.

Curved, non-parallel, non-monotonic, non-overlapping, or coincident spans continue
through the existing general solver / Step 5C intersection handling.

APPLY
-----
This is incremental on top of the exact Step 5D1 patch state supplied previously.
Ensure the current Step 5D1 work is preserved and your working tree is clean.

  git status --short
  git switch -c junction-geometry-step5d1-parallel-continuum-fix

  git apply --check "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5d1_parallel_continuum_fix.patch"
  git apply "D:\interchange_versions\interchange2\git_patches\junction_geometry_step5d1_parallel_continuum_fix.patch"
  git diff --check
  git diff --stat

TEST
----
Run:

  godot --headless --path . --script res://scripts/tests/bounded_offset_curve_closest_pair_test.gd

Expected:

  [bounded_offset_curve_closest_pair] PASS: all tests passed

The test includes the original forward-parallel continuum case and an added
reversed-span case. Also rerun the Step 5A, 5B, and 5C intersection tests, plus the
Step 1 offset evaluator, Step 2 curve math, and Step 3 virtual path tests.

EDITOR CHECKS
-------------
None required. This patch only changes the standalone closest-pair utility,
its unit test, and supporting documentation. It does not connect to road
construction, junction geometry, snapping, or rendering.

RUNTIME NOTE
------------
The patch was clean-application checked against the supplied Step 5D1 source
snapshot. Godot 4.7.2 was not available in the patch-building environment; run the
headless test above before committing.
