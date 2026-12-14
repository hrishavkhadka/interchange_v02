# Step 7B-A — Chain-based setback station placement

## Purpose

Apply the configured setback distance to each selected Step 7A reference station and evaluate the resulting boundary station on the approach's actual calculation geometry. This is read-only and does not materialize waypoints or change any road/graph data.

## API

`JunctionBoundarySetbackPlacer.place(selection_result, enumeration_result, options = {})`

The `selection_result` must be the read-only output of `JunctionBoundaryCandidateSelector.select()`. The matching `enumeration_result` supplies the original `VirtualRoadPath` objects and approach metadata. Both results must refer to the same node and have matching approach identities.

## Setback rule

The approach coordinate is the Step 7A convention: station zero is the physical road-end cross-section, and positive station runs outward from the junction into the road. The boundary station is:

`boundary_station_m = reference_station_m + setback_distance_m`

The default setback is 2.0 m, an initial configurable value from the rebuild plan. The caller can override it with `options.setback_distance_m`. The value must be finite and non-negative.

## Geometry evaluation

- If the resulting station is negative, evaluate `physical_port + outward_tangent * station` on the finite inward tangent continuation. Reject a result that exceeds the tangent extension reported by Step 7A.
- If the station is non-negative, sample `VirtualRoadPath.sample_at_distance()` using true 3D arc length. Reject a result beyond the available virtual chain. Sampling across an ordinary waypoint naturally resolves to the source segment that owns the boundary station; no waypoint is absorbed or modified.
- The outward tangent remains oriented away from the junction, including when the source `Curve3D` is traversed in reverse.

## Result

The top-level result reports the configurable setback, node identity, counts, and an explicit read-only status. Each approach record reports its selected candidate and kind, reference/boundary stations, boundary centreline position, path-oriented tangent, sample source, owning segment/UID/span/parameter, virtual-path entry index, number of crossed waypoints, road width/lane count, remaining chain length, and remaining length on the first physical segment. Missing references and invalid/out-of-range stations are reported per approach without fabricating a boundary position.

The placer validates the Step 7A and Step 6A snapshots: node IDs, approach IDs/counts, source segment identity, endpoint orientation, physical port, outward tangent, physical-segment length, and total path length. It does not mutate the source curves, path, road graph, nodes, segments, or selected reference records.

## Tests

`res://scripts/tests/junction_boundary_setback_placer_test.gd` covers the default 2 m setback, configurable distance, crossing an ordinary waypoint, reversed native traversal, negative tangent stations, transition from tangent to the physical path, path-end rejection, sloped 3D arc-length sampling, missing references, invalid distance, node mismatch, approach identity mismatch, and read-only result flags.

## Non-goals / next increment

This is Step 7B-A only. It does not enforce maximum junction extent, minimum remaining road length, or adjacent-junction boundary separation. Step 7B-B1 validates the first two against explicitly supplied thresholds; Step 7B-B2 compares paired placement results to validate the usable road section between adjacent junction boundaries. No project-wide policy thresholds are invented here. It also does not construct the final lane/road cross-section, generate a debug overlay, build a junction patch, absorb waypoints, create lane connectors, or integrate with live road placement/rendering.
