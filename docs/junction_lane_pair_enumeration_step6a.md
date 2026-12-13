# Junction Lane-Pair Enumeration — Step 6A

## Scope

Step 6A adds a read-only topology/metadata pass that enumerates every incoming lane against every outgoing lane at a classified junction, excluding pairs whose lanes belong to the same physical approach.

It does not calculate lane-path intersections or closest approaches, choose boundary stations, create lane connectors, modify the road graph, or connect to live placement/rendering.

## Entry point

`JunctionLanePairEnumerator.enumerate(node, max_chain_segments = 256)`

The method first delegates junction eligibility to `JunctionInteractionDetector.classify_node()`. An ordinary waypoint or continuous connection returns `status = "not_a_junction"`. An indeterminate classification or invalid registered approach returns `valid = false` with a reason.

## Approach and lane conventions

Each registered endpoint at the junction is one physical approach. Its `VirtualRoadPath` starts at that physical port and travels away from the junction, crossing only compatible ordinary degree-two waypoints.

The lane layout is converted to this outward path direction:

- `F` travels away from the junction and is an outgoing lane.
- `B` travels toward the junction and is an incoming lane.

When the source segment is traversed in reverse, lane order is reversed, `F`/`B` are flipped, and the native lateral offset sign is inverted. This preserves both lane identity and left/right position through reversed source segments.

Each lane descriptor stores `path_segments`, one record per virtual-chain source segment. Each record preserves the source segment/curve, source lane index/direction, path direction, native offset, path-oriented offset, source traversal direction, cumulative path station interval, and number of Bezier spans. Step 6B can use these records to invoke the Step 5 solvers on each source span without fitting or resampling a new curve.

## Result structure

A successful result includes:

- `approaches`: the physical approach records and their lane descriptors;
- `incoming_lanes` and `outgoing_lanes`: lane descriptors separated by movement role;
- `lane_pairs`: the full incoming × outgoing Cartesian set, minus same-approach pairs;
- stable pair identifiers and approach/lane metadata;
- `is_read_only = true`.

This stage deliberately does not restrict candidates using `LaneArcAlgorithm`, traffic routing, or outermost-lane heuristics. Geometric feasibility and candidate filtering belong to the subsequent geometry stage.

## Test

Run:

```powershell
godot --headless --path . --script res://scripts/tests/junction_lane_pair_enumerator_test.gd
```
