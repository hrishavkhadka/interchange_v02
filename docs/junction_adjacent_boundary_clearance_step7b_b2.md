# Step 7B-B2 — Adjacent-junction boundary clearance

## Purpose

Compare setback placements at both ends of the same continuous compatible road chain. B1 checks each approach independently; B2 checks the actual usable road section between two proposed junction boundaries.

This is a read-only calculation. It does not merge junctions, modify road topology, absorb waypoints, build cross-sections, or construct junction meshes.

## API

`JunctionAdjacentBoundaryClearanceValidator.validate_pair(placement_a, enumeration_a, placement_b, enumeration_b, options)`

Each placement result must be paired with the Step 6A lane-pair enumeration result produced from the same junction. The two enumeration snapshots provide node objects, physical approach identities, `VirtualRoadPath` objects, and source segment identities.

Required option:

- `minimum_adjacent_junction_clearance_m`: finite and non-negative. This is mandatory caller input. The rebuild plan has not selected a project-wide default.

## Matching the shared road chain

A path from junction A is considered a candidate only when its `VirtualRoadPath.stop_node` is junction B's node. The reverse path from junction B must stop at junction A's node. The two paths must then contain:

1. The same `RoadSegment` object references in exact reverse entry order.
2. Opposite `from_is_start` traversal flags for every corresponding source segment.
3. Matching per-segment lengths and total 3D arc length within the 1 cm chain-snapshot tolerance.
4. Mirrored cumulative entry stations (`A.start = L - B.end` and `A.end = L - B.start`).

This uses source identity, not spatial proximity. Two parallel roads between the same junctions remain separate chain matches; unrelated roads that happen to occupy the same coordinates are not treated as one continuous road. Multiple compatible ordinary waypoints are supported because each `VirtualRoadPath` already preserves its ordered source entries.

The placement/enumeration node IDs must agree, the two junction nodes must be distinct, approach IDs must be unique, and each path must be a valid connected snapshot beginning at its enumerated physical port. Ambiguous or asymmetric reverse matches are reported as rejected pair matches rather than guessed. Approaches that do not reach the other junction are reported as unmatched/non-adjacent; they are not assigned a fabricated clearance.

## Clearance calculation

Boundary stations are measured outward from each junction's physical port along its respective `VirtualRoadPath`. Positive stations consume the connecting road chain. Negative stations lie on the finite inward tangent, inside the junction, and consume no physical chain length.

For shared chain length `L` and boundary stations `s_A`, `s_B`:

```text
consumed_A = clamp(s_A, 0, L)
consumed_B = clamp(s_B, 0, L)
raw_usable_length = L - consumed_A - consumed_B
usable_road_length = max(0, raw_usable_length)
boundary_overlap = max(0, -raw_usable_length)
```

The pair is accepted only when the raw usable length is non-negative and meets the caller-supplied minimum, allowing the 1 cm distance comparison tolerance for the requested minimum. That tolerance never permits a negative physical gap: even a sub-centimetre overlap is rejected and reported separately. The clamped usable length is zero while the signed raw length remains available for diagnosis.

For each side, B2 revalidates that the station is within the finite inward tangent and shared chain bounds, that the reported boundary position is finite, and that `remaining_path_length_m` matches `max(0, L - max(0, s))` within 1 cm. Missing/unplaced boundary records remain `not_evaluated`; they are never treated as accepted.

## Result semantics

The top-level result includes `pair_results`, matched/evaluated/accepted/rejected/not-evaluated counts, unmatched approach IDs, the explicit minimum clearance, and `all_matched_chain_clearances_accepted`. Each accepted/rejected pair retains both approach IDs, both junction IDs, ordered source segment UIDs, shared chain length, boundary stations, consumed lengths, usable length, overlap, and clearance margin.

`ready_for_cross_section` is always `false`: passing the adjacent-junction spacing check alone does not authorize 7C cross-section construction. The caller must also have successful 7B-B1 local checks for the relevant approaches, and 7C must independently validate the cross-sections.

A valid `no_shared_approach_chains` result means the two supplied junction snapshots have no continuous compatible approach chain between them. It does not mean adjacent-junction clearance was evaluated. `pair_matching_failed` indicates that one or more paths terminate at the other junction but no unique exact reverse path could be established.

## Tests

`res://scripts/tests/junction_adjacent_boundary_clearance_validator_test.gd` covers reverse-path matching, minimum equality, insufficient gap, overlapping boundaries, negative tangent stations, mixed negative/positive stations, multi-segment waypoint chains, parallel chains retained independently, non-adjacent paths, mismatched source-chain identity, missing placements, required/invalid thresholds, distinct node identities, stale/out-of-range metrics, duplicate approach IDs, and read-only behaviour.

No in-editor check is required for this increment because it is read-only path/constraint evaluation. Godot 4.7.2 runtime verification must still be performed locally.
