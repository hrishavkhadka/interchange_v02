# Step 7B-B1 — Local setback extent and remaining-road constraints

## Purpose

Validate the read-only boundary stations from Step 7B-A against two explicit policy limits. This stage does not change placement geometry, road topology, or cross-sections.

## API

`JunctionBoundarySetbackConstraintValidator.validate(placement_result, options)`

`placement_result` is the result of `JunctionBoundarySetbackPlacer.place(...)`. Required options are:

- `maximum_junction_extent_m`: finite and strictly positive.
- `minimum_remaining_road_length_m`: finite and non-negative.

These values are mandatory caller inputs. The planning document explicitly leaves the project-wide threshold values to be selected; B1 does not create defaults.

## Constraint definitions

### Maximum junction extent

`boundary_extent_from_port_m = abs(boundary_station_m)`

The extent is measured from the physical road-end port along the approach station axis. Using the absolute value bounds both a positive boundary that consumes road length and a negative boundary positioned on the finite inward tangent. A value equal to the limit is accepted within the 1 mm station tolerance.

### Minimum remaining road length

`remaining_road_length_checked_m = remaining_path_length_m`

This is the distance from the placed boundary station outward to the terminus of the continuous `VirtualRoadPath`. It follows the actual 3D arc length and can include compatible waypoint segments. A negative boundary station lies inside the junction, so the placer reports the full physical virtual-path length as the remaining road distance. The minimum is accepted at equality within the 1 mm tolerance.

This per-approach check does not yet calculate the open road gap between two setback boundaries.

## Result semantics

Each placed approach receives both check records, a list of failed constraint IDs, and `constraint_status` (`accepted` or `rejected`). An approach without a placed boundary is retained as `not_evaluated`; no boundary is fabricated. Malformed placed metrics are rejected per approach without invalidating other well-formed records. Duplicate or empty approach IDs invalidate the input snapshot.

The top-level `valid` flag indicates that the input was structurally evaluable, not that every approach passed. `status` distinguishes all-pass, partial-pass, all-fail, and no-placement cases. The result is read-only and does not mutate its source placement dictionary.

The result always reports `adjacent_junction_separation_evaluated = false`, `adjacent_junction_separation_status = deferred_to_step_7b_b2`, and `ready_for_cross_section = false`.

## Scope boundary: Step 7B-B2

Adjacent-junction separation requires two matching placement results at opposite ends of the same continuous road chain. The usable section is the shared chain length minus the boundary station consumed from each end. A one-sided distance to the far junction's physical port is not equivalent to boundary-to-boundary clearance. B2 will validate paired identities and calculate that remaining section; B1 deliberately does not claim to do so.

## Tests

`res://scripts/tests/junction_boundary_setback_constraint_validator_test.gd` covers both thresholds, equality limits, negative station extent, simultaneous failures, missing/invalid options, per-approach malformed metrics, not-evaluated records, duplicate identities, read-only behaviour, and the explicit B2 deferral.

No in-editor check is needed; this is an isolated read-only calculation.
