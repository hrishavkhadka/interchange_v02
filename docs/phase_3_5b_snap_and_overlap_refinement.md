# Phase 3.5B — snapping and placement refinement

## Scope

This milestone softens placement restrictions and makes snapping targets less
ambiguous. It does not implement the per-port junction boundary-depth model or
waypoint merging; those remain Phase 4 / Phase 4.5 work.

## Changes

- Road-footprint overlap area and longitudinal budgets increase from 4.0 to 6.0
  times the relevant width products / maximum road width.
- Node and waypoint snap radii are reduced to 1.75 m and 0.70 m.
- The node center has a 0.65 m priority core. Outside that core, lane snapping
  is checked before junction-region snapping and waypoint fallback.
- Junction-region snapping tests the actual current visible footprint, without
  a fixed-radius exclusion ring around the node center.
- A cyan attachment must fit a width-scaled maximum port extent based on the
  root-sum-square widths of the incoming road and existing approaches. The
  limit is clamped between 6 m and 30 m. The current convex-hull area is also
  checked against 1.25 times the sum of squared approach widths. Phase 4 will
  replace this approximation with a cap on the final concave footprint.
- Lane snapping remains limited to each lane's half-width corridor and is
  prioritized over junction/segment snapping.
- Segment snapping is narrowed to a corridor around the road centerline,
  capped at 55% of lane width (with a 0.75 m minimum and road half-width cap).
- The endpoint exclusion for lane/segment splitting reduces from 1.0 m to
  0.45 m.
- Lane and segment cursor markers share the same amber colour.
- Guideline visuals and stored guide-direction influence both obey the
  Guideline toggle. The guideline visual activation radius is reduced to 10 m.

## Deferred work

- Per-approach junction patch depth and shared lane-boundary termination: Phase 4.
- Safe degree-two waypoint merge on extension-limit overflow, including
  candidate elevation reconstruction and rollback: Phase 4.5.
- Tangent-intersection-based asymmetric lane-connector handles: Phase 5.
- Final concave / multi-region junction area and elongation limits: Phase 4.
