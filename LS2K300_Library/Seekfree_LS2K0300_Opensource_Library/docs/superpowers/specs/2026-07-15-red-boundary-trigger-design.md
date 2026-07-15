# Red Boundary Trigger Design

## Goal

Replace the white-red-red trigger with an RGB red-component boundary trigger.
The same component supplies both the slowdown decision and the classification ROI.

## Data Flow

1. Scan the existing 160x120 red-search region in the current order.
2. Use the first RGB-red pixel as a seed candidate.
3. Find a red/non-red boundary seed for that component and trace its closed outer
   boundary with the existing eight-neighbor Moore tracer.
4. Reject components connected to a tracked road edge, as before.
5. Derive continuous upper and lower envelopes from the traced contour.
6. Use the component column count and lower envelope height for thresholds:
   `RED_EDGE_SLOWDOWN_MIN_POINTS` enables slowdown and
   `RED_EDGE_TRIGGER_MIN_POINTS` enables ROI construction and inference.

## Constraints

- The white background threshold and white-red-red transition are removed from
  the red block classification trigger path.
- RGB red thresholds remain unchanged.
- A closed contour and the existing minimum contour length remain required to
  reject red noise and open fragments.
- The road-edge connection rejection remains required to avoid treating a red
  obstacle as a classification target.
- No HSV conversion is added.

## Verification

- A regression test uses the supplied 2026-07-15 image and verifies that the
  red component reaches both the slowdown and recognition thresholds.
- Existing component-mapping tests continue to pass.
