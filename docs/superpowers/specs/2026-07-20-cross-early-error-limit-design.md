# Cross Early Error Limit Design

## Goal

During the initial 4,000 encoder-distance units after entering a crossroad, the
line search begins from the raised row already selected by `if_shizi()`. In the
same interval, the final steering error must remain in the inclusive range
`[-7.0f, 7.0f]` pixels.

## Scope

- Keep the existing crossroad entry, exit, mileage, and raised-search-row
  behavior unchanged.
- Add an independently configurable crossroad early-stage error limit, with a
  default of `7.0f` pixels.
- Reuse the existing symmetric-clamp behavior by extracting its generic part;
  do not make crossroad behavior depend on the slope-only configuration.
- Apply the crossroad limit only while `shizi == 1 && len_shizi < 4000`.
- Preserve the existing slope, roundabout, and detour error behavior outside
  that interval.

## Data Flow

1. `if_shizi()` maintains `len_shizi` and uses the early-stage condition to
   start its raised-row line search.
2. `PIDController::get_error()` obtains the active preview point and calculates
   the signed lateral error.
3. `apply_tracking_error_constraints()` first retains the existing roundabout,
   detour, and slope adjustments.
4. The new crossroad early-stage clamp runs last, so the value written to
   `error` and `g_error_snapshot` cannot exceed `+7.0f` or go below `-7.0f`.

## Error Handling

- A non-positive crossroad limit disables only the new crossroad clamp.
- The limit is symmetric, preserving the sign of a valid steering correction.
- The normal error path resumes automatically when the crossroad ends or
  `len_shizi` reaches 4,000.

## Validation

- Add focused regression coverage for values within the limit, positive and
  negative saturation, the 4,000-boundary release, and non-crossroad frames.
- Build the local target and run the focused test after the code change.
