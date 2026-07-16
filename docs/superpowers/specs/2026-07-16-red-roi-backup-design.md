# Red ROI Backup Design

## Goal

When the first valid red-object ROI is produced, save only that ROI to disk rather than the complete camera frame. The saved image must be the affine-normalized ROI at its original crop dimensions, before it is resized to the 48x48 classifier input.

## Scope

- Change the disk-write source in `cache_red_roi_buffers()` from the selected full frame to `roi_src`.
- Keep the one-successful-save guard and retry-on-write-failure behavior.
- Keep the existing save path, red-trigger detection, preview box, ROI cache, and model input unchanged.
- Update comments and diagnostic output to identify the artifact as an ROI backup.

## Data Flow

1. `build_red_roi_from_component()` derives the visible quadrilateral and uses an affine transform to create `roi`.
2. The function passes that image to `cache_red_roi_buffers()` as `roi_src`.
3. The cache function continues resizing `roi_src` into the existing 48x48 model-input cache.
4. Under the existing one-time backup feature flag, the same `roi_src` is written once to the configured path. A failed write leaves the guard clear, allowing a later valid ROI to retry.

## Validation

- A focused source-level regression test checks that the backup block writes `roi_src`, not `frame` or `frame2`.
- The existing build/test entry point is run after the change, plus a whitespace diff check.
