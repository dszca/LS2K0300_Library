#!/usr/bin/env python3
"""Compare the deployed full-contour upper edge with a seed-local bottom-band edge."""

import argparse
from pathlib import Path

import cv2

from compare_red_roi_algorithms import (
    DX,
    DY,
    MAX_UPPER_Y_JUMP,
    MIN_FIT_COLUMNS,
    Component,
    component_from_boundary,
    draw_component,
    find_component,
    is_outer_red,
    is_red,
    seed_stream,
    trace_closed_boundary,
)


THRESHOLDS = (110, 90, 90)
MAX_COMPONENT_ATTEMPTS = 3


def select_bottom_run(rows):
    """Choose the smooth, lowest contiguous boundary run from one contour."""
    best = None
    best_score = None
    run_start = 0
    for index in range(1, len(rows) + 1):
        ends_run = (
            index == len(rows)
            or rows[index][0] != rows[index - 1][0] + 1
            or abs(rows[index][2] - rows[index - 1][2]) > MAX_UPPER_Y_JUMP
        )
        if not ends_run:
            continue

        run = rows[run_start:index]
        if len(run) >= MIN_FIT_COLUMNS:
            average_lower_y = sum(row[2] for row in run) / len(run)
            span_x = run[-1][0] - run[0][0] + 1
            score = len(run) * 8 + average_lower_y * 2 + span_x
            if best_score is None or score > best_score:
                best = run
                best_score = score
        run_start = index
    return best


def select_local_top_run(image, bottom_run):
    """For each lower-boundary column, keep only its directly connected red segment."""
    rows = []
    for x, _ignored_upper_y, lower_y in bottom_run:
        top_y = lower_y
        while top_y > 0 and is_red(image, x, top_y - 1, *THRESHOLDS):
            top_y -= 1
        rows.append((x, top_y, lower_y))

    best = None
    best_score = None
    run_start = 0
    for index in range(1, len(rows) + 1):
        ends_run = (
            index == len(rows)
            or rows[index][0] != rows[index - 1][0] + 1
            or abs(rows[index][1] - rows[index - 1][1]) > MAX_UPPER_Y_JUMP
        )
        if not ends_run:
            continue

        run = rows[run_start:index]
        if len(run) >= MIN_FIT_COLUMNS:
            average_lower_y = sum(row[2] for row in run) / len(run)
            span_x = run[-1][0] - run[0][0] + 1
            score = len(run) * 8 + average_lower_y * 2 + span_x
            if best_score is None or score > best_score:
                best = run
                best_score = score
        run_start = index
    return best


def component_from_bottom_band(image, points, seed):
    columns = {}
    for x, y in points:
        columns.setdefault(x, []).append(y)
    contour_rows = [(x, min(columns[x]), max(columns[x])) for x in sorted(columns)]
    bottom_run = select_bottom_run(contour_rows)
    if bottom_run is None:
        return None

    local_top_run = select_local_top_run(image, bottom_run)
    if local_top_run is None:
        return None

    xs = [row[0] for row in local_top_run]
    upper_ys = [row[1] for row in local_top_run]
    lower_ys = [row[2] for row in local_top_run]
    point_count = len(local_top_run)
    sum_x = sum(xs)
    sum_y = sum(upper_ys)
    denominator = point_count * sum(x * x for x in xs) - sum_x * sum_x
    slope = 0.0 if abs(denominator) < 0.0001 else (
        (point_count * sum(x * y for x, y in zip(xs, upper_ys)) - sum_x * sum_y) / denominator
    )
    intercept = (sum_y - slope * sum_x) / point_count
    first_y = round(slope * xs[0] + intercept)
    last_y = round(slope * xs[-1] + intercept)
    return Component(
        points=points,
        min_x=xs[0],
        max_x=xs[-1],
        first_y=first_y,
        last_y=last_y,
        lower_first_y=lower_ys[0],
        lower_last_y=lower_ys[-1],
        lower_max_y=max(lower_ys),
        area=point_count,
        seed=seed,
    )


def find_bottom_band_component(image):
    skipped_boundary_points = set()
    attempts = 0
    for x, y in seed_stream(image, "near_first"):
        if (x, y) in skipped_boundary_points or not is_outer_red(image, x, y, THRESHOLDS):
            continue
        back = None
        for dx, dy in zip(DX, DY):
            if not is_red(image, x + dx, y + dy, *THRESHOLDS):
                back = (x + dx, y + dy)
                break
        if back is None:
            continue
        points = trace_closed_boundary(image, x, y, back[0], back[1], THRESHOLDS)
        if points is None:
            continue

        attempts += 1
        component = component_from_bottom_band(image, points, (x, y))
        if component is not None:
            return component, attempts
        skipped_boundary_points.update(points)
        if attempts >= MAX_COMPONENT_ATTEMPTS:
            break
    return None, attempts


def describe(component, attempts):
    if component is None:
        return f"no valid component after {attempts} trace attempts"
    return (
        f"seed={component.seed}, cols={component.area}, upper=({component.min_x},{component.first_y})-"
        f"({component.max_x},{component.last_y}), lower_max={component.lower_max_y}, attempts={attempts}"
    )


def compare(path, output_dir):
    full = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if full is None:
        raise RuntimeError(f"cannot read {path}")
    small = cv2.resize(full, (160, 120), interpolation=cv2.INTER_AREA)

    full_contour, full_attempts = find_component(small, THRESHOLDS, "near_first", MAX_COMPONENT_ATTEMPTS)
    bottom_band, bottom_attempts = find_bottom_band_component(small)
    current_panel = draw_component(full,
                                   full_contour,
                                   (0, 0, 255),
                                   "CURRENT: full contour upper edge")
    bottom_band_panel = draw_component(full,
                                      bottom_band,
                                      (0, 255, 0),
                                      "PROPOSED: seed-local bottom band")
    comparison = cv2.hconcat((current_panel, bottom_band_panel))
    output = output_dir / f"{path.stem}_bottom_band_compare.png"
    if not cv2.imwrite(str(output), comparison):
        raise RuntimeError(f"cannot write {output}")

    print(f"{path.name}\n  full contour: {describe(full_contour, full_attempts)}"
          f"\n  bottom band:  {describe(bottom_band, bottom_attempts)}\n  output: {output}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("images", nargs="+", type=Path)
    parser.add_argument("--output-dir", default=Path("/tmp/red_roi_bottom_band_compare"), type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for image_path in args.images:
        compare(image_path, args.output_dir)


if __name__ == "__main__":
    main()
