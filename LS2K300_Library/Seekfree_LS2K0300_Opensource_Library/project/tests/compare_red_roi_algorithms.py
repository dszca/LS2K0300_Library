#!/usr/bin/env python3
"""Render current and proposed red-ROI geometry side by side on BMP captures."""

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import cv2


DX = (1, 1, 0, -1, -1, -1, 0, 1)
DY = (0, 1, 1, 1, 0, -1, -1, -1)
SCAN_X_MIN = 50
SCAN_X_MAX = 110
SCAN_START_Y = 90
MAX_TRACE_POINTS = 512
MIN_TRACE_POINTS = 18
MIN_FIT_COLUMNS = 5
MAX_UPPER_Y_JUMP = 4
SLOWDOWN_MIN_COLUMNS = 4
ROI_WIDTH = 50
ROI_HEIGHT = 36
ANGLE_SCALE = 1.5
ANGLE_SCALE_MIN_DEG = 10.0


@dataclass
class Component:
    points: list
    min_x: int
    max_x: int
    first_y: int
    last_y: int
    lower_first_y: int
    lower_last_y: int
    lower_max_y: int
    area: int
    seed: tuple


def is_red(image, x, y, r_min, g_max, b_max):
    if x < 0 or x >= image.shape[1] or y < 0 or y >= image.shape[0]:
        return False
    b, g, r = (int(value) for value in image[y, x])
    return r >= r_min and g <= g_max and b <= b_max


def is_outer_red(image, x, y, thresholds):
    if not is_red(image, x, y, *thresholds):
        return False
    return any(not is_red(image, x + DX[direction], y + DY[direction], *thresholds)
               for direction in range(8))


def direction_index(from_x, from_y, to_x, to_y):
    for direction in range(8):
        if to_x - from_x == DX[direction] and to_y - from_y == DY[direction]:
            return direction
    return -1


def trace_closed_boundary(image, seed_x, seed_y, back_x, back_y, thresholds):
    points = []
    point_x = seed_x
    point_y = seed_y
    for _ in range(MAX_TRACE_POINTS):
        points.append((point_x, point_y))
        back_direction = direction_index(point_x, point_y, back_x, back_y)
        if back_direction < 0:
            return None

        next_direction = -1
        for step in range(1, 9):
            direction = (back_direction + step) % 8
            if is_red(image, point_x + DX[direction], point_y + DY[direction], *thresholds):
                next_direction = direction
                back_x = point_x + DX[(direction + 7) % 8]
                back_y = point_y + DY[(direction + 7) % 8]
                break
        if next_direction < 0:
            return None

        point_x += DX[next_direction]
        point_y += DY[next_direction]
        if len(points) >= MIN_TRACE_POINTS and (point_x, point_y) == (seed_x, seed_y):
            return points
    return None


def component_from_boundary(points, seed):
    columns = {}
    for x, y in points:
        columns.setdefault(x, []).append(y)
    rows = [(x, min(columns[x]), max(columns[x])) for x in sorted(columns)]

    best_run = None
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
            average_y = sum(row[1] for row in run) / len(run)
            span_x = run[-1][0] - run[0][0] + 1
            score = len(run) * 8 - average_y * 2 + span_x
            if best_score is None or score > best_score:
                best_score = score
                best_run = run
        run_start = index
    if best_run is None:
        return None

    xs = [row[0] for row in best_run]
    ys = [row[1] for row in best_run]
    count = len(best_run)
    sum_x = sum(xs)
    sum_y = sum(ys)
    denominator = count * sum(x * x for x in xs) - sum_x * sum_x
    slope = 0.0 if abs(denominator) < 0.0001 else (
        (count * sum(x * y for x, y in zip(xs, ys)) - sum_x * sum_y) / denominator
    )
    intercept = (sum_y - slope * sum_x) / count
    first_y = round(slope * xs[0] + intercept)
    last_y = round(slope * xs[-1] + intercept)
    return Component(
        points=points,
        min_x=xs[0],
        max_x=xs[-1],
        first_y=first_y,
        last_y=last_y,
        lower_first_y=best_run[0][2],
        lower_last_y=best_run[-1][2],
        lower_max_y=max(row[2] for row in best_run),
        area=count,
        seed=seed,
    )


def seed_stream(image, order):
    if order == "x_first":
        for x in range(SCAN_X_MIN, SCAN_X_MAX + 1):
            for y in range(SCAN_START_Y, -1, -1):
                yield x, y
    else:
        for y in range(SCAN_START_Y, -1, -1):
            for x in range(SCAN_X_MIN, SCAN_X_MAX + 1):
                yield x, y


def find_component(image, thresholds, order, retry_components):
    skipped_boundary_points = set()
    attempts = 0
    for x, y in seed_stream(image, order):
        if (x, y) in skipped_boundary_points or not is_outer_red(image, x, y, thresholds):
            continue
        back = None
        for direction in range(8):
            if not is_red(image, x + DX[direction], y + DY[direction], *thresholds):
                back = (x + DX[direction], y + DY[direction])
                break
        if back is None:
            continue
        points = trace_closed_boundary(image, x, y, back[0], back[1], thresholds)
        if points is None:
            continue
        attempts += 1
        component = component_from_boundary(points, (x, y))
        if component is not None and component.area >= SLOWDOWN_MIN_COLUMNS:
            return component, attempts
        skipped_boundary_points.update(points)
        if attempts >= retry_components:
            return None, attempts
    return None, attempts


def roi_corners(component):
    left_x = component.min_x * 2.0
    left_y = component.first_y * 2.0
    right_x = component.max_x * 2.0
    right_y = component.last_y * 2.0
    edge_angle = math.atan2(right_y - left_y, right_x - left_x)
    if abs(math.degrees(edge_angle)) >= ANGLE_SCALE_MIN_DEG:
        edge_angle *= ANGLE_SCALE
    ux = math.cos(edge_angle)
    uy = math.sin(edge_angle)
    nx = -uy
    ny = ux
    if ny > 0.0:
        nx = -nx
        ny = -ny

    middle_x = (left_x + right_x) * 0.5
    middle_y = (left_y + right_y) * 0.5
    half_width = (ROI_WIDTH - 1.0) * 0.5
    height = ROI_HEIGHT - 1.0
    return [
        (middle_x - ux * half_width + nx * height, middle_y - uy * half_width + ny * height),
        (middle_x + ux * half_width + nx * height, middle_y + uy * half_width + ny * height),
        (middle_x + ux * half_width, middle_y + uy * half_width),
        (middle_x - ux * half_width, middle_y - uy * half_width),
    ]


def draw_component(image, component, color, title):
    canvas = image.copy()
    cv2.putText(canvas, title, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    if component is None:
        cv2.putText(canvas, "NO VALID ROI", (8, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
        return canvas

    for index, point in enumerate(component.points):
        next_point = component.points[(index + 1) % len(component.points)]
        cv2.line(canvas, (point[0] * 2, point[1] * 2), (next_point[0] * 2, next_point[1] * 2), (0, 255, 0), 1, cv2.LINE_AA)
    cv2.line(canvas,
             (component.min_x * 2, component.first_y * 2),
             (component.max_x * 2, component.last_y * 2),
             (255, 0, 0), 1, cv2.LINE_AA)
    cv2.line(canvas,
             (component.min_x * 2, component.lower_first_y * 2),
             (component.max_x * 2, component.lower_last_y * 2),
             (255, 255, 0), 1, cv2.LINE_AA)
    corners = [(round(x), round(y)) for x, y in roi_corners(component)]
    for index in range(4):
        cv2.line(canvas, corners[index], corners[(index + 1) % 4], color, 1, cv2.LINE_AA)
    cv2.putText(canvas,
                f"seed={component.seed} cols={component.area} bottom={component.lower_max_y}",
                (8, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.36, color, 1, cv2.LINE_AA)
    return canvas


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

    current, current_attempts = find_component(small, (120, 70, 70), "x_first", 1)
    proposed, proposed_attempts = find_component(small, (110, 90, 90), "near_first", 3)
    current_panel = draw_component(full, current, (0, 0, 255), "CURRENT: x-first, RGB 120/70, x1.5")
    proposed_panel = draw_component(full, proposed, (0, 255, 0), "PROPOSED: near-first, RGB 110/90, x1.5")
    comparison = cv2.hconcat((current_panel, proposed_panel))
    output = output_dir / f"{path.stem}_compare.png"
    if not cv2.imwrite(str(output), comparison):
        raise RuntimeError(f"cannot write {output}")

    print(f"{path.name}\n  current:  {describe(current, current_attempts)}\n  proposed: {describe(proposed, proposed_attempts)}\n  output: {output}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("images", nargs="+", type=Path)
    parser.add_argument("--output-dir", default=Path("/tmp/red_roi_compare"), type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for image in args.images:
        compare(image, args.output_dir)


if __name__ == "__main__":
    main()
