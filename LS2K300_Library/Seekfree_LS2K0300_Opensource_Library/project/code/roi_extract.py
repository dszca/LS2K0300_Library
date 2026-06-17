#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROI 批处理脚本（与整车 image.cpp 当前红块裁剪逻辑对齐）

输入结构支持两种形式：
1. root/train|val|test/<class_name>/*.jpg
2. root/<class_name>/*.jpg

输出：
1. 默认保持与输入相同的 split 结构
2. 若输入没有 split，可用 --flat-as-split train 把结果写到 dst_root/train/<class_name>

当前脚本尽量对齐板端 image.cpp 的关键逻辑：
1. 原图先缩放到 160x120 做红块检测
2. 对 160x120 图做 OTSU 二值化，按板端 Pixle 语义找红块下沿白黑跳变
3. 黑点侧用 BGR 纯红阈值确认红块，只对 first/middle/last 三列继续向上找红块上沿
4. 用红块上沿斜率生成倾斜 ROI，仿射拉正后缩放到 64x64
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def clip(val: int, lo: int, hi: int) -> int:
    return max(lo, min(val, hi))


def is_image_file(path: Path) -> bool:
    return path.is_file() and path.suffix.lower() in IMAGE_EXTS


def read_bgr_image(path: Path) -> np.ndarray | None:
    file_bytes = np.fromfile(str(path), dtype=np.uint8)  # 原始文件字节：用 imdecode 兼容中文路径和非 ASCII 文件名
    if file_bytes.size == 0:
        return None
    return cv2.imdecode(file_bytes, cv2.IMREAD_COLOR)


def write_bgr_image(path: Path, image: np.ndarray) -> bool:
    path.parent.mkdir(parents=True, exist_ok=True)
    suffix = path.suffix if path.suffix else ".jpg"  # 输出扩展名：沿用目标路径后缀，未指定时默认 jpg
    ok, encoded = cv2.imencode(suffix, image)
    if not ok:
        return False
    encoded.tofile(str(path))
    return True


def detect_splits(src_root: Path) -> list[str]:
    split_names = ["train", "val", "test"]
    if all((src_root / split_name).is_dir() for split_name in split_names):
        return split_names
    return []


def iter_class_dirs(src_root: Path, split: str | None) -> list[Path]:
    base_dir = src_root / split if split else src_root  # 当前遍历根目录：有 split 时进入对应 train/val/test，否则直接用根目录
    if not base_dir.exists():
        return []

    class_dirs: list[Path] = []
    for child in sorted(base_dir.iterdir()):
        if not child.is_dir():
            continue
        if split is None and child.name in {"train", "val", "test"}:
            continue
        class_dirs.append(child)
    return class_dirs


@dataclass
class RedSearchWindow:
    x0: int  # 搜索窗口左边界（像素，基于 160x120 检测图）
    x1: int  # 搜索窗口右边界（像素，基于 160x120 检测图）
    y0: int  # 搜索窗口上边界（像素，基于 160x120 检测图）
    y1: int  # 搜索窗口下边界（像素，基于 160x120 检测图）


@dataclass
class RedTriggerComponent:
    valid: bool   # 是否找到满足条件的红块上沿
    minx: int     # 有效上沿点最小 x（像素，基于 160x120 检测图）
    miny: int     # 有效上沿点最小 y（像素，基于 160x120 检测图）
    maxx: int     # 有效上沿点最大 x（像素，基于 160x120 检测图）
    maxy: int     # 有效上沿点最大 y（像素，基于 160x120 检测图）
    first_y: int  # 从左到右第一个有效上沿点 y（像素，基于 160x120 检测图）
    last_y: int   # 从左到右最后一个有效上沿点 y（像素，基于 160x120 检测图）
    area: int     # 有效上沿列数（沿用字段名，便于和板端日志对应）
    center_x: int # 有效上沿中心 x（像素，基于 160x120 检测图）
    center_y: int # 有效上沿中心 y（像素，基于 160x120 检测图）


DEFAULT_RED_EDGE_SCAN_START_Y = 90
DEFAULT_RED_EDGE_SCAN_X_MIN = 50
DEFAULT_RED_EDGE_SCAN_X_MAX = 110
DEFAULT_RED_EDGE_SCAN_Y_STEP = 2
DEFAULT_RED_EDGE_BLACK_RUN_MIN = 2
DEFAULT_RED_EDGE_FIRST_POINT_SCAN_DOWN = 10
DEFAULT_RED_EDGE_SLOWDOWN_MIN_POINTS = 2
DEFAULT_RED_EDGE_TRIGGER_MIN_POINTS = 10
DEFAULT_RED_EDGE_SLOWDOWN_Y_MIN = 5
DEFAULT_RED_EDGE_TRIGGER_Y_MIN = 30
DEFAULT_RED_ROI_BOX_W = 35
DEFAULT_RED_ROI_BOX_H = 25
DEFAULT_RED_ROI_BOTTOM_MARGIN = 2
DEFAULT_RED_PURE_R_MIN = 170
DEFAULT_RED_PURE_G_MAX = 50
DEFAULT_RED_PURE_B_MAX = 50
DEFAULT_RED_BODY_GUARD_X_MARGIN = 20
DEFAULT_RED_BODY_GUARD_TOP_MARGIN = 2


def build_binary_image(gray: np.ndarray) -> np.ndarray:
    thr = cv2.threshold(gray, 0, 255, cv2.THRESH_OTSU)[1]
    white_ratio = float(np.count_nonzero(thr)) / float(thr.size) if thr.size else 0.0
    if white_ratio < 0.02 or white_ratio > 0.98:
        mean_thr = int(np.mean(gray))
        thr = cv2.threshold(gray, mean_thr, 255, cv2.THRESH_BINARY)[1]
    pixle = (thr > 127).astype(np.uint8)
    pixle[:, 0] = 0
    pixle[:, 1] = 0
    pixle[:, -2] = 0
    pixle[:, -1] = 0
    return pixle


def is_pure_red_pixel_bgr(pixel: np.ndarray, red_r_min: int, red_g_max: int, red_b_max: int) -> bool:
    b, g, r = int(pixel[0]), int(pixel[1]), int(pixel[2])
    return r >= red_r_min and g <= red_g_max and b <= red_b_max


def is_red_near_binary_edge(src_bgr: np.ndarray, edge_x: int, edge_y: int, red_r_min: int, red_g_max: int, red_b_max: int) -> bool:
    if edge_x < 0 or edge_x >= src_bgr.shape[1] or edge_y < 2 or edge_y >= src_bgr.shape[0]:
        return False
    return (
        is_pure_red_pixel_bgr(src_bgr[edge_y - 1, edge_x], red_r_min, red_g_max, red_b_max)
        or is_pure_red_pixel_bgr(src_bgr[edge_y - 2, edge_x], red_r_min, red_g_max, red_b_max)
    )


def find_red_upper_edge_y_in_column(
    src_bgr: np.ndarray,
    edge_x: int,
    red_start_y: int,
    red_r_min: int,
    red_g_max: int,
    red_b_max: int,
) -> int:
    if src_bgr.size == 0 or edge_x < 0 or edge_x >= src_bgr.shape[1]:
        return -1

    start_y = clip(red_start_y, 0, src_bgr.shape[0] - 1)
    seen_red = False
    top_red_y = -1
    for y in range(start_y, -1, -1):
        if is_pure_red_pixel_bgr(src_bgr[y, edge_x], red_r_min, red_g_max, red_b_max):
            seen_red = True
            top_red_y = y
            continue
        if seen_red:
            return top_red_y
    return top_red_y if seen_red else -1


def find_red_upper_edge_component(
    detect_img: np.ndarray,
    red_r_min: int,
    red_g_max: int,
    red_b_max: int,
    scan_top_cutoff: int,
    scan_x_min: int,
    scan_x_max: int,
    scan_y_step: int,
    black_run_min: int,
    first_point_scan_down: int,
    slowdown_min_points: int,
    trigger_min_points: int,
    trigger_y_min: int,
    slowdown_y_min: int,
) -> tuple[RedTriggerComponent, RedTriggerComponent]:
    rows, cols = detect_img.shape[:2]
    empty = RedTriggerComponent(False, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    if rows <= 0 or cols <= 0:
        return empty, empty

    pixle = build_binary_image(cv2.cvtColor(detect_img, cv2.COLOR_BGR2GRAY))
    black_run_min = max(black_run_min, 1)
    scan_start_y = clip(scan_top_cutoff, black_run_min + 1, rows - 1)
    scan_top_y = black_run_min
    x0 = clip(scan_x_min, 1, cols - 2)
    x1 = clip(scan_x_max, x0, cols - 2)
    y_step = max(scan_y_step, 1)
    first_point_scan_down = max(first_point_scan_down, 0)

    valid_count = 0
    first_x = -1
    last_x = -1
    first_y = -1
    last_y = -1
    min_y = rows - 1
    max_y = 0
    sum_x = 0
    sum_y = 0
    hit_x: list[int] = []
    hit_y: list[int] = []
    dynamic_scan_start_y = scan_start_y

    for x in range(x0, x1 + 1):
        column_scan_start_y = dynamic_scan_start_y
        if pixle[column_scan_start_y, x] == 0:
            if column_scan_start_y <= scan_top_y or pixle[column_scan_start_y - 1, x] == 0:
                continue
            column_scan_start_y -= 1

        y = column_scan_start_y
        while y >= scan_top_y:
            if pixle[y, x] != 1:
                y -= y_step
                continue

            black_run_ok = True
            for k in range(1, black_run_min + 1):
                if y - k < 0 or pixle[y - k, x] != 0:
                    black_run_ok = False
                    break
            if not black_run_ok:
                y -= y_step
                continue

            if is_red_near_binary_edge(detect_img, x, y, red_r_min, red_g_max, red_b_max):
                if first_x < 0:
                    first_x = x
                    first_y = y
                    dynamic_scan_start_y = clip(y + first_point_scan_down, scan_top_y, scan_start_y)
                last_x = x
                last_y = y
                min_y = min(min_y, y)
                max_y = max(max_y, y)
                sum_x += x
                sum_y += y
                hit_x.append(x)
                hit_y.append(y)
                valid_count += 1
            break

    if valid_count <= 0:
        return empty, empty

    middle_idx = clip(valid_count // 2, 0, valid_count - 1)
    middle_x = hit_x[middle_idx]
    middle_y = hit_y[middle_idx]
    upper_first_y = find_red_upper_edge_y_in_column(detect_img, first_x, first_y - 1, red_r_min, red_g_max, red_b_max)
    upper_middle_y = find_red_upper_edge_y_in_column(detect_img, middle_x, middle_y - 1, red_r_min, red_g_max, red_b_max)
    upper_last_y = find_red_upper_edge_y_in_column(detect_img, last_x, last_y - 1, red_r_min, red_g_max, red_b_max)
    if upper_first_y < 0 or upper_last_y < 0:
        return empty, empty

    first_y = upper_first_y
    last_y = upper_last_y
    min_y = min(first_y, last_y)
    max_y = max(first_y, last_y)
    if upper_middle_y >= 0:
        min_y = min(min_y, upper_middle_y)
        max_y = max(max_y, upper_middle_y)

    center_x = (first_x + last_x) // 2 if first_x >= 0 and last_x >= first_x else sum_x // valid_count
    center_y = sum_y // valid_count if valid_count > 0 else (min_y + max_y) // 2
    candidate = RedTriggerComponent(True, first_x, min_y, last_x, max_y, first_y, last_y, valid_count, center_x, center_y)
    slowdown = candidate if valid_count >= max(slowdown_min_points, 1) and max_y >= slowdown_y_min else empty
    trigger = candidate if valid_count >= max(trigger_min_points, 1) and max_y >= trigger_y_min else empty
    return slowdown, trigger


def build_red_search_window(
    cols: int,
    rows: int,
    scan_top_cutoff: int,
    center_min_ratio: float,
    center_max_ratio: float,
) -> RedSearchWindow:
    if cols <= 0 or rows <= 0:
        return RedSearchWindow(0, 0, 0, 0)

    x0 = clip(int(cols * center_min_ratio), 0, cols - 1)  # 中心带左边界：与板端“边线无效时退回中心带”逻辑一致
    x1 = clip(int(cols * center_max_ratio), 0, cols - 1)  # 中心带右边界：减少无意义的全幅扫描
    y0 = clip(scan_top_cutoff, 0, rows - 1)               # 顶部裁剪行：太靠上的红块在板端也不会参与触发
    y1 = rows - 1                                         # 底部保持全开：定位红块必须允许出现在底部区域
    if x0 >= x1:
        x0 = 0
        x1 = cols - 1
    return RedSearchWindow(x0, x1, y0, y1)


def build_pure_red_mask(
    src_bgr: np.ndarray,
    window: RedSearchWindow,
    red_r_min: int,
    red_g_max: int,
    red_b_max: int,
) -> np.ndarray:
    mask = np.zeros(src_bgr.shape[:2], dtype=np.uint8)
    if src_bgr.size == 0:
        return mask

    roi = src_bgr[window.y0 : window.y1 + 1, window.x0 : window.x1 + 1]
    local_mask = cv2.inRange(
        roi,
        (0, 0, red_r_min),       # BGR 下界：只保留蓝绿低、红通道高的近纯红像素
        (red_b_max, red_g_max, 255),
    )
    mask[window.y0 : window.y1 + 1, window.x0 : window.x1 + 1] = local_mask
    return mask


def find_bottom_red_trigger_component(
    mask: np.ndarray,
    window: RedSearchWindow,
    red_pixel_min: int,
    red_pixel_max: int,
    min_component_w: int,
    min_component_h: int,
    trigger_bottom_band: int,
) -> RedTriggerComponent:
    best = RedTriggerComponent(False, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    if mask.size == 0:
        return best

    roi_rect = (
        window.x0,
        window.y0,
        max(0, window.x1 - window.x0 + 1),
        max(0, window.y1 - window.y0 + 1),
    )
    if roi_rect[2] <= 0 or roi_rect[3] <= 0:
        return best

    roi_mask = mask[roi_rect[1] : roi_rect[1] + roi_rect[3], roi_rect[0] : roi_rect[0] + roi_rect[2]]
    comp_count, labels, stats, centroids = cv2.connectedComponentsWithStats(roi_mask, 8, cv2.CV_32S)
    if comp_count <= 1:
        return best

    bottom_gate_y = clip(mask.shape[0] - trigger_bottom_band, 0, mask.shape[0] - 1)  # 底部触发门槛：只允许最下方带宽内的红块触发
    best_bottom = -1
    best_area = -1

    for label in range(1, comp_count):
        area = int(stats[label, cv2.CC_STAT_AREA])
        left = int(stats[label, cv2.CC_STAT_LEFT]) + roi_rect[0]
        top = int(stats[label, cv2.CC_STAT_TOP]) + roi_rect[1]
        width = int(stats[label, cv2.CC_STAT_WIDTH])
        height = int(stats[label, cv2.CC_STAT_HEIGHT])
        right = left + width - 1
        bottom = top + height - 1

        if area < red_pixel_min:
            continue
        if area > red_pixel_max:
            continue  # 与板端主流程一致：面积过大的红块大概率是贴脸干扰或大面积误检，当前直接不参与触发
        if width < min_component_w or height < min_component_h:
            continue
        if bottom < bottom_gate_y:
            continue

        if bottom > best_bottom or (bottom == best_bottom and area > best_area):
            best = RedTriggerComponent(
                True,
                left,
                top,
                right,
                bottom,
                top,
                top,
                area,
                clip(int(centroids[label, 0] + roi_rect[0] + 0.5), 0, mask.shape[1] - 1),
                clip(int(centroids[label, 1] + roi_rect[1] + 0.5), 0, mask.shape[0] - 1),
            )
            best_bottom = bottom
            best_area = area

    return best


def extract_roi(
    img: np.ndarray,
    red_pixel_min: int,
    red_pixel_max: int,
    roi_width: int,
    roi_height: int,
    roi_bottom_margin: int,
    output_size: int,
    detect_width: int,
    detect_height: int,
    red_r_min: int,
    red_g_max: int,
    red_b_max: int,
    scan_top_cutoff: int,
    center_min_ratio: float,
    center_max_ratio: float,
    trigger_bottom_band: int,
    min_component_w: int,
    min_component_h: int,
    scan_x_min: int,
    scan_x_max: int,
    scan_y_step: int,
    black_run_min: int,
    first_point_scan_down: int,
    slowdown_min_points: int,
    trigger_min_points: int,
    slowdown_y_min: int,
    trigger_y_min: int,
) -> np.ndarray | None:
    del red_pixel_min, red_pixel_max, center_min_ratio, center_max_ratio, trigger_bottom_band, min_component_w, min_component_h
    if img is None or img.size == 0:
        return None

    detect_img = cv2.resize(img, (detect_width, detect_height), interpolation=cv2.INTER_LINEAR)  # 板端检测基准图：固定 160x120
    rows, cols = detect_img.shape[:2]
    if rows <= 0 or cols <= 0:
        return None

    _, trigger_comp = find_red_upper_edge_component(
        detect_img=detect_img,
        red_r_min=red_r_min,
        red_g_max=red_g_max,
        red_b_max=red_b_max,
        scan_top_cutoff=scan_top_cutoff,
        scan_x_min=scan_x_min,
        scan_x_max=scan_x_max,
        scan_y_step=scan_y_step,
        black_run_min=black_run_min,
        first_point_scan_down=first_point_scan_down,
        slowdown_min_points=slowdown_min_points,
        trigger_min_points=trigger_min_points,
        trigger_y_min=trigger_y_min,
        slowdown_y_min=slowdown_y_min,
    )
    if not trigger_comp.valid:
        return None

    edge_left = np.array([float(trigger_comp.minx), float(trigger_comp.first_y)], dtype=np.float32)
    edge_right = np.array([float(trigger_comp.maxx), float(trigger_comp.last_y)], dtype=np.float32)
    edge_vec = edge_right - edge_left
    edge_len = float(np.linalg.norm(edge_vec))
    if edge_len < 1.0 or roi_width <= 1 or roi_height <= 1:
        return None
    u = edge_vec / edge_len
    n = np.array([-u[1], u[0]], dtype=np.float32)
    if n[1] > 0.0:
        n = -n

    edge_mid = (edge_left + edge_right) * 0.5
    bottom_mid = edge_mid + n * float(roi_bottom_margin)
    half_w = (float(roi_width) - 1.0) * 0.5
    roi_span_h = float(roi_height) - 1.0
    frame2_pts = np.array(
        [
            bottom_mid - u * half_w + n * roi_span_h,
            bottom_mid + u * half_w + n * roi_span_h,
            bottom_mid + u * half_w,
            bottom_mid - u * half_w,
        ],
        dtype=np.float32,
    )
    if (
        np.any(frame2_pts[:, 0] < 0.0)
        or np.any(frame2_pts[:, 0] > float(cols - 1))
        or np.any(frame2_pts[:, 1] < 0.0)
        or np.any(frame2_pts[:, 1] > float(rows - 1))
    ):
        return None

    src_rows, src_cols = img.shape[:2]
    src_pts = frame2_pts[[0, 1, 3]].copy()
    src_pts[:, 0] *= float(src_cols) / float(cols)
    src_pts[:, 1] *= float(src_rows) / float(rows)
    dst_pts = np.array(
        [
            [0.0, 0.0],
            [float(roi_width) - 1.0, 0.0],
            [0.0, float(roi_height) - 1.0],
        ],
        dtype=np.float32,
    )
    transform = cv2.getAffineTransform(src_pts, dst_pts)
    roi = cv2.warpAffine(img, transform, (roi_width, roi_height), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    if roi.size == 0:
        return None
    roi = cv2.resize(roi, (output_size, output_size), interpolation=cv2.INTER_LINEAR)  # 分类输入默认固定为 64x64
    return roi


def process_class_dir(
    src_dir: Path,
    dst_dir: Path,
    red_pixel_min: int,
    red_pixel_max: int,
    roi_width: int,
    roi_height: int,
    roi_bottom_margin: int,
    output_size: int,
    detect_width: int,
    detect_height: int,
    red_r_min: int,
    red_g_max: int,
    red_b_max: int,
    scan_top_cutoff: int,
    center_min_ratio: float,
    center_max_ratio: float,
    trigger_bottom_band: int,
    min_component_w: int,
    min_component_h: int,
    scan_x_min: int,
    scan_x_max: int,
    scan_y_step: int,
    black_run_min: int,
    first_point_scan_down: int,
    slowdown_min_points: int,
    trigger_min_points: int,
    slowdown_y_min: int,
    trigger_y_min: int,
) -> tuple[int, int]:
    dst_dir.mkdir(parents=True, exist_ok=True)
    total = 0
    ok = 0

    for src_path in sorted(src_dir.iterdir()):
        if not is_image_file(src_path):
            continue
        total += 1
        image = read_bgr_image(src_path)
        if image is None:
            continue

        roi = extract_roi(
            img=image,
            red_pixel_min=red_pixel_min,
            red_pixel_max=red_pixel_max,
            roi_width=roi_width,
            roi_height=roi_height,
            roi_bottom_margin=roi_bottom_margin,
            output_size=output_size,
            detect_width=detect_width,
            detect_height=detect_height,
            red_r_min=red_r_min,
            red_g_max=red_g_max,
            red_b_max=red_b_max,
            scan_top_cutoff=scan_top_cutoff,
            center_min_ratio=center_min_ratio,
            center_max_ratio=center_max_ratio,
            trigger_bottom_band=trigger_bottom_band,
            min_component_w=min_component_w,
            min_component_h=min_component_h,
            scan_x_min=scan_x_min,
            scan_x_max=scan_x_max,
            scan_y_step=scan_y_step,
            black_run_min=black_run_min,
            first_point_scan_down=first_point_scan_down,
            slowdown_min_points=slowdown_min_points,
            trigger_min_points=trigger_min_points,
            slowdown_y_min=slowdown_y_min,
            trigger_y_min=trigger_y_min,
        )
        if roi is None:
            continue

        out_path = dst_dir / f"{src_path.stem}.jpg"  # 统一写成 jpg：减少格式差异带来的训练不一致
        if write_bgr_image(out_path, roi):
            ok += 1

    return total, ok


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--src-root", type=str, default="dataset_raw")
    parser.add_argument("--dst-root", type=str, default="dataset_roi")
    parser.add_argument("--splits", type=str, default="train,val,test", help="仅当输入本身有 split 时生效")
    parser.add_argument("--flat-as-split", type=str, default="", help="输入没有 split 时，可指定输出到 train/val/test 中的某一个")
    parser.add_argument("--red-pixel-min", type=int, default=35, help="旧连通域裁剪参数，当前上沿跳变裁剪不再使用，保留为兼容旧命令")
    parser.add_argument("--red-pixel-max", type=int, default=250, help="旧连通域裁剪参数，当前上沿跳变裁剪不再使用，保留为兼容旧命令")
    parser.add_argument("--roi-width", type=int, default=DEFAULT_RED_ROI_BOX_W)
    parser.add_argument("--roi-height", type=int, default=DEFAULT_RED_ROI_BOX_H)
    parser.add_argument("--roi-bottom-margin", type=int, default=DEFAULT_RED_ROI_BOTTOM_MARGIN)
    parser.add_argument("--output-size", type=int, default=64)
    parser.add_argument("--detect-width", type=int, default=160)
    parser.add_argument("--detect-height", type=int, default=120)
    parser.add_argument("--red-r-min", type=int, default=DEFAULT_RED_PURE_R_MIN)
    parser.add_argument("--red-g-max", type=int, default=DEFAULT_RED_PURE_G_MAX)
    parser.add_argument("--red-b-max", type=int, default=DEFAULT_RED_PURE_B_MAX)
    parser.add_argument("--scan-top-cutoff", type=int, default=DEFAULT_RED_EDGE_SCAN_START_Y, help="历史参数名保留；当前含义为板端 RED_EDGE_SCAN_START_Y 起扫行")
    parser.add_argument("--center-min-ratio", type=float, default=0.25, help="旧连通域裁剪参数，当前上沿跳变裁剪不再使用，保留为兼容旧命令")
    parser.add_argument("--center-max-ratio", type=float, default=0.75, help="旧连通域裁剪参数，当前上沿跳变裁剪不再使用，保留为兼容旧命令")
    parser.add_argument("--trigger-bottom-band", type=int, default=100, help="旧连通域裁剪参数，当前上沿跳变裁剪不再使用，保留为兼容旧命令")
    parser.add_argument("--min-component-w", type=int, default=4, help="旧连通域裁剪参数，当前上沿跳变裁剪不再使用，保留为兼容旧命令")
    parser.add_argument("--min-component-h", type=int, default=4, help="旧连通域裁剪参数，当前上沿跳变裁剪不再使用，保留为兼容旧命令")
    parser.add_argument("--scan-x-min", type=int, default=DEFAULT_RED_EDGE_SCAN_X_MIN)
    parser.add_argument("--scan-x-max", type=int, default=DEFAULT_RED_EDGE_SCAN_X_MAX)
    parser.add_argument("--scan-y-step", type=int, default=DEFAULT_RED_EDGE_SCAN_Y_STEP)
    parser.add_argument("--black-run-min", type=int, default=DEFAULT_RED_EDGE_BLACK_RUN_MIN)
    parser.add_argument("--first-point-scan-down", type=int, default=DEFAULT_RED_EDGE_FIRST_POINT_SCAN_DOWN)
    parser.add_argument("--slowdown-min-points", type=int, default=DEFAULT_RED_EDGE_SLOWDOWN_MIN_POINTS)
    parser.add_argument("--trigger-min-points", type=int, default=DEFAULT_RED_EDGE_TRIGGER_MIN_POINTS)
    parser.add_argument("--slowdown-y-min", type=int, default=DEFAULT_RED_EDGE_SLOWDOWN_Y_MIN)
    parser.add_argument("--trigger-y-min", type=int, default=DEFAULT_RED_EDGE_TRIGGER_Y_MIN)
    return parser.parse_args()


def main():
    args = parse_args()
    src_root = Path(args.src_root)
    dst_root = Path(args.dst_root)
    if not src_root.exists():
        raise FileNotFoundError(f"输入目录不存在: {src_root}")

    split_dirs = detect_splits(src_root)
    if split_dirs:
        targets = [split_name.strip() for split_name in args.splits.split(",") if split_name.strip()]
        for split_name in targets:
            class_dirs = iter_class_dirs(src_root, split_name)
            if not class_dirs:
                print(f"[WARN] split not found or empty: {split_name}")
                continue
            for cls_dir in class_dirs:
                total, ok = process_class_dir(
                    src_dir=cls_dir,
                    dst_dir=dst_root / split_name / cls_dir.name,
                    red_pixel_min=args.red_pixel_min,
                    red_pixel_max=args.red_pixel_max,
                    roi_width=args.roi_width,
                    roi_height=args.roi_height,
                    roi_bottom_margin=args.roi_bottom_margin,
                    output_size=args.output_size,
                    detect_width=args.detect_width,
                    detect_height=args.detect_height,
                    red_r_min=args.red_r_min,
                    red_g_max=args.red_g_max,
                    red_b_max=args.red_b_max,
                    scan_top_cutoff=args.scan_top_cutoff,
                    center_min_ratio=args.center_min_ratio,
                    center_max_ratio=args.center_max_ratio,
                    trigger_bottom_band=args.trigger_bottom_band,
                    min_component_w=args.min_component_w,
                    min_component_h=args.min_component_h,
                    scan_x_min=args.scan_x_min,
                    scan_x_max=args.scan_x_max,
                    scan_y_step=args.scan_y_step,
                    black_run_min=args.black_run_min,
                    first_point_scan_down=args.first_point_scan_down,
                    slowdown_min_points=args.slowdown_min_points,
                    trigger_min_points=args.trigger_min_points,
                    slowdown_y_min=args.slowdown_y_min,
                    trigger_y_min=args.trigger_y_min,
                )
                print(f"[{split_name}/{cls_dir.name}] total={total}, roi_ok={ok}")
        return

    flat_split_name = args.flat_as_split.strip()
    flat_dst_root = dst_root / flat_split_name if flat_split_name else dst_root
    class_dirs = iter_class_dirs(src_root, None)
    if not class_dirs:
        print(f"[WARN] 未找到类别目录: {src_root}")
        return

    for cls_dir in class_dirs:
        total, ok = process_class_dir(
            src_dir=cls_dir,
            dst_dir=flat_dst_root / cls_dir.name,
            red_pixel_min=args.red_pixel_min,
            red_pixel_max=args.red_pixel_max,
            roi_width=args.roi_width,
            roi_height=args.roi_height,
            roi_bottom_margin=args.roi_bottom_margin,
            output_size=args.output_size,
            detect_width=args.detect_width,
            detect_height=args.detect_height,
            red_r_min=args.red_r_min,
            red_g_max=args.red_g_max,
            red_b_max=args.red_b_max,
            scan_top_cutoff=args.scan_top_cutoff,
            center_min_ratio=args.center_min_ratio,
            center_max_ratio=args.center_max_ratio,
            trigger_bottom_band=args.trigger_bottom_band,
            min_component_w=args.min_component_w,
            min_component_h=args.min_component_h,
            scan_x_min=args.scan_x_min,
            scan_x_max=args.scan_x_max,
            scan_y_step=args.scan_y_step,
            black_run_min=args.black_run_min,
            first_point_scan_down=args.first_point_scan_down,
            slowdown_min_points=args.slowdown_min_points,
            trigger_min_points=args.trigger_min_points,
            slowdown_y_min=args.slowdown_y_min,
            trigger_y_min=args.trigger_y_min,
        )
        dst_key = f"{flat_split_name}/{cls_dir.name}" if flat_split_name else cls_dir.name
        print(f"[{dst_key}] total={total}, roi_ok={ok}")


if __name__ == "__main__":
    main()
