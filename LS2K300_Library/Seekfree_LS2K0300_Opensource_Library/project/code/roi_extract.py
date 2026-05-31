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
2. 离线脚本默认按“边线暂时无效”时的中心带兜底策略搜索红块
3. 直接按 BGR 纯红阈值生成掩码
4. 用连通域挑“最靠下且连续”的红块，过滤目标图案里的零散红色
5. ROI 固定宽高，底边允许把红块本身一起框进去
6. ROI 坐标再映射回原图裁剪，最后统一缩放到 48x48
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
    valid: bool   # 是否找到满足条件的底部连续红块
    minx: int     # 连通域左边界（像素，基于 160x120 检测图）
    miny: int     # 连通域上边界（像素，基于 160x120 检测图）
    maxx: int     # 连通域右边界（像素，基于 160x120 检测图）
    maxy: int     # 连通域下边界（像素，基于 160x120 检测图）
    area: int     # 连通域面积（像素数）
    center_x: int # 连通域质心 x（像素，基于 160x120 检测图）
    center_y: int # 连通域质心 y（像素，基于 160x120 检测图）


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
    best = RedTriggerComponent(False, 0, 0, 0, 0, 0, 0, 0)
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
) -> np.ndarray | None:
    if img is None or img.size == 0:
        return None

    detect_img = cv2.resize(img, (detect_width, detect_height), interpolation=cv2.INTER_LINEAR)  # 板端检测基准图：固定 160x120
    rows, cols = detect_img.shape[:2]
    if rows <= 0 or cols <= 0:
        return None

    search_window = build_red_search_window(
        cols=cols,
        rows=rows,
        scan_top_cutoff=scan_top_cutoff,
        center_min_ratio=center_min_ratio,
        center_max_ratio=center_max_ratio,
    )
    mask = build_pure_red_mask(
        src_bgr=detect_img,
        window=search_window,
        red_r_min=red_r_min,
        red_g_max=red_g_max,
        red_b_max=red_b_max,
    )
    trigger_comp = find_bottom_red_trigger_component(
        mask=mask,
        window=search_window,
        red_pixel_min=red_pixel_min,
        red_pixel_max=red_pixel_max,
        min_component_w=min_component_w,
        min_component_h=min_component_h,
        trigger_bottom_band=trigger_bottom_band,
    )
    if not trigger_comp.valid:
        return None

    center_x = clip(trigger_comp.center_x, 0, cols - 1)     # 红块质心 x：与板端一致，横向框围绕质心展开更稳
    y1 = clip(trigger_comp.maxy + roi_bottom_margin, 0, rows - 1)  # ROI 底边：把红块本身一起框进去
    y0 = y1 - roi_height + 1
    x0 = center_x - roi_width // 2
    x1 = x0 + roi_width - 1

    if x0 < 0:
        x1 -= x0
        x0 = 0
    if x1 >= cols:
        shift = x1 - (cols - 1)
        x0 -= shift
        x1 = cols - 1
    if y0 < 0:
        y0 = 0
        y1 = roi_height - 1

    x0 = clip(x0, 0, cols - 1)
    x1 = clip(x1, 0, cols - 1)
    y0 = clip(y0, 0, rows - 1)
    y1 = clip(y1, 0, rows - 1)

    if (x1 - x0 + 1) != roi_width or (y1 - y0 + 1) != roi_height:
        return None  # 与板端一致：固定框若无法完整落在图内，则本帧放弃

    src_rows, src_cols = img.shape[:2]
    rx0 = (x0 * src_cols) // cols
    ry0 = (y0 * src_rows) // rows
    rx1 = ((x1 + 1) * src_cols + cols - 1) // cols - 1
    ry1 = ((y1 + 1) * src_rows + rows - 1) // rows - 1
    rx0 = clip(rx0, 0, src_cols - 1)
    ry0 = clip(ry0, 0, src_rows - 1)
    rx1 = clip(rx1, 0, src_cols - 1)
    ry1 = clip(ry1, 0, src_rows - 1)
    if rx1 < rx0 or ry1 < ry0:
        return None

    roi = img[ry0 : ry1 + 1, rx0 : rx1 + 1]
    if roi.size == 0:
        return None
    roi = cv2.resize(roi, (output_size, output_size), interpolation=cv2.INTER_LINEAR)  # 分类输入固定为 48x48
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
    parser.add_argument("--red-pixel-min", type=int, default=35)
    parser.add_argument("--red-pixel-max", type=int, default=250)
    parser.add_argument("--roi-width", type=int, default=40)
    parser.add_argument("--roi-height", type=int, default=35)
    parser.add_argument("--roi-bottom-margin", type=int, default=2)
    parser.add_argument("--output-size", type=int, default=48)
    parser.add_argument("--detect-width", type=int, default=160)
    parser.add_argument("--detect-height", type=int, default=120)
    parser.add_argument("--red-r-min", type=int, default=120)
    parser.add_argument("--red-g-max", type=int, default=60)
    parser.add_argument("--red-b-max", type=int, default=60)
    parser.add_argument("--scan-top-cutoff", type=int, default=24)
    parser.add_argument("--center-min-ratio", type=float, default=0.25)
    parser.add_argument("--center-max-ratio", type=float, default=0.75)
    parser.add_argument("--trigger-bottom-band", type=int, default=100)
    parser.add_argument("--min-component-w", type=int, default=4)
    parser.add_argument("--min-component-h", type=int, default=4)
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
        )
        dst_key = f"{flat_split_name}/{cls_dir.name}" if flat_split_name else cls_dir.name
        print(f"[{dst_key}] total={total}, roi_ok={ok}")


if __name__ == "__main__":
    main()
