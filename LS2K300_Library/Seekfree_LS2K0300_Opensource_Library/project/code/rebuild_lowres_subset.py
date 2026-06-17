#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
从现有小类数据集里抽取固定数量样本，并重建一份更接近板端低清输入的小样本数据集。

设计目标：
1. 保留 train/val/test 结构，方便直接接到当前 NCNN 训练脚本
2. 每个小类只保留固定数量样本，减少数据规模，便于快速试验
3. 输出图像主动做“降采样再放大 + 轻微模糊 + 亮度/对比度扰动 + 轻微噪声”
   让训练图更接近当前小车板端实际拿到的模糊 ROI
"""

from __future__ import annotations

import argparse
import random
import shutil
from pathlib import Path

import cv2
import numpy as np


IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
DEFAULT_SPLIT_COUNTS = {"train": 14, "val": 3, "test": 3}  # 每个小类默认总共保留 20 张：14/3/3 分到 train/val/test


def is_image_file(path: Path) -> bool:
    return path.is_file() and path.suffix.lower() in IMAGE_EXTS


def read_bgr_image(path: Path) -> np.ndarray | None:
    data = np.fromfile(str(path), dtype=np.uint8)  # 用 fromfile + imdecode 兼容中文路径
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def write_bgr_image(path: Path, image: np.ndarray) -> bool:
    path.parent.mkdir(parents=True, exist_ok=True)
    ext = path.suffix if path.suffix else ".jpg"
    ok, encoded = cv2.imencode(ext, image)
    if not ok:
        return False
    encoded.tofile(str(path))
    return True


def apply_lowres_style(image: np.ndarray, rng: random.Random, output_size: int) -> np.ndarray:
    down_size = rng.choice((40, 44, 48, 52, 56))  # 先压到更小尺寸：模拟板端 ROI 可用像素有限的情况
    down = cv2.resize(image, (down_size, down_size), interpolation=cv2.INTER_AREA)
    up = cv2.resize(down, (output_size, output_size), interpolation=cv2.INTER_LINEAR)  # 再拉回训练尺寸：保留块状/糊感，而不是高清细节

    alpha = rng.uniform(0.92, 1.08)  # 对比度扰动：模拟不同光照下目标边缘发灰或发硬
    beta = rng.uniform(-10.0, 10.0)  # 亮度扰动：模拟曝光波动
    adjusted = np.clip(up.astype(np.float32) * alpha + beta, 0.0, 255.0).astype(np.uint8)

    blurred = cv2.GaussianBlur(adjusted, (3, 3), sigmaX=0.6, sigmaY=0.6)  # 轻微模糊：贴近你板端“看得清轮廓但细节少”的状态
    noise = np.random.normal(0.0, 4.0, blurred.shape).astype(np.float32)   # 小噪声：模拟传感器噪点和图像链路微弱抖动
    noisy = np.clip(blurred.astype(np.float32) + noise, 0.0, 255.0).astype(np.uint8)
    return noisy


def collect_class_names(src_root: Path) -> list[str]:
    class_names = set()
    for split_name in ("train", "val", "test"):
        split_dir = src_root / split_name
        if not split_dir.is_dir():
            raise FileNotFoundError(f"缺少 split 目录: {split_dir}")
        for cls_dir in split_dir.iterdir():
            if cls_dir.is_dir():
                class_names.add(cls_dir.name)
    return sorted(class_names)


def pick_images_for_class(src_root: Path, class_name: str, counts: dict[str, int], rng: random.Random) -> dict[str, list[Path]]:
    picked: dict[str, list[Path]] = {}
    for split_name in ("train", "val", "test"):
        class_dir = src_root / split_name / class_name
        images = sorted([p for p in class_dir.iterdir() if is_image_file(p)])
        need = counts[split_name]
        if len(images) < need:
            raise RuntimeError(f"{class_dir} 样本不足，需要 {need} 张，实际只有 {len(images)} 张")
        picked[split_name] = rng.sample(images, need)  # 每个 split 独立抽样：保证 train/val/test 都还保留可验证意义
    return picked


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--src-root", type=str, required=True, help="输入小类数据集根目录，例如 txj")
    parser.add_argument("--dst-root", type=str, required=True, help="输出重建后的小类数据集根目录，例如 dataset_roi")
    parser.add_argument("--seed", type=int, default=20260406, help="随机种子，保证抽样和降质可复现")
    parser.add_argument("--img-size", type=int, default=64, help="输出图片尺寸，默认 64")
    parser.add_argument("--train-count", type=int, default=14, help="每个小类保留多少张训练图")
    parser.add_argument("--val-count", type=int, default=3, help="每个小类保留多少张验证图")
    parser.add_argument("--test-count", type=int, default=3, help="每个小类保留多少张测试图")
    parser.add_argument("--clean", action="store_true", help="若输出目录已存在，先删除再重建")
    return parser.parse_args()


def main():
    args = parse_args()
    src_root = Path(args.src_root)
    dst_root = Path(args.dst_root)
    if not src_root.exists():
        raise FileNotFoundError(f"输入目录不存在: {src_root}")

    if args.clean and dst_root.exists():
        shutil.rmtree(dst_root)
    dst_root.mkdir(parents=True, exist_ok=True)

    rng = random.Random(args.seed)  # Python 随机源：控制抽样、低清尺寸、亮度/对比度扰动
    np.random.seed(args.seed)       # NumPy 随机源：控制噪声生成，保证结果可复现

    split_counts = {
        "train": args.train_count,
        "val": args.val_count,
        "test": args.test_count,
    }

    class_names = collect_class_names(src_root)
    for class_name in class_names:
        picked = pick_images_for_class(src_root, class_name, split_counts, rng)
        for split_name, images in picked.items():
            out_dir = dst_root / split_name / class_name
            out_dir.mkdir(parents=True, exist_ok=True)
            for idx, src_img in enumerate(images):
                image = read_bgr_image(src_img)
                if image is None:
                    raise RuntimeError(f"读取失败: {src_img}")
                lowres_image = apply_lowres_style(image, rng, args.img_size)
                out_name = f"{class_name}__{split_name}__{idx:02d}.jpg"  # 重命名后避免旧文件名残留，方便确认这批数据是新抽的小样本集
                out_path = out_dir / out_name
                if not write_bgr_image(out_path, lowres_image):
                    raise RuntimeError(f"写入失败: {out_path}")

        total_count = sum(split_counts.values())  # 当前小类总保留样本数：默认 20，便于终端快速核对是否抽样正确
        print(
            f"[{class_name}] total={total_count} "
            f"train={split_counts['train']} val={split_counts['val']} test={split_counts['test']}"
        )


if __name__ == "__main__":
    main()
