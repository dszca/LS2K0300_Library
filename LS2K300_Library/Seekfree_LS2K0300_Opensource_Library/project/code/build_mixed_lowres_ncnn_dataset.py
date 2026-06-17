#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把现有 NCNN 三大类数据集重建成“原图 + 低清板端风格训练副本”的混合训练集。

设计目标：
1. 不改动 val/test，只增强 train，避免验证集和测试集被污染
2. 保留 train/val/test/<big_class> 结构，继续兼容当前 train_model.py
3. 训练集里同时保留原图和低清副本，让模型既学到类别语义，也学到板端模糊 ROI 分布
"""

from __future__ import annotations

import argparse
import random
import shutil
from pathlib import Path

import cv2
import numpy as np


IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def is_image_file(path: Path) -> bool:
    return path.is_file() and path.suffix.lower() in IMAGE_EXTS


def read_bgr_image(path: Path) -> np.ndarray | None:
    file_bytes = np.fromfile(str(path), dtype=np.uint8)  # 原始文件字节：用 imdecode 兼容中文路径
    if file_bytes.size == 0:
        return None
    return cv2.imdecode(file_bytes, cv2.IMREAD_COLOR)


def write_bgr_image(path: Path, image: np.ndarray) -> bool:
    path.parent.mkdir(parents=True, exist_ok=True)
    suffix = path.suffix if path.suffix else ".jpg"  # 输出扩展名：默认 jpg，和当前分类数据集格式保持一致
    ok, encoded = cv2.imencode(suffix, image)
    if not ok:
        return False
    encoded.tofile(str(path))
    return True


def unique_path(dst_dir: Path, base_name: str) -> Path:
    dst_path = dst_dir / base_name
    if not dst_path.exists():
        return dst_path
    stem = dst_path.stem
    suffix = dst_path.suffix
    index = 1  # 重名追加序号：避免不同来源图片覆盖
    while True:
        retry_path = dst_dir / f"{stem}__{index}{suffix}"
        if not retry_path.exists():
            return retry_path
        index += 1


def apply_board_lowres_style(image: np.ndarray, rng: random.Random, output_size: int) -> np.ndarray:
    down_size = rng.choice((24, 28, 32, 36, 40))  # 板端等效分辨率：先强降采样，模拟 ROI 像素少、细节丢失
    down = cv2.resize(image, (down_size, down_size), interpolation=cv2.INTER_AREA)
    up = cv2.resize(down, (output_size, output_size), interpolation=cv2.INTER_LINEAR)  # 拉回训练尺寸：保留糊感和块状细节

    contrast_gain = rng.uniform(0.90, 1.08)  # 对比度扰动：模拟纸张材质、环境光变化
    brightness_bias = rng.uniform(-14.0, 14.0)  # 亮度扰动：模拟曝光波动
    adjusted = np.clip(up.astype(np.float32) * contrast_gain + brightness_bias, 0.0, 255.0).astype(np.uint8)

    blurred = cv2.GaussianBlur(adjusted, (3, 3), sigmaX=0.8, sigmaY=0.8)  # 轻模糊：模拟对焦误差与镜头拖影
    noise = np.random.normal(0.0, 5.0, blurred.shape).astype(np.float32)   # 传感器噪声：模拟摄像头噪点与压缩扰动
    noisy = np.clip(blurred.astype(np.float32) + noise, 0.0, 255.0).astype(np.uint8)
    return noisy


def copy_split_without_change(src_split_dir: Path, dst_split_dir: Path) -> int:
    copied_count = 0  # 当前 split 原样复制的图片数量：用于终端核对
    for class_dir in sorted([p for p in src_split_dir.iterdir() if p.is_dir()]):
        out_dir = dst_split_dir / class_dir.name
        out_dir.mkdir(parents=True, exist_ok=True)
        for image_path in sorted(class_dir.iterdir()):
            if not is_image_file(image_path):
                continue
            shutil.copy2(image_path, out_dir / image_path.name)
            copied_count += 1
    return copied_count


def build_train_mixed_split(
    src_train_dir: Path,
    dst_train_dir: Path,
    rng: random.Random,
    output_size: int,
    lowres_copies: int,
) -> tuple[int, int]:
    original_count = 0  # 原始训练图数量：直接保留，用于维持类别主特征
    generated_count = 0  # 额外生成的低清副本数量：用于贴近板端输入分布

    for class_dir in sorted([p for p in src_train_dir.iterdir() if p.is_dir()]):
        out_dir = dst_train_dir / class_dir.name
        out_dir.mkdir(parents=True, exist_ok=True)
        for image_path in sorted(class_dir.iterdir()):
            if not is_image_file(image_path):
                continue

            shutil.copy2(image_path, out_dir / image_path.name)
            original_count += 1

            image = read_bgr_image(image_path)
            if image is None:
                raise RuntimeError(f"读取失败: {image_path}")

            for copy_index in range(lowres_copies):
                lowres_image = apply_board_lowres_style(image, rng, output_size)
                lowres_name = f"{image_path.stem}__boardlow_{copy_index:02d}.jpg"  # 低清副本文件名：便于回查来源图
                lowres_path = unique_path(out_dir, lowres_name)
                if not write_bgr_image(lowres_path, lowres_image):
                    raise RuntimeError(f"写入失败: {lowres_path}")
                generated_count += 1

    return original_count, generated_count


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--src-root", type=str, required=True, help="输入三大类数据集根目录，例如 dataset_roi_ncnn")
    parser.add_argument("--dst-root", type=str, required=True, help="输出混合数据集根目录，例如 dataset_roi_ncnn_mixed")
    parser.add_argument("--clean", action="store_true", help="若输出目录已存在，先删除再重建")
    parser.add_argument("--seed", type=int, default=20260407, help="随机种子，保证低清副本可复现")
    parser.add_argument("--output-size", type=int, default=64, help="低清副本输出尺寸，默认 64")
    parser.add_argument("--train-lowres-copies", type=int, default=1, help="每张训练图额外生成多少张低清板端风格副本")
    return parser.parse_args()


def main():
    args = parse_args()
    src_root = Path(args.src_root)
    dst_root = Path(args.dst_root)
    if not src_root.exists():
        raise FileNotFoundError(f"输入目录不存在: {src_root}")

    for split_name in ("train", "val", "test"):
        if not (src_root / split_name).is_dir():
            raise FileNotFoundError(f"缺少 split 目录: {src_root / split_name}")

    if args.clean and dst_root.exists():
        shutil.rmtree(dst_root)
    dst_root.mkdir(parents=True, exist_ok=True)

    rng = random.Random(args.seed)  # Python 随机源：控制降采样尺寸、亮度、对比度等扰动
    np.random.seed(args.seed)       # NumPy 随机源：控制噪声生成，保证结果可复现

    train_original_count, train_generated_count = build_train_mixed_split(
        src_train_dir=src_root / "train",
        dst_train_dir=dst_root / "train",
        rng=rng,
        output_size=args.output_size,
        lowres_copies=args.train_lowres_copies,
    )
    val_count = copy_split_without_change(src_root / "val", dst_root / "val")
    test_count = copy_split_without_change(src_root / "test", dst_root / "test")

    print(
        f"[train] original={train_original_count} lowres_extra={train_generated_count} "
        f"total={train_original_count + train_generated_count}"
    )
    print(f"[val] total={val_count}")
    print(f"[test] total={test_count}")


if __name__ == "__main__":
    main()
