#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线数据增强脚本（用于 NCNN 分类训练前扩充数据集）

设计目标：
1. 与当前整车分类链路配合，只增强训练数据，不污染验证/测试集
2. 输出到新目录，避免破坏原始 ROI 数据集
3. 增强项以“提升板端稳定性”为主：固定 90 度旋转、水平翻转、小角度旋转、亮度/对比度、gamma、轻微模糊、轻微噪声

支持两种输入结构：
1. root/train|val|test/<class_name>/*.jpg
2. root/<class_name>/*.jpg

推荐用法：
python3 code/augment_dataset.py --src-root dataset_roi --dst-root dataset_roi_aug --clean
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


def detect_splits(src_root: Path) -> list[str]:
    split_names = ["train", "val", "test"]
    if all((src_root / split_name).is_dir() for split_name in split_names):
        return split_names
    return []


def iter_class_dirs(src_root: Path, split: str | None) -> list[Path]:
    base_dir = src_root / split if split else src_root  # 当前遍历的类别父目录：有 split 时进入对应 train/val/test，否则直接用根目录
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


def build_gamma_lut(gamma: float) -> np.ndarray:
    safe_gamma = max(0.1, gamma)  # gamma 下限保护：避免除零和极端过曝/过暗
    inv_gamma = 1.0 / safe_gamma
    table = np.empty((256,), dtype=np.uint8)
    for i in range(256):
        table[i] = np.clip(((i / 255.0) ** inv_gamma) * 255.0, 0.0, 255.0)
    return table


def apply_random_affine(img: np.ndarray, rng: random.Random, angle_limit: float, scale_jitter: float) -> np.ndarray:
    height, width = img.shape[:2]
    center = (width * 0.5, height * 0.5)  # 仿射中心：固定取图像中心，避免增强后主体整体漂走
    angle = rng.uniform(-angle_limit, angle_limit)  # 旋转角度：模拟板端摄像头轻微倾斜或摆放误差
    scale = rng.uniform(1.0 - scale_jitter, 1.0 + scale_jitter)  # 缩放扰动：模拟目标远近变化
    matrix = cv2.getRotationMatrix2D(center, angle, scale)
    return cv2.warpAffine(
        img,
        matrix,
        (width, height),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REFLECT_101,  # 边缘反射：避免旋转后四角出现大块纯黑区域
    )


def apply_random_brightness_contrast(
    img: np.ndarray,
    rng: random.Random,
    brightness_delta: int,
    contrast_min: float,
    contrast_max: float,
) -> np.ndarray:
    alpha = rng.uniform(contrast_min, contrast_max)  # 对比度系数：>1 增对比，<1 降对比
    beta = rng.uniform(-brightness_delta, brightness_delta)  # 亮度偏移：模拟环境明暗变化
    out = img.astype(np.float32) * alpha + beta
    return np.clip(out, 0.0, 255.0).astype(np.uint8)


def apply_random_gamma(img: np.ndarray, rng: random.Random, gamma_min: float, gamma_max: float) -> np.ndarray:
    gamma = rng.uniform(gamma_min, gamma_max)  # gamma 扰动：比单纯亮度更能模拟曝光和阴影层次变化
    lut = build_gamma_lut(gamma)
    return cv2.LUT(img, lut)


def maybe_apply_blur(img: np.ndarray, rng: random.Random, blur_prob: float) -> np.ndarray:
    if rng.random() >= blur_prob:
        return img
    return cv2.GaussianBlur(img, (3, 3), sigmaX=0.0, sigmaY=0.0)  # 轻微模糊：模拟对焦略差、运动轻微拖影


def maybe_apply_noise(img: np.ndarray, rng: random.Random, noise_prob: float, noise_sigma: float) -> np.ndarray:
    if rng.random() >= noise_prob:
        return img
    noise = np.random.normal(0.0, noise_sigma, img.shape).astype(np.float32)  # 高斯噪声：模拟传感器噪点和压缩噪声
    out = img.astype(np.float32) + noise
    return np.clip(out, 0.0, 255.0).astype(np.uint8)


def maybe_apply_flip(img: np.ndarray, rng: random.Random, flip_prob: float) -> np.ndarray:
    if flip_prob <= 0.0 or rng.random() >= flip_prob:
        return img
    return cv2.flip(img, 1)  # 水平翻转默认关闭更稳妥：部分数据若包含数字/字母，翻转后可能改变语义


def rotate_image_90(img: np.ndarray, rotate_k: int) -> np.ndarray:
    return np.ascontiguousarray(np.rot90(img, rotate_k))  # 固定 90 度整倍数旋转：覆盖目标在镜头前不同朝向的情况


def augment_one_image(
    img: np.ndarray,
    rng: random.Random,
    angle_limit: float,
    scale_jitter: float,
    brightness_delta: int,
    contrast_min: float,
    contrast_max: float,
    gamma_min: float,
    gamma_max: float,
    blur_prob: float,
    noise_prob: float,
    noise_sigma: float,
    flip_prob: float,
) -> np.ndarray:
    out = apply_random_affine(img, rng, angle_limit, scale_jitter)
    out = apply_random_brightness_contrast(out, rng, brightness_delta, contrast_min, contrast_max)
    out = apply_random_gamma(out, rng, gamma_min, gamma_max)
    out = maybe_apply_blur(out, rng, blur_prob)
    out = maybe_apply_noise(out, rng, noise_prob, noise_sigma)
    out = maybe_apply_flip(out, rng, flip_prob)
    return out


def unique_path(dst_dir: Path, base_name: str) -> Path:
    candidate = dst_dir / base_name
    if not candidate.exists():
        return candidate
    stem = candidate.stem
    suffix = candidate.suffix
    idx = 1
    while True:
        retry = dst_dir / f"{stem}__{idx}{suffix}"
        if not retry.exists():
            return retry
        idx += 1


def process_class_dir(
    src_dir: Path,
    dst_dir: Path,
    copies: int,
    should_augment: bool,
    rng: random.Random,
    angle_limit: float,
    scale_jitter: float,
    brightness_delta: int,
    contrast_min: float,
    contrast_max: float,
    gamma_min: float,
    gamma_max: float,
    blur_prob: float,
    noise_prob: float,
    noise_sigma: float,
    flip_prob: float,
    add_rot90: bool,
    add_fixed_flip: bool,
) -> tuple[int, int]:
    dst_dir.mkdir(parents=True, exist_ok=True)
    total = 0
    written = 0

    for src_img in sorted(src_dir.iterdir()):
        if not is_image_file(src_img):
            continue
        total += 1
        img = cv2.imread(str(src_img))
        if img is None:
            continue

        # 原图始终保留：保证增强目录既包含原样本，也包含扩增样本
        dst_original = unique_path(dst_dir, src_img.name)
        cv2.imwrite(str(dst_original), img)
        written += 1

        if not should_augment:
            continue

        if add_rot90:
            for rotate_k, rotate_tag in ((1, "rot090"), (2, "rot180"), (3, "rot270")):
                rotated_img = rotate_image_90(img, rotate_k)
                rotate_name = f"{src_img.stem}__{rotate_tag}{src_img.suffix.lower()}"  # 固定正交旋转副本：让模型直接见过四个主朝向
                dst_rot = unique_path(dst_dir, rotate_name)
                cv2.imwrite(str(dst_rot), rotated_img)
                written += 1

        if add_fixed_flip:
            flipped_img = cv2.flip(img, 1)
            flip_name = f"{src_img.stem}__hflip{src_img.suffix.lower()}"  # 固定水平翻转副本：适合你当前“不检测字母”的任务设定
            dst_flip = unique_path(dst_dir, flip_name)
            cv2.imwrite(str(dst_flip), flipped_img)
            written += 1

        for aug_idx in range(copies):
            aug_img = augment_one_image(
                img,
                rng,
                angle_limit,
                scale_jitter,
                brightness_delta,
                contrast_min,
                contrast_max,
                gamma_min,
                gamma_max,
                blur_prob,
                noise_prob,
                noise_sigma,
                flip_prob,
            )
            aug_name = f"{src_img.stem}__aug{aug_idx:02d}{src_img.suffix.lower()}"  # 增强样本命名固定追加序号，便于后续排查来源
            dst_aug = unique_path(dst_dir, aug_name)
            cv2.imwrite(str(dst_aug), aug_img)
            written += 1

    return total, written


def copy_non_train_split(src_dir: Path, dst_dir: Path) -> tuple[int, int]:
    dst_dir.mkdir(parents=True, exist_ok=True)
    total = 0
    written = 0
    for src_img in sorted(src_dir.iterdir()):
        if not is_image_file(src_img):
            continue
        total += 1
        dst_img = unique_path(dst_dir, src_img.name)
        shutil.copy2(src_img, dst_img)
        written += 1
    return total, written


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--src-root", type=str, required=True, help="输入数据集根目录，例如 dataset_roi")
    parser.add_argument("--dst-root", type=str, required=True, help="输出增强后的数据集根目录，例如 dataset_roi_aug")
    parser.add_argument("--clean", action="store_true", help="若输出目录已存在，先删除再重建")
    parser.add_argument("--copies", type=int, default=1, help="每张训练图额外生成多少张增强图，默认轻量扩增避免数据量膨胀")
    parser.add_argument("--seed", type=int, default=2026, help="随机种子，保证增强结果可复现")
    parser.add_argument("--angle-limit", type=float, default=12.0, help="随机旋转角度绝对值上限（度）")
    parser.add_argument("--scale-jitter", type=float, default=0.08, help="随机缩放扰动幅度，例如 0.08 表示 0.92~1.08")
    parser.add_argument("--brightness-delta", type=int, default=24, help="亮度偏移绝对值上限")
    parser.add_argument("--contrast-min", type=float, default=0.85, help="对比度系数下限")
    parser.add_argument("--contrast-max", type=float, default=1.20, help="对比度系数上限")
    parser.add_argument("--gamma-min", type=float, default=0.85, help="gamma 下限")
    parser.add_argument("--gamma-max", type=float, default=1.18, help="gamma 上限")
    parser.add_argument("--blur-prob", type=float, default=0.25, help="轻微模糊概率")
    parser.add_argument("--noise-prob", type=float, default=0.25, help="高斯噪声概率")
    parser.add_argument("--noise-sigma", type=float, default=6.0, help="高斯噪声标准差")
    parser.add_argument("--flip-prob", type=float, default=0.5, help="随机水平翻转概率；你当前不检测字母，默认打开更利于提升姿态鲁棒性")
    parser.add_argument("--add-rot90", type=int, default=1, help="是否为每张训练图额外生成 90/180/270 三个固定旋转副本，1=开启 0=关闭")
    parser.add_argument("--add-fixed-flip", type=int, default=0, help="是否为每张训练图额外生成 1 张固定水平翻转副本，1=开启 0=关闭")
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

    rng = random.Random(args.seed)  # Python 随机源：控制旋转、亮度、gamma 等增强参数的抽样
    np.random.seed(args.seed)       # NumPy 随机源：控制高斯噪声生成，确保脚本重复执行结果可复现

    splits = detect_splits(src_root)
    targets = splits if splits else [None]

    for split in targets:
        split_key = split if split else "all"
        should_augment = (split == "train") or (split is None)  # 仅训练集做离线扩增；没有 split 结构时默认全部当训练集处理
        class_dirs = iter_class_dirs(src_root, split)
        if not class_dirs:
            print(f"[{split_key}] 未找到类别目录，跳过")
            continue

        for cls_dir in class_dirs:
            out_dir = (dst_root / split / cls_dir.name) if split else (dst_root / cls_dir.name)
            if should_augment:
                total, written = process_class_dir(
                    cls_dir,
                    out_dir,
                    args.copies,
                    True,
                    rng,
                    args.angle_limit,
                    args.scale_jitter,
                    args.brightness_delta,
                    args.contrast_min,
                    args.contrast_max,
                    args.gamma_min,
                    args.gamma_max,
                    args.blur_prob,
                    args.noise_prob,
                    args.noise_sigma,
                    args.flip_prob,
                    bool(args.add_rot90),
                    bool(args.add_fixed_flip),
                )
                print(f"[{split_key}/{cls_dir.name}] train_total={total}, out_total={written}")
            else:
                total, written = copy_non_train_split(cls_dir, out_dir)
                print(f"[{split_key}/{cls_dir.name}] keep_total={total}, out_total={written}")


if __name__ == "__main__":
    main()
