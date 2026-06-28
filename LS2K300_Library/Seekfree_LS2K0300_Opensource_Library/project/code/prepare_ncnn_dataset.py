#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
将现有数据集整理为 NCNN 三大类目录（weapon/supply/vehicle）。

支持两种输入结构：
1) root/train|val|test/<class_name>/*.jpg
2) root/<class_name>/*.jpg

输出默认保留 split 结构，方便你沿用现有 train/val/test。
"""

from __future__ import annotations

import argparse
import shutil
from collections import defaultdict
from pathlib import Path


BIG_CLASSES = ("weapon", "supply", "vehicle")
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}

SMALL_TO_BIG = {
    # weapon
    "武器": "weapon",
    "枪械": "weapon",
    "手榴弹": "weapon",
    "weapon": "weapon",
    "gun": "weapon",
    "explosive": "weapon",
    "dagger": "weapon",
    "baton": "weapon",
    "fire_axe": "weapon",
    "fireaxe": "weapon",
    # supply
    "物资": "supply",
    "补给": "supply",
    "急救包": "supply",
    "望远镜": "supply",
    "supply": "supply",
    "supplies": "supply",
    "first_aid": "supply",
    "firstaid": "supply",
    "flashlight": "supply",
    "walkie_talkie": "supply",
    "walkietalkie": "supply",
    "vest": "supply",
    "binoculars": "supply",
    "helmet": "supply",
    "digit": "supply",
    "letter": "supply",
    # vehicle
    "车辆": "vehicle",
    "交通工具": "vehicle",
    "救护车": "vehicle",
    "装甲车": "vehicle",
    "vehicle": "vehicle",
    "fire_truck": "vehicle",
    "firetruck": "vehicle",
    "ambulance": "vehicle",
    "armored_vehicle": "vehicle",
    "armoredvehicle": "vehicle",
    "motorcycle": "vehicle",
    "bike": "vehicle",
    "bicycle": "vehicle",
}


def normalize_label(name: str) -> str:
    out = []
    prev_sep = False
    for ch in name.strip().lower():
        if ch.isalnum():
            out.append(ch)
            prev_sep = False
        elif not prev_sep:
            out.append("_")
            prev_sep = True
    key = "".join(out).strip("_")
    return key


def detect_splits(src_root: Path) -> list[str]:
    split_names = ["train", "val", "test"]
    if all((src_root / s).is_dir() for s in split_names):
        return split_names
    return []


def unique_target(dst_dir: Path, base_name: str) -> Path:
    p = dst_dir / base_name
    if not p.exists():
        return p
    stem = p.stem
    suf = p.suffix
    idx = 1
    while True:
        q = dst_dir / f"{stem}__{idx}{suf}"
        if not q.exists():
            return q
        idx += 1


def collect_class_dirs(src_root: Path, split: str | None) -> list[Path]:
    base = src_root / split if split else src_root
    if not base.exists():
        return []
    class_dirs = []
    for d in sorted(base.iterdir()):
        if not d.is_dir():
            continue
        # 顶层模式下避免把 train/val/test 当成类别目录
        if split is None and d.name in {"train", "val", "test"}:
            continue
        class_dirs.append(d)
    return class_dirs


def process_split(src_root: Path, dst_root: Path, split: str | None, dry_run: bool):
    split_key = split if split else "all"
    class_dirs = collect_class_dirs(src_root, split)
    stats = defaultdict(int)
    skipped_class = defaultdict(int)

    if not dry_run:
        for big in BIG_CLASSES:
            out_dir = (dst_root / split / big) if split else (dst_root / big)
            out_dir.mkdir(parents=True, exist_ok=True)

    for cls_dir in class_dirs:
        raw_name = cls_dir.name
        norm_name = normalize_label(raw_name)
        big = SMALL_TO_BIG.get(norm_name)
        if big is None:
            skipped_class[raw_name] += 1
            continue

        for src_img in sorted(cls_dir.rglob("*")):
            if not src_img.is_file():
                continue
            if src_img.suffix.lower() not in IMAGE_EXTS:
                continue

            # 文件名前加原小类前缀，避免汇总到三大类后重名覆盖
            dst_base = f"{norm_name}__{src_img.stem}{src_img.suffix.lower()}"
            out_dir = (dst_root / split / big) if split else (dst_root / big)
            dst_img = unique_target(out_dir, dst_base)
            if not dry_run:
                shutil.copy2(src_img, dst_img)
            stats[big] += 1

    return split_key, stats, skipped_class


def print_summary(title: str, all_stats, all_skipped):
    print(f"\n[{title}] 统计结果")
    for split_key in all_stats:
        counts = all_stats[split_key]
        total = sum(counts.get(c, 0) for c in BIG_CLASSES)
        print(
            f"  - {split_key:<5} total={total:<6} "
            f"weapon={counts.get('weapon', 0):<6} "
            f"supply={counts.get('supply', 0):<6} "
            f"vehicle={counts.get('vehicle', 0):<6}"
        )
    if all_skipped:
        print("  - 跳过的未知类别目录:")
        for split_key, names in all_skipped.items():
            if not names:
                continue
            detail = ", ".join(sorted(names.keys()))
            print(f"    {split_key}: {detail}")


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src-root", type=str, required=True, help="输入数据集根目录，例如 dataset 或 dataset_roi")
    ap.add_argument("--dst-root", type=str, required=True, help="输出数据集根目录，例如 dataset_ncnn")
    ap.add_argument("--clean", action="store_true", help="先删除输出目录后重建")
    ap.add_argument("--dry-run", action="store_true", help="仅统计，不实际复制文件")
    return ap.parse_args()


def main():
    args = parse_args()
    src_root = Path(args.src_root)
    dst_root = Path(args.dst_root)
    if not src_root.exists():
        raise FileNotFoundError(f"输入目录不存在: {src_root}")

    if args.clean and dst_root.exists() and not args.dry_run:
        shutil.rmtree(dst_root)
    if not args.dry_run:
        dst_root.mkdir(parents=True, exist_ok=True)

    splits = detect_splits(src_root)
    targets = splits if splits else [None]

    all_stats = {}
    all_skipped = {}
    for split in targets:
        split_key, stats, skipped = process_split(src_root, dst_root, split, args.dry_run)
        all_stats[split_key] = stats
        all_skipped[split_key] = skipped

    print_summary(f"{src_root} -> {dst_root}", all_stats, all_skipped)


if __name__ == "__main__":
    main()
