#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Add a reproducible, leakage-free validation slice from reinforcement ROIs."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path


SMALL_TO_BIG = {
    "装甲车": "vehicle",
    "救护车": "vehicle",
    "望远镜": "supply",
    "急救包": "supply",
    "手榴弹": "weapon",
    "枪械": "weapon",
}


def image_stem(path: Path) -> str:
    return path.stem


def evenly_spaced(paths: list[Path], count: int) -> list[Path]:
    if len(paths) < count:
        raise RuntimeError(f"only {len(paths)} candidates, need {count}")
    if count == 1:
        return [paths[len(paths) // 2]]
    return [paths[round(i * (len(paths) - 1) / (count - 1))] for i in range(count)]


def names_in_split(root: Path, split: str) -> set[str]:
    return {image_stem(path) for path in (root / split).rglob("*.jpg")}


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Copy a fixed dataset and move stride-sampled reinforcement originals into val."
    )
    parser.add_argument("--src-root", required=True, help="Existing fixed train/val/test dataset")
    parser.add_argument("--reinforce-root", required=True, help="48x48 drawn-box reinforcement ROI dataset")
    parser.add_argument("--dst-root", required=True)
    parser.add_argument("--per-small", type=int, default=84, help="Validation samples per subclass (6 x 84 = 504)")
    args = parser.parse_args()

    src_root = Path(args.src_root)
    reinforce_root = Path(args.reinforce_root)
    dst_root = Path(args.dst_root)
    if dst_root.exists():
        raise FileExistsError(f"output exists: {dst_root}")
    for split in ("train", "val", "test"):
        if not (src_root / split).is_dir():
            raise FileNotFoundError(f"missing split: {src_root / split}")
    if not (reinforce_root / "train").is_dir():
        raise FileNotFoundError(f"missing reinforcement train: {reinforce_root / 'train'}")

    # Test is immutable. Existing validation is also excluded to avoid accidental duplicates.
    blocked = names_in_split(src_root, "test") | names_in_split(src_root, "val")
    shutil.copytree(src_root, dst_root)

    selected_total = 0
    removed_total = 0
    for small, big in SMALL_TO_BIG.items():
        candidates = sorted(
            path
            for path in (reinforce_root / "train").rglob(f"{small}__*.jpg")
            if image_stem(path) not in blocked
        )
        selected = evenly_spaced(candidates, args.per_small)
        val_dir = dst_root / "val" / big
        train_dir = dst_root / "train" / big
        val_dir.mkdir(parents=True, exist_ok=True)

        for source in selected:
            stem = image_stem(source)
            shutil.copy2(source, val_dir / source.name)
            # The train directory uses this stem for the original and every offline augmentation.
            for train_path in train_dir.glob(f"{stem}*.jpg"):
                train_path.unlink()
                removed_total += 1
            blocked.add(stem)
        selected_total += len(selected)
        print(f"{small}: candidates={len(candidates)}, moved_to_val={len(selected)}")

    train_count = sum(1 for _ in (dst_root / "train").rglob("*.jpg"))
    val_count = sum(1 for _ in (dst_root / "val").rglob("*.jpg"))
    test_count = sum(1 for _ in (dst_root / "test").rglob("*.jpg"))
    print(f"selected_total={selected_total}, removed_train_files={removed_total}")
    print(f"train={train_count}, val={val_count}, test={test_count}")


if __name__ == "__main__":
    main()
