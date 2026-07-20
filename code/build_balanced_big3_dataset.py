#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Balance six source subclasses inside a three-class training dataset."""

from __future__ import annotations

import argparse
import random
import shutil
from pathlib import Path

import cv2
import numpy as np


SMALL_TO_BIG = {
    "装甲车": "vehicle",
    "救护车": "vehicle",
    "望远镜": "supply",
    "急救包": "supply",
    "手榴弹": "weapon",
    "枪械": "weapon",
}


def small_name_from_file(path: Path) -> str:
    parts = path.name.split("__")
    if len(parts) > 1 and parts[0] in {"车辆", "武器", "物资"}:
        return parts[1]
    return parts[0]


def make_variant(image: np.ndarray, index: int, rng: random.Random) -> np.ndarray:
    mode = index % 6
    if mode == 0:
        return cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
    if mode == 1:
        return cv2.rotate(image, cv2.ROTATE_180)
    if mode == 2:
        return cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE)
    if mode == 3:
        return cv2.flip(image, 1)

    height, width = image.shape[:2]
    matrix = cv2.getRotationMatrix2D(
        (width * 0.5, height * 0.5),
        rng.uniform(-14.0, 14.0),
        rng.uniform(0.90, 1.10),
    )
    out = cv2.warpAffine(image, matrix, (width, height), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT_101)
    out = np.clip(out.astype(np.float32) * rng.uniform(0.82, 1.18) + rng.uniform(-26.0, 26.0), 0, 255).astype(np.uint8)
    if mode == 5:
        gamma = rng.uniform(0.82, 1.18)
        lut = np.array([np.clip(((value / 255.0) ** (1.0 / gamma)) * 255.0, 0, 255) for value in range(256)], dtype=np.uint8)
        out = cv2.LUT(out, lut)
        if rng.random() < 0.5:
            out = cv2.GaussianBlur(out, (3, 3), 0.0)
    return out


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--src-root", required=True)
    parser.add_argument("--dst-root", required=True)
    parser.add_argument("--target-per-small", type=int, required=True)
    parser.add_argument("--seed", type=int, default=20260720)
    args = parser.parse_args()

    src_root = Path(args.src_root)
    dst_root = Path(args.dst_root)
    if dst_root.exists():
        raise FileExistsError(f"output exists: {dst_root}")
    if not src_root.exists():
        raise FileNotFoundError(f"input missing: {src_root}")

    shutil.copytree(src_root, dst_root)
    rng = random.Random(args.seed)
    np.random.seed(args.seed)
    groups: dict[str, list[Path]] = {small: [] for small in SMALL_TO_BIG}
    for big in ("weapon", "supply", "vehicle"):
        for path in sorted((dst_root / "train" / big).glob("*.jpg")):
            small = small_name_from_file(path)
            if small in groups:
                groups[small].append(path)

    print("balance_summary")
    for small, big in SMALL_TO_BIG.items():
        sources = groups[small]
        if not sources:
            raise RuntimeError(f"no train samples for {small}")
        if len(sources) > args.target_per_small:
            raise RuntimeError(f"{small} has {len(sources)}, above target {args.target_per_small}")
        added = args.target_per_small - len(sources)
        out_dir = dst_root / "train" / big
        for index in range(added):
            source = sources[index % len(sources)]
            data = np.fromfile(str(source), dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError(f"cannot read: {source}")
            out = make_variant(image, index, rng)
            out_path = out_dir / f"{source.stem}__balance{index:05d}.jpg"
            ok, encoded = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
            if not ok:
                raise RuntimeError(f"cannot encode: {out_path}")
            encoded.tofile(str(out_path))
        print(f"{small}: original={len(sources)}, added={added}, final={args.target_per_small}")

    for split in ("train", "val", "test"):
        print(f"{split}_total={sum(1 for _ in (dst_root / split).rglob('*.jpg'))}")


if __name__ == "__main__":
    main()
