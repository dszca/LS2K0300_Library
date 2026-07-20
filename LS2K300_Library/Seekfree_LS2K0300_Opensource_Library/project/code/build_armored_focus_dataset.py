#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Add restrained robustness variants for armored-vehicle training images only."""

from __future__ import annotations

import argparse
import random
import shutil
from pathlib import Path

import cv2
import numpy as np


def robust_variant(image: np.ndarray, mode: int, rng: random.Random) -> np.ndarray:
    height, width = image.shape[:2]
    angle = rng.uniform(-9.0, 9.0)
    scale = rng.uniform(0.90, 1.08)
    shift_x = rng.uniform(-0.07, 0.07) * width
    shift_y = rng.uniform(-0.07, 0.07) * height
    matrix = cv2.getRotationMatrix2D((width * 0.5, height * 0.5), angle, scale)
    matrix[0, 2] += shift_x
    matrix[1, 2] += shift_y
    out = cv2.warpAffine(
        image,
        matrix,
        (width, height),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REFLECT_101,
    )

    if mode % 3 == 0:
        # Simulate exposure changes seen against bright or dark backgrounds.
        out = np.clip(out.astype(np.float32) * rng.uniform(0.72, 1.24) + rng.uniform(-20.0, 20.0), 0, 255).astype(np.uint8)
    elif mode % 3 == 1:
        # Mild chroma shift, not a synthetic color overhaul.
        hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV).astype(np.float32)
        hsv[:, :, 1] *= rng.uniform(0.78, 1.15)
        hsv[:, :, 2] *= rng.uniform(0.80, 1.16)
        out = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)
    else:
        # Small camera-motion / focus degradation.
        out = cv2.GaussianBlur(out, (3, 3), rng.uniform(0.15, 0.75))
        noise = rng.normalvariate(0.0, 3.0)
        out = np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    return out


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--src-root", required=True)
    parser.add_argument("--dst-root", required=True)
    parser.add_argument("--copies-per-image", type=int, default=1)
    parser.add_argument("--seed", type=int, default=20260720)
    args = parser.parse_args()

    src_root = Path(args.src_root)
    dst_root = Path(args.dst_root)
    if dst_root.exists():
        raise FileExistsError(f"output exists: {dst_root}")
    if args.copies_per_image < 1:
        raise ValueError("copies-per-image must be at least 1")

    shutil.copytree(src_root, dst_root)
    rng = random.Random(args.seed)
    train_dir = dst_root / "train" / "vehicle"
    sources = sorted(path for path in train_dir.glob("*装甲车*.jpg") if "__armfocus" not in path.stem)
    written = 0
    for source in sources:
        raw = np.fromfile(str(source), dtype=np.uint8)
        image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError(f"cannot read: {source}")
        for index in range(args.copies_per_image):
            out = robust_variant(image, index, rng)
            destination = train_dir / f"{source.stem}__armfocus{index:02d}.jpg"
            ok, encoded = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
            if not ok:
                raise RuntimeError(f"cannot encode: {destination}")
            encoded.tofile(str(destination))
            written += 1

    print(f"armored_sources={len(sources)} added={written}")
    for split in ("train", "val", "test"):
        print(f"{split}_total={sum(1 for _ in (dst_root / split).rglob('*.jpg'))}")


if __name__ == "__main__":
    main()
