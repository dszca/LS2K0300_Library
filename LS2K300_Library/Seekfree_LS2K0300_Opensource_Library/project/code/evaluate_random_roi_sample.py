#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Stratified random evaluation from the original drawn-box ROI pool."""

from __future__ import annotations

import argparse
import json
import random
from collections import Counter
from pathlib import Path

import torch
from PIL import Image

from evaluate_small_class_metrics import SMALL_CLASSES, SMALL_TO_BIG, small_class_from_name
from train_model import TinyClassifier, build_eval_transform


def proportional_counts(groups: dict[str, list[Path]], sample_count: int) -> dict[str, int]:
    total = sum(len(paths) for paths in groups.values())
    if sample_count > total:
        raise ValueError(f"sample_count={sample_count} exceeds total={total}")

    raw = {small: sample_count * len(paths) / total for small, paths in groups.items()}
    counts = {small: int(value) for small, value in raw.items()}
    remaining = sample_count - sum(counts.values())
    ranked = sorted(groups, key=lambda small: (raw[small] - counts[small], len(groups[small])), reverse=True)
    for small in ranked[:remaining]:
        counts[small] += 1
    return counts


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--roi-root", required=True)
    parser.add_argument("--model-dir", required=True)
    parser.add_argument("--sample-count", type=int, default=1500)
    parser.add_argument("--seed", type=int, default=20260720)
    args = parser.parse_args()

    roi_root = Path(args.roi_root)
    model_dir = Path(args.model_dir)
    groups = {
        small: sorted((roi_root / "train").rglob(f"{small}__*.jpg"))
        for small in SMALL_CLASSES
    }
    for small, paths in groups.items():
        if not paths:
            raise RuntimeError(f"no original ROI for {small}")

    picks_per_small = proportional_counts(groups, args.sample_count)
    rng = random.Random(args.seed)
    samples: list[tuple[Path, str]] = []
    for small in SMALL_CLASSES:
        samples.extend((path, small) for path in rng.sample(groups[small], picks_per_small[small]))
    rng.shuffle(samples)

    checkpoint = torch.load(model_dir / "best_model.pt", map_location="cpu", weights_only=False)
    classes = checkpoint["classes"]
    model = TinyClassifier(num_classes=len(classes), width_mult=checkpoint["width_mult"])
    model.load_state_dict(checkpoint["model_state"])
    model.eval()
    transform = build_eval_transform(checkpoint["img_size"])

    counts = {small: Counter() for small in SMALL_CLASSES}
    confusion = {small: Counter() for small in SMALL_CLASSES}
    selected_records = []
    with torch.inference_mode():
        for path, small in samples:
            with Image.open(path) as image:
                tensor = transform(image.convert("RGB")).unsqueeze(0)
            prediction = model(tensor).argmax(dim=1).item()
            expected = classes.index(SMALL_TO_BIG[small])
            counts[small]["total"] += 1
            counts[small]["correct"] += int(prediction == expected)
            confusion[small][classes[prediction]] += 1
            selected_records.append({"path": str(path), "small_class": small})

    overall_correct = sum(counter["correct"] for counter in counts.values())
    result = {
        "roi_root": str(roi_root),
        "model_dir": str(model_dir),
        "sample_count": len(samples),
        "seed": args.seed,
        "sampling": "stratified_proportional_from_original_drawn_box_roi_pool",
        "overall_correct": overall_correct,
        "overall_accuracy": overall_correct / len(samples),
        "per_small_class": {},
        "selected_samples": selected_records,
    }
    for small in SMALL_CLASSES:
        total = counts[small]["total"]
        correct = counts[small]["correct"]
        result["per_small_class"][small] = {
            "mapped_big_class": SMALL_TO_BIG[small],
            "total": total,
            "correct": correct,
            "accuracy": correct / total,
            "predicted_big_class_counts": dict(confusion[small]),
        }

    out_path = model_dir / f"random_roi_sample_{len(samples)}_seed{args.seed}.json"
    out_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in result.items() if key != "selected_samples"}, ensure_ascii=False, indent=2))
    print(f"written={out_path}")


if __name__ == "__main__":
    main()
