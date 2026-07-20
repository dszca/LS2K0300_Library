#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Evaluate a trained three-class model by the six source subclasses in test."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path

import torch
from torch.utils.data import DataLoader
from torchvision import datasets

from train_model import TinyClassifier, build_eval_transform


SMALL_CLASSES = ["急救包", "手榴弹", "救护车", "望远镜", "枪械", "装甲车"]
SMALL_TO_BIG = {
    "急救包": "supply",
    "望远镜": "supply",
    "救护车": "vehicle",
    "装甲车": "vehicle",
    "手榴弹": "weapon",
    "枪械": "weapon",
}


def small_class_from_name(filename: str) -> str:
    matched = [small for small in SMALL_CLASSES if small in filename]
    if len(matched) != 1:
        raise RuntimeError(f"cannot determine small class: {filename}, matched={matched}")
    return matched[0]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--data-root", required=True)
    parser.add_argument("--model-dir", required=True)
    args = parser.parse_args()

    data_root = Path(args.data_root)
    model_dir = Path(args.model_dir)
    checkpoint = torch.load(model_dir / "best_model.pt", map_location="cpu", weights_only=False)
    classes = checkpoint["classes"]
    model = TinyClassifier(num_classes=len(classes), width_mult=checkpoint["width_mult"])
    model.load_state_dict(checkpoint["model_state"])
    model.eval()

    dataset = datasets.ImageFolder(
        str(data_root / "test"),
        transform=build_eval_transform(checkpoint["img_size"]),
    )
    if dataset.classes != classes:
        raise RuntimeError(f"class mismatch: dataset={dataset.classes}, checkpoint={classes}")

    loader = DataLoader(dataset, batch_size=64, shuffle=False, num_workers=0)
    by_small = {small: Counter() for small in SMALL_CLASSES}
    confusion = {small: Counter() for small in SMALL_CLASSES}
    offset = 0
    with torch.inference_mode():
        for images, targets in loader:
            predictions = model(images).argmax(dim=1)
            batch_samples = dataset.samples[offset : offset + len(targets)]
            offset += len(targets)
            for (path, target), prediction in zip(batch_samples, predictions.tolist()):
                small = small_class_from_name(Path(path).name)
                by_small[small]["total"] += 1
                by_small[small]["correct"] += int(prediction == target)
                confusion[small][classes[prediction]] += 1

    overall_correct = sum(counts["correct"] for counts in by_small.values())
    result = {
        "model_dir": str(model_dir),
        "test_total": len(dataset),
        "overall_correct": overall_correct,
        "overall_acc": overall_correct / len(dataset),
        "classes": classes,
        "per_small_class": {},
    }
    for small in SMALL_CLASSES:
        total = by_small[small]["total"]
        correct = by_small[small]["correct"]
        result["per_small_class"][small] = {
            "mapped_big_class": SMALL_TO_BIG[small],
            "total": total,
            "correct": correct,
            "accuracy": correct / total,
            "predicted_big_class_counts": dict(confusion[small]),
        }

    out_path = model_dir / "small_class_test_metrics.json"
    out_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    print(f"written={out_path}")


if __name__ == "__main__":
    main()
