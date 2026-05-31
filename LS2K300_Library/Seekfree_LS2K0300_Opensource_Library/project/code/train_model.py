#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
NCNN 分类训练脚本（整车工程版）

功能：
1) 使用 ImageFolder 数据集训练轻量分类网络
2) 导出 PyTorch 权重 + ONNX
3) 输出 labels.txt 与 metrics.json（供板端映射）
4) 可选调用 onnx2ncnn 导出 .param/.bin

默认任务是三大类：weapon / supply / vehicle
如果你有别的类别名，也可直接按 ImageFolder 结构训练，标签顺序会写到 labels.txt。
"""

from __future__ import annotations

import argparse
import json
import random
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, Subset
from torchvision import datasets, transforms

RGB_MEAN = [0.485, 0.456, 0.406]  # 官方 TinyClassifier 训练脚本使用的 RGB 均值：PIL/ImageFolder 读图后就是 RGB 语义，板端必须按同顺序归一化
RGB_STD = [0.229, 0.224, 0.225]   # 官方 TinyClassifier 训练脚本使用的 RGB 标准差：NCNN 推理端会据此换算成 mean/norm 常量


def set_seed(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)


class DWConvBlock(nn.Module):
    """深度可分离卷积块：参数量小、适合边缘端分类。"""

    def __init__(self, in_channels: int, out_channels: int, stride: int):
        super().__init__()
        self.block = nn.Sequential(
            nn.Conv2d(in_channels, in_channels, 3, stride, 1, groups=in_channels, bias=False),
            nn.BatchNorm2d(in_channels),
            nn.ReLU(inplace=True),
            nn.Conv2d(in_channels, out_channels, 1, 1, 0, bias=False),
            nn.BatchNorm2d(out_channels),
            nn.ReLU(inplace=True),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.block(x)


class TinyClassifier(nn.Module):
    """与 NCNN 资料一致的轻量分类骨干。"""

    def __init__(self, num_classes: int, width_mult: float = 0.6):
        super().__init__()

        def c(ch: int) -> int:
            return max(8, int(ch * width_mult))

        self.features = nn.Sequential(
            nn.Conv2d(3, c(12), 3, 2, 1, bias=False),
            nn.BatchNorm2d(c(12)),
            nn.ReLU(inplace=True),
            DWConvBlock(c(12), c(16), 1),
            DWConvBlock(c(16), c(24), 2),
            DWConvBlock(c(24), c(32), 1),
            DWConvBlock(c(32), c(48), 2),
            DWConvBlock(c(48), c(48), 1),
            nn.Conv2d(c(48), c(64), 1, 1, 0, bias=False),
            nn.BatchNorm2d(c(64)),
            nn.ReLU(inplace=True),
        )
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.classifier = nn.Linear(c(64), num_classes)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = self.features(x)
        x = self.pool(x).flatten(1)
        return self.classifier(x)


def build_stratified_split(dataset: datasets.ImageFolder, seed: int, train_ratio: float, val_ratio: float):
    per_class_indices = {idx: [] for idx in range(len(dataset.classes))}
    for i, (_, cls) in enumerate(dataset.samples):
        per_class_indices[cls].append(i)

    rng = random.Random(seed)
    train_indices: list[int] = []
    val_indices: list[int] = []
    test_indices: list[int] = []

    for _, indices in per_class_indices.items():
        rng.shuffle(indices)
        n = len(indices)
        n_train = int(n * train_ratio)
        n_val = int(n * val_ratio)
        train_indices.extend(indices[:n_train])
        val_indices.extend(indices[n_train : n_train + n_val])
        test_indices.extend(indices[n_train + n_val :])

    rng.shuffle(train_indices)
    rng.shuffle(val_indices)
    rng.shuffle(test_indices)
    return train_indices, val_indices, test_indices


def build_train_transform(img_size: int, random_erasing_p: float):
    transform_ops = [
        transforms.Resize((img_size, img_size)),
        transforms.RandomHorizontalFlip(0.5),
        transforms.RandomRotation(10),
        transforms.ColorJitter(brightness=0.15, contrast=0.15, saturation=0.15, hue=0.05),
        transforms.ToTensor(),
        transforms.Normalize(RGB_MEAN, RGB_STD),
    ]
    if random_erasing_p > 0.0:
        transform_ops.append(
            transforms.RandomErasing(
                p=random_erasing_p,       # 在线擦除增强概率：默认 0，与资料包基线训练保持一致；需要更强鲁棒性时再手动开启
                scale=(0.02, 0.10),       # 擦除面积范围：最多遮掉 10% 图像，避免 48x48 小图被过度破坏
                ratio=(0.6, 1.8),         # 擦除块宽高比范围：限制遮挡形状，减少异常极端样本
                value="random",           # 擦除区域像素随机：避免模型反而学到固定黑块特征
            )
        )
    return transforms.Compose(transform_ops)


def build_eval_transform(img_size: int):
    return transforms.Compose(
        [
            transforms.Resize((img_size, img_size)),
            transforms.ToTensor(),
            transforms.Normalize(RGB_MEAN, RGB_STD),
        ]
    )


def build_loaders(data_root: Path, img_size: int, batch_size: int, num_workers: int, seed: int, random_erasing_p: float):
    train_tf = build_train_transform(img_size, random_erasing_p)
    eval_tf = build_eval_transform(img_size)

    base = datasets.ImageFolder(str(data_root), transform=None)
    train_idx, val_idx, test_idx = build_stratified_split(base, seed, train_ratio=0.8, val_ratio=0.1)

    train_set = Subset(datasets.ImageFolder(str(data_root), transform=train_tf), train_idx)
    val_set = Subset(datasets.ImageFolder(str(data_root), transform=eval_tf), val_idx)
    test_set = Subset(datasets.ImageFolder(str(data_root), transform=eval_tf), test_idx)

    train_loader = DataLoader(train_set, batch_size=batch_size, shuffle=True, num_workers=num_workers, pin_memory=False)
    val_loader = DataLoader(val_set, batch_size=batch_size, shuffle=False, num_workers=num_workers, pin_memory=False)
    test_loader = DataLoader(test_set, batch_size=batch_size, shuffle=False, num_workers=num_workers, pin_memory=False)
    train_class_counts = [0] * len(base.classes)
    for sample_idx in train_idx:
        _, cls = base.samples[sample_idx]
        train_class_counts[cls] += 1
    return train_loader, val_loader, test_loader, base.classes, base.class_to_idx, train_class_counts


def build_loaders_from_splits(data_root: Path, img_size: int, batch_size: int, num_workers: int, random_erasing_p: float):
    train_tf = build_train_transform(img_size, random_erasing_p)
    eval_tf = build_eval_transform(img_size)

    train_root = data_root / "train"
    val_root = data_root / "val"
    test_root = data_root / "test"
    train_ds = datasets.ImageFolder(str(train_root), transform=train_tf)
    val_ds = datasets.ImageFolder(str(val_root), transform=eval_tf)
    test_ds = datasets.ImageFolder(str(test_root), transform=eval_tf)

    # 固定 split 模式要求三份数据的类别完全一致，避免标签索引错位
    if val_ds.classes != train_ds.classes or test_ds.classes != train_ds.classes:
        raise RuntimeError(
            "split 模式下 train/val/test 的类别目录不一致。\n"
            f"train={train_ds.classes}\nval={val_ds.classes}\ntest={test_ds.classes}"
        )

    train_loader = DataLoader(train_ds, batch_size=batch_size, shuffle=True, num_workers=num_workers, pin_memory=False)
    val_loader = DataLoader(val_ds, batch_size=batch_size, shuffle=False, num_workers=num_workers, pin_memory=False)
    test_loader = DataLoader(test_ds, batch_size=batch_size, shuffle=False, num_workers=num_workers, pin_memory=False)
    train_class_counts = [0] * len(train_ds.classes)
    for _, cls in train_ds.samples:
        train_class_counts[cls] += 1
    return train_loader, val_loader, test_loader, train_ds.classes, train_ds.class_to_idx, train_class_counts


def build_class_weights(train_class_counts: list[int], mode: str) -> torch.Tensor | None:
    if mode == "none":
        return None

    counts = torch.tensor(train_class_counts, dtype=torch.float32)
    counts = torch.clamp(counts, min=1.0)  # 类别计数下限保护：避免极端情况下出现除零
    if mode == "inv":
        weights = counts.sum() / counts  # 直接按频次倒数放大稀缺类损失：纠偏最强，适合类别明显失衡时使用
    elif mode == "sqrt_inv":
        weights = torch.sqrt(counts.sum() / counts)  # 频次倒数开方：比 inv 更温和，优先用于当前这种中等失衡场景
    else:
        raise RuntimeError(f"未知 class weight mode: {mode}")
    weights = weights / weights.mean()  # 归一化到均值 1：保持整体 loss 量级接近原训练流程，减少连锁影响
    return weights


def should_use_fixed_splits(data_root: Path, split_mode: str) -> bool:
    has_splits = (data_root / "train").is_dir() and (data_root / "val").is_dir() and (data_root / "test").is_dir()
    if split_mode == "fixed":
        return True
    if split_mode == "random":
        return False
    return has_splits


def infer_converter_kind(tool_path: str) -> str:
    tool_name = Path(tool_path).name.lower()
    if "pnnx" in tool_name:
        return "pnnx"
    return "onnx2ncnn"


def resolve_ncnn_converter(user_input: str, script_dir: Path) -> tuple[str | None, str | None]:
    # 1) 用户显式传入可执行文件路径：既支持 onnx2ncnn，也支持 pnnx
    if user_input:
        p = Path(user_input).expanduser()
        if p.is_file():
            return infer_converter_kind(str(p)), str(p)
        in_path = shutil.which(user_input)
        if in_path:
            return infer_converter_kind(in_path), in_path

    # 2) 工程内优先找 onnx2ncnn（逐飞工程 deps 目录）
    local_onnx2ncnn = (script_dir / ".." / "deps" / "ncnn" / "install" / "bin" / "onnx2ncnn").resolve()
    if local_onnx2ncnn.is_file():
        return "onnx2ncnn", str(local_onnx2ncnn)

    # 3) 常见的用户本地脚本目录：pip --user 安装 pnnx 时通常落在这里
    user_bin_dir = Path.home() / ".local" / "bin"
    local_candidates = [
        user_bin_dir / "onnx2ncnn",
        user_bin_dir / "onnx2ncnn.exe",
        user_bin_dir / "pnnx",
        user_bin_dir / "pnnx.exe",
    ]
    for candidate in local_candidates:
        if candidate.is_file():
            return infer_converter_kind(str(candidate)), str(candidate)

    # 4) 最后再查系统 PATH
    for tool_name in ("onnx2ncnn", "pnnx"):
        in_path = shutil.which(tool_name)
        if in_path:
            return infer_converter_kind(in_path), in_path
    return None, None


def run_epoch(model, loader, criterion, optimizer, device):
    train_mode = optimizer is not None
    model.train(train_mode)
    total_loss = 0.0
    total_correct = 0
    total_count = 0

    with torch.set_grad_enabled(train_mode):
        for images, labels in loader:
            images = images.to(device)
            labels = labels.to(device)
            logits = model(images)
            loss = criterion(logits, labels)

            if train_mode:
                optimizer.zero_grad()
                loss.backward()
                optimizer.step()

            total_loss += loss.item() * labels.size(0)
            total_correct += (logits.argmax(dim=1) == labels).sum().item()
            total_count += labels.size(0)

    avg_loss = total_loss / max(1, total_count)
    avg_acc = total_correct / max(1, total_count)
    return avg_loss, avg_acc


def benchmark_torch_cpu(model: nn.Module, img_size: int, loops: int = 500, warmup: int = 50) -> float:
    model = model.cpu().eval()
    torch.set_num_threads(1)
    x = torch.randn(1, 3, img_size, img_size)
    with torch.no_grad():
        for _ in range(warmup):
            _ = model(x)
        t0 = time.perf_counter()
        for _ in range(loops):
            _ = model(x)
        t1 = time.perf_counter()
    return (t1 - t0) * 1000.0 / loops


def export_onnx(model: nn.Module, onnx_path: Path, img_size: int):
    model.eval()
    dummy = torch.randn(1, 3, img_size, img_size)
    torch.onnx.export(
        model,
        dummy,
        str(onnx_path),
        opset_version=12,
        do_constant_folding=True,
        input_names=["input"],
        output_names=["output"],
        dynamic_axes={"input": {0: "batch"}, "output": {0: "batch"}},
    )
    try:
        from onnxsim import simplify
        import onnx

        simplified_model, check_ok = simplify(str(onnx_path))
        if not check_ok:
            raise RuntimeError("onnxsim simplify failed")
        onnx.save(simplified_model, str(onnx_path))
        print(f"[INFO] onnxsim 简化完成: {onnx_path}")
    except ImportError:
        print("[WARN] 未安装 onnxsim，保留原始 ONNX 文件。")
    except Exception as exc:  # noqa: BLE001
        print(f"[WARN] onnx 简化失败，保留原始 ONNX: {exc}")


def cleanup_pnnx_temp_files(onnx_path: Path) -> None:
    onnx_dir = onnx_path.parent
    onnx_base = onnx_path.stem
    temp_files = [
        onnx_dir / f"{onnx_base}.pnnx.param",
        onnx_dir / f"{onnx_base}.pnnx.bin",
        onnx_dir / f"{onnx_base}.pnnx.onnx",
        onnx_dir / f"{onnx_base}.pnnxsim.onnx",
        onnx_dir / f"{onnx_base}_pnnx.py",
        onnx_dir / f"{onnx_base}_ncnn.py",
    ]
    for temp_file in temp_files:
        if temp_file.exists():
            temp_file.unlink()


def try_convert_ncnn(
    onnx_path: Path,
    out_param: Path,
    out_bin: Path,
    converter_kind: str,
    converter_path: str,
    img_size: int,
) -> bool:
    try:
        if converter_kind == "onnx2ncnn":
            cmd = [converter_path, str(onnx_path), str(out_param), str(out_bin)]
            subprocess.run(cmd, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        elif converter_kind == "pnnx":
            cmd = [
                converter_path,
                onnx_path.name,
                f"inputshape=[1,3,{img_size},{img_size}]",
                "fp16=0",
                "optlevel=2",
            ]
            subprocess.run(
                cmd,
                check=True,
                cwd=str(onnx_path.parent),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            generated_param = onnx_path.parent / f"{onnx_path.stem}.ncnn.param"
            generated_bin = onnx_path.parent / f"{onnx_path.stem}.ncnn.bin"
            if not generated_param.exists() or not generated_bin.exists():
                raise FileNotFoundError("pnnx 未生成 .ncnn.param/.ncnn.bin")
            shutil.move(str(generated_param), str(out_param))
            shutil.move(str(generated_bin), str(out_bin))
            cleanup_pnnx_temp_files(onnx_path)
        else:
            raise RuntimeError(f"未知转换工具类型: {converter_kind}")
        return True
    except Exception as e:  # noqa: BLE001
        print(f"[WARN] NCNN 转换失败({converter_kind}): {e}")
        return False


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--data-root", type=str, default="dataset_roi_ncnn", help="ImageFolder 数据集根目录")
    p.add_argument("--out-dir", type=str, default="artifacts_ncnn", help="训练产物输出目录")
    p.add_argument("--img-size", type=int, default=48, help="输入分辨率（当前工程默认 48，与板端 ROI 主链一致）")
    p.add_argument("--batch-size", type=int, default=64)
    p.add_argument("--epochs", type=int, default=120)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--weight-decay", type=float, default=2e-4)
    p.add_argument("--num-workers", type=int, default=0)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--width-mult", type=float, default=0.6)
    p.add_argument(
        "--random-erasing-p",
        type=float,
        default=0.0,
        help="在线 RandomErasing 概率；默认 0，与 NCNN 资料包训练基线一致，若想启用工程扩展增强可改成 0.25",
    )
    p.add_argument("--patience", type=int, default=8)
    p.add_argument("--target-acc", type=float, default=0.90)
    p.add_argument(
        "--split-mode",
        type=str,
        default="auto",
        choices=["auto", "fixed", "random"],
        help="数据集划分模式：auto(自动检测 train/val/test)、fixed(强制用 split)、random(随机切分)",
    )
    p.add_argument(
        "--class-weight-mode",
        type=str,
        default="none",
        choices=["none", "inv", "sqrt_inv"],
        help="训练损失类别权重模式：none=不加权，inv=频次倒数，sqrt_inv=频次倒数开方（当前更适合轻度偏类纠偏）",
    )
    p.add_argument("--resume-best-ckpt", type=str, default="", help="继续训练时可指定已有 best_model.pt，只恢复模型权重后接着训")
    p.add_argument("--deploy-prefix", type=str, default="model_ncnn", help="部署模型前缀，不含后缀")
    p.add_argument(
        "--convert-ncnn",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="训练后尝试调用 onnx2ncnn 转换，默认开启；若本机没有转换工具可用 --no-convert-ncnn 关闭",
    )
    p.add_argument("--onnx2ncnn", type=str, default="", help="onnx2ncnn 或 pnnx 可执行文件路径，可留空自动探测")
    return p.parse_args()


def main():
    args = parse_args()
    set_seed(args.seed)

    data_root = Path(args.data_root)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    if not data_root.exists():
        raise FileNotFoundError(f"数据集目录不存在: {data_root}")

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"[INFO] device={device}")
    print(f"[INFO] data_root={data_root}")

    use_fixed_splits = should_use_fixed_splits(data_root, args.split_mode)
    if use_fixed_splits:
        print("[INFO] split_mode=fixed: 使用 data_root/train|val|test")
        train_loader, val_loader, test_loader, classes, class_to_idx, train_class_counts = build_loaders_from_splits(
            data_root=data_root,
            img_size=args.img_size,
            batch_size=args.batch_size,
            num_workers=args.num_workers,
            random_erasing_p=args.random_erasing_p,
        )
    else:
        print("[INFO] split_mode=random: 对整个数据集随机切分 train/val/test")
        train_loader, val_loader, test_loader, classes, class_to_idx, train_class_counts = build_loaders(
            data_root=data_root,
            img_size=args.img_size,
            batch_size=args.batch_size,
            num_workers=args.num_workers,
            seed=args.seed,
            random_erasing_p=args.random_erasing_p,
        )
    print(f"[INFO] classes={classes}")
    print(f"[INFO] train/val/test={len(train_loader.dataset)}/{len(val_loader.dataset)}/{len(test_loader.dataset)}")
    print(f"[INFO] train_class_counts={dict(zip(classes, train_class_counts))}")

    model = TinyClassifier(num_classes=len(classes), width_mult=args.width_mult).to(device)
    n_params = sum(p.numel() for p in model.parameters())
    print(f"[INFO] num_params={n_params}")

    if args.resume_best_ckpt:
        resume_ckpt_path = Path(args.resume_best_ckpt)
        if not resume_ckpt_path.exists():
            raise FileNotFoundError(f"resume checkpoint not found: {resume_ckpt_path}")
        resume_ckpt = torch.load(resume_ckpt_path, map_location="cpu")
        model.load_state_dict(resume_ckpt["model_state"])
        print(f"[INFO] resume_best_ckpt={resume_ckpt_path}")

    class_weights = build_class_weights(train_class_counts, args.class_weight_mode)
    if class_weights is not None:
        print(f"[INFO] class_weight_mode={args.class_weight_mode} class_weights={class_weights.tolist()}")
        criterion = nn.CrossEntropyLoss(weight=class_weights.to(device))
    else:
        print("[INFO] class_weight_mode=none")
        criterion = nn.CrossEntropyLoss()
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs)

    best_val_acc = 0.0
    best_epoch = -1
    bad_epochs = 0
    reached_target = False
    best_ckpt = out_dir / "best_model.pt"

    for epoch in range(1, args.epochs + 1):
        tr_loss, tr_acc = run_epoch(model, train_loader, criterion, optimizer, device)
        va_loss, va_acc = run_epoch(model, val_loader, criterion, None, device)
        scheduler.step()

        print(
            f"[E{epoch:02d}] train_loss={tr_loss:.4f} train_acc={tr_acc:.4f} "
            f"val_loss={va_loss:.4f} val_acc={va_acc:.4f}"
        )

        if va_acc > best_val_acc:
            best_val_acc = va_acc
            best_epoch = epoch
            bad_epochs = 0
            torch.save(
                {
                    "model_state": model.state_dict(),
                    "classes": classes,
                    "class_to_idx": class_to_idx,
                    "img_size": args.img_size,
                    "width_mult": args.width_mult,
                    "mean": RGB_MEAN,
                    "std": RGB_STD,
                    "channel_order": "rgb",  # 训练侧按 torchvision/PIL 的 RGB 语义归一化，板端需把 OpenCV BGR 输入转成 RGB 后再喂给 NCNN
                },
                best_ckpt,
            )
        else:
            bad_epochs += 1

        if best_val_acc >= args.target_acc:
            reached_target = True
            print(f"[INFO] 达到 target_acc={args.target_acc:.4f}，提前结束训练。")
            break
        if bad_epochs >= args.patience:
            print(f"[INFO] 触发 early-stop，best_epoch={best_epoch}")
            break

    ckpt = torch.load(best_ckpt, map_location="cpu")
    model.load_state_dict(ckpt["model_state"])
    model = model.to(device)
    te_loss, te_acc = run_epoch(model, test_loader, criterion, None, device)
    cpu_ms = benchmark_torch_cpu(model, args.img_size)

    onnx_path = out_dir / "model.onnx"
    export_onnx(model.cpu(), onnx_path, args.img_size)

    labels_path = out_dir / "labels.txt"
    labels_path.write_text("\n".join(classes) + "\n", encoding="utf-8")

    metrics = {
        "best_val_acc": float(best_val_acc),
        "best_epoch": int(best_epoch),
        "target_acc": float(args.target_acc),
        "reached_target_acc": bool(reached_target),
        "test_acc": float(te_acc),
        "test_loss": float(te_loss),
        "torch_cpu_1thread_ms": float(cpu_ms),
        "num_params": int(n_params),
        "classes": classes,
        "img_size": int(args.img_size),
        "width_mult": float(args.width_mult),
        "random_erasing_p": float(args.random_erasing_p),
        "class_weight_mode": args.class_weight_mode,
        "train_class_counts": train_class_counts,
        "class_weights": class_weights.tolist() if class_weights is not None else None,
        "mean": RGB_MEAN,
        "std": RGB_STD,
        "channel_order": "rgb",
        "labels_path": str(labels_path),
        "onnx_path": str(onnx_path),
    }
    (out_dir / "metrics.json").write_text(json.dumps(metrics, indent=2, ensure_ascii=False), encoding="utf-8")

    deploy_prefix = Path(args.deploy_prefix)
    deploy_labels = deploy_prefix.with_suffix(".labels.txt")
    deploy_labels.write_text("\n".join(classes) + "\n", encoding="utf-8")
    print(f"[INFO] 写出部署标签文件: {deploy_labels}")

    if args.convert_ncnn:
        deploy_param = deploy_prefix.with_suffix(".param")
        deploy_bin = deploy_prefix.with_suffix(".bin")
        tool_kind, tool_path = resolve_ncnn_converter(args.onnx2ncnn, Path(__file__).resolve().parent)
        if not tool_path:
            print("[WARN] 未找到 onnx2ncnn/pnnx，跳过 NCNN 转换。")
            print("[WARN] 可通过 --onnx2ncnn 指定工具路径，或安装到 PATH / ~/.local/bin。")
        else:
            print(f"[INFO] 使用 {tool_kind}: {tool_path}")
            ok = try_convert_ncnn(onnx_path, deploy_param, deploy_bin, tool_kind, tool_path, args.img_size)
            if ok:
                print(f"[INFO] NCNN 导出成功: {deploy_param} / {deploy_bin}")
            else:
                print("[WARN] NCNN 导出失败，仅保留 ONNX 与 labels。")

    print("[DONE] 训练完成。")


if __name__ == "__main__":
    main()
