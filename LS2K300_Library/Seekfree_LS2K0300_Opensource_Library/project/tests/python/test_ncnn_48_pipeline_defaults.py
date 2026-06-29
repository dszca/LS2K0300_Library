#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import importlib.util
import sys
from pathlib import Path

import cv2
import numpy as np


PROJECT_DIR = Path(__file__).resolve().parents[2]
CODE_DIR = PROJECT_DIR / "code"


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def parse_args(module, argv):
    old_argv = sys.argv[:]
    try:
        sys.argv = argv
        return module.parse_args()
    finally:
        sys.argv = old_argv


def test_roi_extract_defaults_match_current_board_crop_and_48_output():
    roi_extract = load_module("roi_extract", CODE_DIR / "roi_extract.py")

    args = parse_args(roi_extract, ["roi_extract.py"])

    assert args.method == "board"
    assert args.output_size == 48
    assert args.roi_width == 25
    assert args.roi_height == 18
    assert args.roi_bottom_margin == 2
    assert args.scan_top_cutoff == 90
    assert args.scan_x_min == 50
    assert args.scan_x_max == 110
    assert args.scan_y_step == 2
    assert args.trigger_min_points == 7
    assert args.slowdown_min_points == 4
    assert args.trigger_y_min == 38
    assert args.first_point_scan_down == 20

    drawn_args = parse_args(roi_extract, ["roi_extract.py", "--method", "drawn-box"])
    assert drawn_args.method == "drawn-box"


def test_training_and_light_augmentation_defaults_are_48_and_rotation_enabled():
    train_model = load_module("train_model", CODE_DIR / "train_model.py")
    augment_dataset = load_module("augment_dataset", CODE_DIR / "augment_dataset.py")

    train_args = parse_args(train_model, ["train_model.py"])
    aug_args = parse_args(augment_dataset, ["augment_dataset.py", "--src-root", "in", "--dst-root", "out"])

    assert train_args.img_size == 48
    assert aug_args.copies == 1
    assert aug_args.add_rot90 == 1
    assert aug_args.add_fixed_flip == 0


def test_roi_extract_processes_nested_big_class_dataset(tmp_path):
    roi_extract = load_module("roi_extract_nested", CODE_DIR / "roi_extract.py")

    src_dir = tmp_path / "训练集" / "武器" / "枪械"
    src_dir.mkdir(parents=True)
    image = np.full((240, 320, 3), 255, dtype=np.uint8)
    image[110:145, 130:190] = (0, 0, 220)
    assert cv2.imwrite(str(src_dir / "sample.jpg"), image)

    out_dir = tmp_path / "roi" / "武器"
    total, ok = roi_extract.process_class_dir(
        src_dir=tmp_path / "训练集" / "武器",
        dst_dir=out_dir,
        method="board",
        red_pixel_min=35,
        red_pixel_max=250,
        roi_width=25,
        roi_height=18,
        roi_bottom_margin=2,
        output_size=48,
        detect_width=160,
        detect_height=120,
        red_r_min=120,
        red_g_max=80,
        red_b_max=80,
        scan_top_cutoff=90,
        center_min_ratio=0.25,
        center_max_ratio=0.75,
        trigger_bottom_band=100,
        min_component_w=4,
        min_component_h=4,
        scan_x_min=50,
        scan_x_max=110,
        scan_y_step=2,
        black_run_min=2,
        first_point_scan_down=20,
        slowdown_min_points=4,
        trigger_min_points=7,
        slowdown_y_min=5,
        trigger_y_min=38,
    )

    assert total == 1
    assert ok == 1
    outputs = list(out_dir.glob("*.jpg"))
    assert len(outputs) == 1
    cropped = cv2.imread(str(outputs[0]))
    assert cropped.shape[:2] == (48, 48)


def test_roi_extract_exposes_board_matching_detection_and_roi_geometry():
    roi_extract = load_module("roi_extract_board_match", CODE_DIR / "roi_extract.py")

    image = np.full((240, 320, 3), 255, dtype=np.uint8)
    image[100:144, 120:200] = (0, 0, 220)

    result = roi_extract.extract_board_red_roi(
        img=image,
        roi_width_160=25,
        roi_height_160=18,
        roi_bottom_margin_160=2,
        output_size=48,
        detect_width=160,
        detect_height=120,
        red_r_min=120,
        red_g_max=80,
        red_b_max=80,
        scan_top_cutoff=90,
        scan_x_min=50,
        scan_x_max=110,
        scan_y_step=2,
        black_run_min=2,
        first_point_scan_down=20,
        slowdown_min_points=4,
        trigger_min_points=7,
        slowdown_y_min=5,
        trigger_y_min=38,
    )

    assert result is not None
    assert result.roi.shape[:2] == (48, 48)
    assert result.trigger_160.valid
    assert result.trigger_160.minx == 60
    assert result.trigger_160.maxx == 99
    assert result.trigger_160.first_y == 50
    assert result.trigger_160.last_y == 50
    assert result.trigger_160.lower_first_y == 70
    assert result.trigger_160.lower_last_y == 70

    assert result.trigger_320.minx == 120
    assert result.trigger_320.maxx == 198
    assert result.trigger_320.first_y == 100
    assert result.trigger_320.last_y == 100
    assert result.trigger_320.lower_first_y == 140
    assert result.trigger_320.lower_last_y == 140

    expected_quad = np.array(
        [
            [134.5, 61.0],
            [183.5, 61.0],
            [183.5, 96.0],
            [134.5, 96.0],
        ],
        dtype=np.float32,
    )
    assert np.allclose(result.roi_corners.as_array(), expected_quad)


def test_roi_extract_can_crop_saved_drawn_red_box_pixels():
    roi_extract = load_module("roi_extract_drawn_box", CODE_DIR / "roi_extract.py")

    image = np.full((240, 320, 3), 230, dtype=np.uint8)
    quad = np.array([[96, 56], [144, 51], [143, 93], [99, 90]], dtype=np.int32)
    image[66:84, 112:132] = (40, 40, 40)
    cv2.polylines(image, [quad], True, (0, 0, 255), 1)
    cv2.line(image, (106, 101), (134, 96), (0, 0, 255), 5)

    result = roi_extract.extract_drawn_red_box_roi(
        img=image,
        output_size=48,
        red_r_min=120,
        red_g_max=80,
        red_b_max=80,
    )

    assert result is not None
    assert result.roi.shape[:2] == (48, 48)
    assert result.roi_corners.valid
    assert result.roi_corners.top_left_y < result.roi_corners.bottom_left_y
    center = result.roi[24, 24]
    assert int(center[0]) < 90
    assert int(center[1]) < 90
    assert int(center[2]) < 90


def test_roi_extract_drawn_box_ignores_larger_lower_red_trigger_block():
    roi_extract = load_module("roi_extract_drawn_box_trigger", CODE_DIR / "roi_extract.py")

    image = np.full((240, 320, 3), 230, dtype=np.uint8)
    quad = np.array([[98, 52], [149, 52], [149, 90], [98, 90]], dtype=np.int32)
    image[63:81, 114:134] = (35, 35, 35)
    cv2.polylines(image, [quad], True, (0, 0, 255), 2)
    image[106:135, 104:144] = (0, 0, 255)

    result = roi_extract.extract_drawn_red_box_roi(
        img=image,
        output_size=48,
        red_r_min=120,
        red_g_max=80,
        red_b_max=80,
    )

    assert result is not None
    assert result.roi.shape[:2] == (48, 48)
    assert result.roi_corners.top_left_y < 70.0
    center = result.roi[24, 24]
    assert int(center[0]) < 90
    assert int(center[1]) < 90
    assert int(center[2]) < 90
    b, g, r = cv2.split(result.roi)
    red = (r >= 120) & (g <= 90) & (b <= 90)
    assert float(red.mean()) < 0.35
