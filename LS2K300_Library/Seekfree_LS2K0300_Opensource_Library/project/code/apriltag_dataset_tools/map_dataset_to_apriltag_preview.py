from pathlib import Path
import argparse
import sys

import cv2
import numpy as np


TAG_FAMILY_MAP = {
    "tag16h5": cv2.aruco.DICT_APRILTAG_16h5,
    "tag25h9": cv2.aruco.DICT_APRILTAG_25h9,
    "tag36h10": cv2.aruco.DICT_APRILTAG_36h10,
    "tag36h11": cv2.aruco.DICT_APRILTAG_36h11,
}


def parse_args():
    parser = argparse.ArgumentParser(description="将数据集图片映射到 AprilTag 位置（全量）")
    parser.add_argument("--dataset-dir", type=Path, default=Path("数据集图片"), help="数据集根目录")
    parser.add_argument("--tag-dir", type=Path, default=Path("apriltag图片"), help="AprilTag 背景图目录")
    parser.add_argument("--output-dir", type=Path, default=Path("数据集图片_映射apriltag"), help="输出目录")
    parser.add_argument(
        "--tag-family",
        type=str,
        default="tag16h5",
        choices=sorted(TAG_FAMILY_MAP.keys()),
        help="AprilTag 家族",
    )
    parser.add_argument("--tag-id", type=int, default=0, help="目标 AprilTag ID")
    return parser.parse_args()


def read_image_unicode(path: Path):
    data = np.fromfile(str(path), dtype=np.uint8)
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def write_image_unicode(path: Path, image) -> bool:
    path.parent.mkdir(parents=True, exist_ok=True)
    ext = path.suffix if path.suffix else ".jpg"
    ok, encoded = cv2.imencode(ext, image)
    if not ok:
        return False
    encoded.tofile(str(path))
    return True


def list_images_recursive(folder: Path):
    valid_exts = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}
    return sorted([p for p in folder.rglob("*") if p.is_file() and p.suffix.lower() in valid_exts])


def build_detector(tag_family: str) -> cv2.aruco.ArucoDetector:
    dictionary = cv2.aruco.getPredefinedDictionary(TAG_FAMILY_MAP[tag_family])
    parameters = cv2.aruco.DetectorParameters()
    return cv2.aruco.ArucoDetector(dictionary, parameters)


def detect_target_corners(detector: cv2.aruco.ArucoDetector, image, target_tag_id: int):
    corners, ids, _ = detector.detectMarkers(image)
    if ids is None:
        return None

    for marker_corners, marker_id in zip(corners, ids.flatten()):
        if int(marker_id) == target_tag_id:
            return marker_corners.reshape(4, 2).astype(np.float32)
    return None


def overlay_image_on_quad(background, overlay, quad):
    b_h, b_w = background.shape[:2]  # 背景图宽高：输出图和透视变换目标尺寸都以它为准

    overlay_rotated = cv2.rotate(overlay, cv2.ROTATE_180)  # 目标图默认旋转 180 度：保持与资料包原始流程一致
    o_h, o_w = overlay_rotated.shape[:2]                    # 目标图宽高：构造透视变换源四点使用

    src_pts = np.array([[0, 0], [o_w - 1, 0], [o_w - 1, o_h - 1], [0, o_h - 1]], dtype=np.float32)
    transform = cv2.getPerspectiveTransform(src_pts, quad)

    warped = cv2.warpPerspective(overlay_rotated, transform, (b_w, b_h), flags=cv2.INTER_LINEAR)

    mask = np.zeros((b_h, b_w), dtype=np.uint8)  # 贴图区域掩码：只覆盖 AprilTag 四边形内的像素，不污染背景其他区域
    quad_int = np.round(quad).astype(np.int32)
    cv2.fillConvexPoly(mask, quad_int, 255)

    result = background.copy()
    result[mask == 255] = warped[mask == 255]
    return result


def resolve_path(base: Path, given: Path) -> Path:
    if given.is_absolute():
        return given
    return base / given


def main():
    args = parse_args()
    workspace = Path(__file__).resolve().parent

    dataset_dir = resolve_path(workspace, args.dataset_dir)
    tag_dir = resolve_path(workspace, args.tag_dir)
    output_dir = resolve_path(workspace, args.output_dir)

    if not dataset_dir.exists() or not dataset_dir.is_dir():
        raise RuntimeError(f"数据集目录不存在或不是文件夹: {dataset_dir}")
    if not tag_dir.exists() or not tag_dir.is_dir():
        raise RuntimeError(f"Tag 目录不存在或不是文件夹: {tag_dir}")

    detector = build_detector(args.tag_family)

    tag_files = list_images_recursive(tag_dir)
    if not tag_files:
        raise RuntimeError(f"Tag 目录中没有图片: {tag_dir}")

    backgrounds = []
    failed_tag_images = []

    for tag_path in tag_files:
        tag_image = read_image_unicode(tag_path)
        if tag_image is None:
            failed_tag_images.append(f"读取失败: {tag_path}")
            continue

        quad = detect_target_corners(detector, tag_image, args.tag_id)
        if quad is None:
            failed_tag_images.append(f"未检测到 {args.tag_family} id={args.tag_id}: {tag_path}")
            continue

        backgrounds.append((tag_path, tag_image, quad))  # 背景缓存项：包含背景图路径、图像数据、目标 Tag 四点坐标

    if failed_tag_images:
        msg = "\n".join(failed_tag_images)
        raise RuntimeError(
            "Tag 文件夹中存在未通过校验的图片，已停止：\n"
            f"{msg}\n"
            "请确保 Tag 文件夹中的每张图都能检测到指定家族与ID。"
        )

    source_files = list_images_recursive(dataset_dir)
    if not source_files:
        raise RuntimeError(f"数据集目录中没有图片: {dataset_dir}")

    total_outputs = 0
    for index, src_path in enumerate(source_files, start=1):
        src_image = read_image_unicode(src_path)
        if src_image is None:
            print(f"[警告] 读取失败，跳过源图: {src_path}")
            continue

        relative_parent = src_path.relative_to(dataset_dir).parent  # 原类别子目录：输出时保持原数据集类别结构不变
        for tag_path, tag_image, quad in backgrounds:
            composited = overlay_image_on_quad(tag_image, src_image, quad)
            out_name = f"{src_path.stem}__on__{tag_path.stem}.jpg"
            out_path = output_dir / relative_parent / out_name
            if write_image_unicode(out_path, composited):
                total_outputs += 1

        if index % 50 == 0 or index == len(source_files):
            print(f"进度: {index}/{len(source_files)} 张源图已处理")

    print("\n映射完成")
    print(f"Tag 背景图数量: {len(backgrounds)}")
    print(f"源图数量: {len(source_files)}")
    print(f"输出数量: {total_outputs}")
    print(f"输出目录: {output_dir}")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"[错误] {exc}")
        sys.exit(1)
