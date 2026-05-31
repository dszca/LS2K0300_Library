from pathlib import Path

import cv2
import numpy as np


def build_detector() -> cv2.aruco.ArucoDetector:
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_16h5)
    parameters = cv2.aruco.DetectorParameters()
    return cv2.aruco.ArucoDetector(dictionary, parameters)


def draw_tag_edges(image, corners):
    points = corners.reshape(4, 2).astype(int)
    for i in range(4):
        start = tuple(points[i])
        end = tuple(points[(i + 1) % 4])
        cv2.line(image, start, end, (0, 255, 0), 2)


def read_image_unicode(path: Path):
    data = np.fromfile(str(path), dtype=np.uint8)
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def write_image_unicode(path: Path, image) -> bool:
    ext = path.suffix if path.suffix else ".jpg"
    ok, encoded = cv2.imencode(ext, image)
    if not ok:
        return False
    encoded.tofile(str(path))
    return True


def process_folder(input_dir: Path, output_dir: Path):
    detector = build_detector()
    output_dir.mkdir(parents=True, exist_ok=True)

    valid_exts = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}
    image_files = sorted([p for p in input_dir.iterdir() if p.suffix.lower() in valid_exts])

    if not image_files:
        print(f"未在目录中找到图片: {input_dir}")
        return

    total = len(image_files)
    detected_count = 0

    for image_path in image_files:
        image = read_image_unicode(image_path)
        if image is None:
            print(f"读取失败，跳过: {image_path.name}")
            continue

        corners, ids, _ = detector.detectMarkers(image)

        has_id0 = False  # 当前图片是否检测到 id=0：用于统计可用背景图数量
        if ids is not None and len(ids) > 0:
            for tag_corners, tag_id in zip(corners, ids.flatten()):
                if int(tag_id) == 0:
                    draw_tag_edges(image, tag_corners)
                    has_id0 = True

        if has_id0:
            detected_count += 1

        output_path = output_dir / image_path.name
        if write_image_unicode(output_path, image):
            print(f"处理完成: {image_path.name} -> {output_path.name} | id0: {'是' if has_id0 else '否'}")
        else:
            print(f"保存失败: {output_path.name}")

    print("\n处理结束")
    print(f"图片总数: {total}")
    print(f"检测到 id=0 的图片数: {detected_count}")
    print(f"输出目录: {output_dir}")


if __name__ == "__main__":
    workspace = Path(__file__).resolve().parent
    input_folder = workspace / "apriltag图片"
    output_folder = workspace / "apriltag图片_标注_id0"
    process_folder(input_folder, output_folder)
