import sys

from map_dataset_to_apriltag_preview import main


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"[错误] {exc}")
        sys.exit(1)
