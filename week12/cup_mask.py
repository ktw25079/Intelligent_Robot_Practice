"""Reproduce the YOLO box and SAM 2 mask on a saved camera frame."""
import argparse
from pathlib import Path

import cv2
import numpy as np
from ultralytics import SAM, YOLO


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("output", type=Path, help="Output image, e.g. /tmp/cup-mask.png")
    args = parser.parse_args()
    frame = cv2.imread(str(args.image))
    if frame is None:
        parser.error(f"Cannot read {args.image}")

    weights = Path.home() / "ai_weights"
    detection = YOLO(str(weights / "yolov8s.pt"))(frame, conf=0.3, verbose=False)[0]
    cups = [box for box in detection.boxes if detection.names[int(box.cls.item())] == "cup"]
    if not cups:
        raise SystemExit("No cup detected")
    cup = max(cups, key=lambda box: box.conf.item())
    box = cup.xyxy[0].int().tolist()
    result = SAM(str(weights / "sam2.1_b.pt"))(frame, bboxes=[box], verbose=False)[0]
    if result.masks is None or not len(result.masks.data):
        raise SystemExit("No mask returned")
    mask = result.masks.data[0].cpu().numpy().astype(bool)
    y, x = np.nonzero(mask)
    if not len(x):
        raise SystemExit("Empty mask")
    frame[mask] = frame[mask] * 0.58 + np.array([56, 215, 67]) * 0.42
    if not cv2.imwrite(str(args.output), frame):
        raise SystemExit(f"Cannot write {args.output}")
    print(f"cup {cup.conf.item():.3f}, box {box}, center ({x.mean():.0f}, {y.mean():.0f}), area {len(x)} px")


if __name__ == "__main__":
    main()
