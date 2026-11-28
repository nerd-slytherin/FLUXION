"""CLI helper to measure deterministic PCB contours on an image (zero ML)."""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

from vision.detector import PCBDetector
from vision.feature_extraction import extract_pcb_features


def ensure_sample_image(path: Path) -> Path:
    if path.exists():
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    canvas = np.full((360, 480, 3), (38, 88, 34), dtype=np.uint8)  # solder-mask green
    cv2.rectangle(canvas, (60, 60), (170, 170), (35, 35, 42), -1)     # IC package
    cv2.rectangle(canvas, (220, 80), (260, 105), (185, 190, 195), -1) # SMD resistor
    cv2.rectangle(canvas, (290, 80), (330, 105), (175, 150, 95), -1)  # SMD capacitor
    cv2.rectangle(canvas, (90, 220), (340, 260), (200, 200, 210), -1) # connector header
    cv2.imwrite(str(path), canvas)
    return path


def main() -> None:
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("data/processed/sample_pcb.png")
    img_path = ensure_sample_image(target)

    detector = PCBDetector()
    result = detector.detect(img_path)
    features = extract_pcb_features(result)

    print("\nPCB DETERMINISTIC GEOMETRY MEASUREMENTS (NO ML)")
    print("-" * 48)
    for comp in result["components"]:
        print(
            f"{comp['class_name']}: Width={comp['width_px']:.1f}px, "
            f"Height={comp['height_px']:.1f}px, Solidity={comp['confidence']:.2f}"
        )
    print("\nCOMPONENT COUNTS:", result["component_counts"])
    print("Total regions:", features["total_components"])
    print("Coverage (%):", features["component_density_pct"])


if __name__ == "__main__":
    main()
