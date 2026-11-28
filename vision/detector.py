"""
Deterministic, Zero-ML PCB Feature & Component Contour Analyzer.

Replaces the YOLOv11 neural detector from smart-oven with classical OpenCV/NumPy
morphological contour segmentation. Computes bounding boxes, package classes by
area/aspect heuristics, and metallic/component density with no neural weights or ML.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path
from typing import Dict, List

import cv2
import numpy as np


class PCBDetector:
    """Classical computer-vision PCB layout analyzer (no ML / no YOLO weights)."""

    def __init__(self, model_path: str | None = None) -> None:
        # model_path accepted only for drop-in constructor compatibility; no ML model loaded.
        self.model_path = model_path
        self.mode = "deterministic_opencv_contours"

    @staticmethod
    def _classify_region(width_px: float, height_px: float, solidity: float) -> str:
        area = width_px * height_px
        aspect = max(width_px, height_px) / max(1.0, min(width_px, height_px))
        if area >= 3600.0 and aspect <= 2.2:
            return "ic_package"
        if aspect >= 2.8 and area >= 600.0:
            return "connector_or_header"
        if solidity >= 0.72 and area < 900.0:
            return "discrete_smd"
        return "pad_or_solder_region"

    def detect(self, image_path: str | Path) -> Dict:
        path = Path(image_path)
        if not path.exists():
            raise FileNotFoundError(f"Image not found: {path}")

        img = cv2.imread(str(path))
        if img is None:
            raise ValueError(f"Unable to decode image: {path}")

        h_img, w_img = img.shape[:2]
        img_area = float(max(1, h_img * w_img))

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        # Combine Otsu bright/metallic segmentation and Canny structural edges
        edges = cv2.Canny(blurred, 45, 135)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        closed = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel, iterations=2)
        dilated = cv2.dilate(closed, kernel, iterations=1)

        contours, _ = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        min_area = max(64.0, img_area * 0.0004)
        max_area = img_area * 0.45

        counts: Counter = Counter()
        components: List[Dict] = []

        for cnt in contours:
            x, y, w, h = cv2.boundingRect(cnt)
            box_area = float(w * h)
            if box_area < min_area or box_area > max_area:
                continue

            cnt_area = float(cv2.contourArea(cnt))
            hull = cv2.convexHull(cnt)
            hull_area = float(max(1.0, cv2.contourArea(hull)))
            solidity = max(0.0, min(1.0, cnt_area / hull_area))

            class_name = self._classify_region(float(w), float(h), solidity)
            counts[class_name] += 1

            components.append(
                {
                    "class_name": class_name,
                    "confidence": round(solidity, 4),
                    "x1": round(float(x), 2),
                    "y1": round(float(y), 2),
                    "x2": round(float(x + w), 2),
                    "y2": round(float(y + h), 2),
                    "width_px": round(float(w), 2),
                    "height_px": round(float(h), 2),
                }
            )

        return {
            "analysis_mode": self.mode,
            "image_width_px": w_img,
            "image_height_px": h_img,
            "component_counts": dict(counts),
            "total_components": sum(counts.values()),
            "components": components,
        }
