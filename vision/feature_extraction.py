"""Deterministic geometric feature extraction from PCB component bounding boxes."""

from __future__ import annotations

from collections import Counter
from typing import Dict

import numpy as np


def extract_pcb_features(detection_result: Dict) -> Dict:
    components = detection_result.get("components", [])
    img_w = float(detection_result.get("image_width_px", 0) or 0)
    img_h = float(detection_result.get("image_height_px", 0) or 0)
    img_area = img_w * img_h

    if not components:
        return {
            "total_components": 0,
            "component_counts": {},
            "average_component_width_px": 0.0,
            "average_component_height_px": 0.0,
            "total_component_bbox_area_px": 0.0,
            "component_density_pct": 0.0,
        }

    counts = Counter(c["class_name"] for c in components)
    widths = [float(c["width_px"]) for c in components]
    heights = [float(c["height_px"]) for c in components]
    bbox_areas = [w * h for w, h in zip(widths, heights)]
    total_bbox_area = float(sum(bbox_areas))
    density_pct = (total_bbox_area / img_area * 100.0) if img_area > 0 else 0.0

    return {
        "total_components": len(components),
        "component_counts": dict(counts),
        "average_component_width_px": round(float(np.mean(widths)), 2),
        "average_component_height_px": round(float(np.mean(heights)), 2),
        "total_component_bbox_area_px": round(total_bbox_area, 2),
        "component_density_pct": round(float(min(100.0, density_pct)), 2),
    }
