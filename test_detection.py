"""Run deterministic OpenCV PCB geometry detection (zero YOLO / zero ML)."""

from __future__ import annotations

from pathlib import Path

from vision.detector import PCBDetector
from vision.feature_extraction import extract_pcb_features
from vision.measurements import ensure_sample_image

if __name__ == "__main__":
    img_path = ensure_sample_image(Path("data/processed/sample_pcb.png"))
    detector = PCBDetector()
    result = detector.detect(img_path)
    features = extract_pcb_features(result)
    print("Deterministic detection completed! (Mode:", result["analysis_mode"], ")")
    print("Detected regions:", result["total_components"], "| Counts:", result["component_counts"])
    print("Extracted features:", features)
