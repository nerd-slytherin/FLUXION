"""Sanity check for deterministic PCB feature extraction (no ML)."""

from pathlib import Path
from vision.detector import PCBDetector
from vision.feature_extraction import extract_pcb_features
from vision.measurements import ensure_sample_image


def main() -> None:
    img_path = ensure_sample_image(Path("data/processed/sample_pcb.png"))
    detector = PCBDetector()
    detection_result = detector.detect(img_path)
    features = extract_pcb_features(detection_result)

    print("\nEXTRACTED PCB FEATURES (DETERMINISTIC CV)")
    print("-" * 44)
    for name, value in features.items():
        print(f"{name}: {value}")
    assert features["total_components"] >= 1


if __name__ == "__main__":
    main()
