"""Sanity check for deterministic non-ML PCBDetector."""

from pathlib import Path
from vision.detector import PCBDetector
from vision.measurements import ensure_sample_image


def main() -> None:
    img_path = ensure_sample_image(Path("data/processed/sample_pcb.png"))
    detector = PCBDetector()
    result = detector.detect(img_path)

    print("\nPCB DETERMINISTIC DETECTION RESULTS (NO ML)")
    print("-" * 44)
    print("Mode:", result["analysis_mode"])
    print("Total components:", result["total_components"])
    print("Component counts:", result["component_counts"])
    assert result["total_components"] >= 1


if __name__ == "__main__":
    main()
