"""
FLUXION FastAPI Backend — Deterministic CV Geometry & Zone-Scheduled Anti-Windup PID.

Mirrors the API routes and schema of smart-oven/backend/main.py while replacing
all ML/YOLO/XGBoost inference with classical OpenCV contour analysis and
FLUXION's Zone-Scheduled Anti-Windup PID + Lyapunov closed-loop simulation.
"""

from __future__ import annotations

import sys
from pathlib import Path
from tempfile import NamedTemporaryFile

# Allow running via `uvicorn backend.main:app` or `python backend/main.py`
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from fastapi import FastAPI, File, Form, HTTPException, UploadFile
from fastapi.middleware.cors import CORSMiddleware

from thermal.heat_transfer import calculate_pcb_thermal_tau
from thermal.simulation import simulate_anti_windup_reflow
from vision.detector import PCBDetector
from vision.feature_extraction import extract_pcb_features

app = FastAPI(
    title="FLUXION Anti-Windup Reflow API",
    description="Deterministic PCB Layout Analysis & Zone-Scheduled Anti-Windup PID Thermal Prediction (No ML)",
    version="2.0",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Deterministic classical OpenCV analyzer (no ML weights / no YOLO)
detector = PCBDetector()


@app.get("/")
def home():
    return {
        "message": "FLUXION Anti-Windup Backend Running",
        "controller": "zone_scheduled_anti_windup_pid",
        "ml_enabled": False,
        "status": "success",
    }


@app.get("/health")
def health():
    return {
        "status": "healthy",
        "controller": "zone_scheduled_anti_windup_pid",
        "cv_detector": "deterministic_opencv_contours",
        "ml_enabled": False,
    }


@app.post("/analyze-pcb")
async def analyze_pcb(
    image: UploadFile = File(...),
    board_area: float = Form(100.0),
    thickness: float = Form(1.6),
    copper_factor: float = Form(2.0),
):
    allowed_types = {"image/jpeg", "image/png", "image/jpg"}
    if image.content_type not in allowed_types:
        raise HTTPException(
            status_code=400,
            detail="Please upload a JPG or PNG image.",
        )

    if board_area <= 0 or thickness <= 0 or copper_factor <= 0:
        raise HTTPException(
            status_code=400,
            detail="PCB parameters must be positive.",
        )

    temp_path = None
    try:
        suffix = Path(image.filename or "pcb.png").suffix.lower() or ".png"
        with NamedTemporaryFile(delete=False, suffix=suffix) as temp_file:
            temp_file.write(await image.read())
            temp_path = Path(temp_file.name)

        # 1. Deterministic OpenCV PCB component & copper contour analysis (No ML)
        detection_result = detector.detect(temp_path)

        # 2. Extract deterministic geometric features
        pcb_features = extract_pcb_features(detection_result)

        # 3. Calculate physics-based PCB thermal time constant (with density weighting)
        thermal_tau = calculate_pcb_thermal_tau(
            board_area=board_area,
            thickness=thickness,
            copper_factor=copper_factor,
            component_density_pct=pcb_features.get("component_density_pct", 0.0),
        )

        # 4. Five-stage reflow schedule compatible with ESP32 PROFILE,PYTHON_PCB command
        schedule = [
            (100, 60),
            (140, 60),
            (170, 60),
            (210, 45),
            (80, 60),
        ]

        # 5. Closed-loop Zone-Scheduled Anti-Windup PID thermal simulation
        records, aw_summary = simulate_anti_windup_reflow(
            profile=schedule,
            thermal_tau=thermal_tau,
            board_area=board_area,
            thickness=thickness,
            copper_factor=copper_factor,
            initial_temp=25.0,
            oven_initial_temp=25.0,
            oven_tau=140.0,
            mode_id=1,
            use_anti_windup=True,
        )

        temperature_curve = [
            {
                "time_s": int(row["time_s"]),
                "oven_setpoint_c": float(row["oven_setpoint_c"]),
                "oven_actual_temp_c": float(row["oven_actual_temp_c"]),
                "pcb_temp_c": float(row["pcb_temp_c"]),
                "zone": row["zone"],
                "o_clamped_pct": float(row["O_clamped_pct"]),
                "eta": float(row["eta"]),
                "windup_active": bool(row["windup_active"]),
            }
            for row in records
        ]

        pcb_peak = max(row["pcb_temp_c"] for row in records)

        return {
            "status": "success",
            "detection": detection_result,
            "pcb_features": pcb_features,
            "pcb_parameters": {
                "board_area_cm2": board_area,
                "thickness_mm": thickness,
                "copper_factor": copper_factor,
                "assumed_thermal_tau_s": round(thermal_tau, 2),
            },
            "oven_schedule": [
                {
                    "stage": name,
                    "temperature_c": temp,
                    "duration_s": duration,
                }
                for name, (temp, duration) in zip(
                    ["Preheat", "Soak 1", "Soak 2", "Peak", "Cooling"],
                    schedule,
                )
            ],
            "thermal_prediction": {
                "predicted_pcb_peak_c": round(pcb_peak, 2),
                "temperature_curve": temperature_curve,
                "model_type": "Zone-Scheduled Anti-Windup PID + Lumped Thermal Plant (No ML)",
                "anti_windup": aw_summary,
            },
            "warning": (
                "Closed-loop Zone-Scheduled Anti-Windup PID simulation (zero ML). "
                "Verify thermal response on hardware before production soldering."
            ),
        }

    except HTTPException:
        raise
    except Exception as error:
        raise HTTPException(status_code=500, detail=str(error))
    finally:
        if temp_path and temp_path.exists():
            temp_path.unlink()
