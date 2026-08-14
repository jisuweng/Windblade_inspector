from pathlib import Path

import torch
from ultralytics import YOLO


ROOT = Path("/home/byz/fence_inspector")
DATA = ROOT / "fence_defect_dataset/yolo_50/dataset.yaml"
PROJECT = ROOT / "runs/fence_50"
WEIGHTS = ROOT / "weights"

if not torch.cuda.is_available():
    raise RuntimeError("CUDA is unavailable. Refusing to train on CPU; run this script on the Orin CUDA environment.")

common = dict(
    data=str(DATA),
    epochs=150,
    imgsz=640,
    batch=4,
    device=0,
    workers=2,
    patience=30,
    optimizer="auto",
    amp=True,
    cache=False,
    seed=42,
    deterministic=True,
    close_mosaic=10,
    project=str(PROJECT),
)

for checkpoint, run_name in ((WEIGHTS / "yolov8n.pt", "yolov8n"), (WEIGHTS / "yolo26n.pt", "yolo26n")):
    YOLO(str(checkpoint)).train(**common, name=run_name)
