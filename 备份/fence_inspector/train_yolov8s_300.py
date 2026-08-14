from pathlib import Path

import torch
from ultralytics import YOLO


ROOT = Path("/home/byz/fence_inspector")
if not torch.cuda.is_available():
    raise RuntimeError("CUDA is unavailable; refusing to train YOLOv8s on CPU.")

YOLO(str(ROOT / "weights/yolov8s.pt")).train(
    data=str(ROOT / "fence_defect_dataset/yolo_dataset_300/dataset.yaml"),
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
    plots=True,
    project=str(ROOT / "runs/fence_300"),
    name="yolov8s",
)
