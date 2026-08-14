import json
import os
import shutil
from pathlib import Path


ROOT = Path("/home/byz/fence_inspector")
SOURCE_IMAGES = ROOT / "fence_defect_dataset/images_50"
SOURCE_LABELS = ROOT / "fence_defect_dataset/labels_50"
OUTPUT = ROOT / "fence_defect_dataset/yolo_50"


def convert_label(source: Path, target: Path) -> int:
    data = json.loads(source.read_text(encoding="utf-8"))
    width, height = data["imageWidth"], data["imageHeight"]
    lines = []
    for shape in data["shapes"]:
        if shape["label"] != "BF" or shape["shape_type"] != "rectangle":
            raise ValueError(f"Unsupported annotation in {source}: {shape['label']} {shape['shape_type']}")
        (x1, y1), (x2, y2) = shape["points"]
        left, right = sorted((max(0.0, x1), min(float(width), x2)))
        top, bottom = sorted((max(0.0, y1), min(float(height), y2)))
        box_width, box_height = right - left, bottom - top
        if box_width <= 0 or box_height <= 0:
            raise ValueError(f"Invalid box in {source}")
        lines.append(
            f"0 {(left + right) / (2 * width):.6f} {(top + bottom) / (2 * height):.6f} "
            f"{box_width / width:.6f} {box_height / height:.6f}"
        )
    target.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    return len(lines)


images = sorted(SOURCE_IMAGES.glob("*.jpg"))
if len(images) != 50:
    raise RuntimeError(f"Expected 50 images, found {len(images)}")

# The existing test split used every fifth image. From the remaining 40 images,
# every eighth becomes validation. This distributes all splits over the flight.
test_stems = {image.stem for index, image in enumerate(images) if (index + 1) % 5 == 0}
remaining = [image for image in images if image.stem not in test_stems]
val_stems = {image.stem for index, image in enumerate(remaining) if (index + 1) % 8 == 0}

counts = {"train": [0, 0], "val": [0, 0], "test": [0, 0]}
for image in images:
    split = "test" if image.stem in test_stems else "val" if image.stem in val_stems else "train"
    image_dir = OUTPUT / "images" / split
    label_dir = OUTPUT / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    target_image = image_dir / image.name
    if not target_image.exists():
        os.link(image, target_image)
    boxes = convert_label(SOURCE_LABELS / f"{image.stem}.json", label_dir / f"{image.stem}.txt")
    counts[split][0] += 1
    counts[split][1] += boxes

(OUTPUT / "dataset.yaml").write_text(
    f"path: {OUTPUT}\ntrain: images/train\nval: images/val\ntest: images/test\n\nnames:\n  0: BF\n",
    encoding="utf-8",
)
print(counts)
