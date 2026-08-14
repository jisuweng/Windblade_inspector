#!/usr/bin/env python3
"""Extract a temporally separated image dataset from the ROS1 inspection bag."""

import csv
from pathlib import Path

import cv2
import numpy as np
import rosbag


BAG_PATH = Path("posun_data.bag")
OUTPUT_ROOT = Path("fence_defect_dataset")
TOPIC = "/iris_0/stereo_camera/left/image_raw"
FRAME_STRIDE = 2
JPEG_QUALITY = 95


def split_for(selected_index: int, selected_count: int) -> str:
    """Use chronological splits so near-identical adjacent frames never cross splits."""
    train_end = round(selected_count * 0.70)
    val_end = train_end + round(selected_count * 0.15)
    if selected_index < train_end:
        return "train"
    if selected_index < val_end:
        return "val"
    return "test"


def main() -> None:
    if not BAG_PATH.exists():
        raise FileNotFoundError(BAG_PATH)

    with rosbag.Bag(str(BAG_PATH), "r") as bag:
        total = bag.get_message_count(topic_filters=[TOPIC])
    selected_count = (total + FRAME_STRIDE - 1) // FRAME_STRIDE

    for split in ("train", "val", "test"):
        (OUTPUT_ROOT / "images" / split).mkdir(parents=True, exist_ok=True)
        (OUTPUT_ROOT / "labels" / split).mkdir(parents=True, exist_ok=True)

    rows = []
    selected_index = 0
    with rosbag.Bag(str(BAG_PATH), "r") as bag:
        for bag_index, (_, msg, bag_time) in enumerate(
            bag.read_messages(topics=[TOPIC])
        ):
            if bag_index % FRAME_STRIDE:
                continue

            split = split_for(selected_index, selected_count)
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3
            )
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            filename = f"frame_{bag_index:06d}_seq_{msg.header.seq:06d}.jpg"
            relative_path = Path("images") / split / filename
            ok = cv2.imwrite(
                str(OUTPUT_ROOT / relative_path),
                bgr,
                [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY],
            )
            if not ok:
                raise RuntimeError(f"Failed to write {relative_path}")

            rows.append(
                {
                    "split": split,
                    "image": relative_path.as_posix(),
                    "bag_frame_index": bag_index,
                    "header_seq": msg.header.seq,
                    "header_time_sec": f"{msg.header.stamp.to_sec():.9f}",
                    "bag_time_sec": f"{bag_time.to_sec():.9f}",
                }
            )
            selected_index += 1

    with (OUTPUT_ROOT / "manifest.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    counts = {name: sum(row["split"] == name for row in rows) for name in ("train", "val", "test")}
    print(f"Extracted {len(rows)} images: {counts}")


if __name__ == "__main__":
    main()
