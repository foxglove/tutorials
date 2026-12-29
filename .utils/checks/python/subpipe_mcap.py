"""Converts a made-up SubPipe recording with the dataset's folders and columns."""

import csv
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect, run_script

example = copy_example("datasets/subpipe_mcap")
data = example / "DATA"
steps = 5
start = 1693574385.0


def write_csv(name: str, columns: dict) -> None:
    with open(data / name, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(columns)
        writer.writerows(zip(*columns.values()))


def write_image(folder: str, name: str, channels: int = 1) -> None:
    (data / folder).mkdir(parents=True, exist_ok=True)
    pixels = np.random.default_rng(0).integers(0, 256, (48, 64, channels), dtype=np.uint8)
    if not cv2.imwrite(str(data / folder / name), pixels):
        sys.exit(f"Could not write the sample image {name}")


times = [start + i * 0.25 for i in range(steps)]
for t in times:
    write_image("Cam0_images", f"{t}.jpg", 3)
    write_image("Cam1_images", f"{t}.jpg")
    write_image("SSS_HF_images", f"{t}.pbm")
    write_image("SSS_LF_images", f"{t}.pbm")
    write_image("Segmentation", f"{t}.png", 3)
    write_image("Segmentation", f"{t}_label.png")

ramp = [0.5 * i for i in range(steps)]
write_csv("Pressure.csv", {"timestamp": times, " value (hpa)": ramp, " est-depth": ramp})
write_csv("Rpm.csv", {"timestamp": times, " value (rpm)": ramp})
write_csv("Temperature.csv", {"timestamp": times, " value (°c)": ramp})
state = ["est-latitude", "est-longitude", "alt (m)", "vx (m/s)", "vy (m/s)", "vz (m/s)", "x (m)", "y (m)", "depth (m)"]
images = [f"Cam0_images/{t}.jpg" for t in times]
write_csv("EstimatedState.csv", {"timestamp": times, **{f" {c}": ramp for c in state}, " image": images})

run_script(example / "convert_csv2mcap.py")

once = ["pressure_depth", "rpm", "temperature", "location", "velocity", "position", "sea", "cam0", "cam1"]
once += ["sss/hf", "sss/lf", "cam0/segmentation", "cam0/label", "cam0/camera_info", "cam1/camera_info"]
expected = {topic: steps for topic in once} | {"tf": 3 * steps}
expect(count_messages(example / "output/subpipe.mcap"), expected, "messages per topic")
