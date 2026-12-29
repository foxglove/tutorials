"""Streams made-up frames through the Orbbec example, with the real SDK installed but no camera."""

import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pyorbbecsdk
from pyorbbecsdk import OBFormat, OBSensorType

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect, run_script

WIDTH, HEIGHT, DEPTH_MM = 848, 530, 1000
FORMATS = {
    OBSensorType.COLOR_SENSOR: OBFormat.YUYV,
    OBSensorType.DEPTH_SENSOR: OBFormat.Y16,
    OBSensorType.LEFT_IR_SENSOR: OBFormat.Y8,
    OBSensorType.RIGHT_IR_SENSOR: OBFormat.Y8,
}


class Profile:
    def __init__(self, sensor):
        self.format = FORMATS[sensor]

    get_width = lambda self: WIDTH
    get_height = lambda self: HEIGHT
    get_fps = lambda self: 30
    get_format = lambda self: self.format
    get_distortion = lambda self: SimpleNamespace(**dict.fromkeys("k1 k2 k3 k4 k5 k6 p1 p2".split(), 0.0))
    get_extrinsic_to = lambda self, other: SimpleNamespace(rot=np.eye(3).flatten(), transform=[50.0, 0.0, 0.0])

    def get_intrinsic(self):
        return SimpleNamespace(width=WIDTH, height=HEIGHT, fx=430.0, fy=430.0, cx=WIDTH / 2, cy=HEIGHT / 2)


class Frame:
    def __init__(self, time_us, image, image_format):
        self.time_us, self.image, self.format = time_us, image, image_format

    get_timestamp_us = lambda self: self.time_us
    get_width = lambda self: WIDTH
    get_height = lambda self: HEIGHT
    get_depth_scale = lambda self: 1.0
    get_format = lambda self: self.format
    get_data = lambda self: self.image.view(np.uint8).reshape(-1)
    get_data_size = lambda self: self.image.nbytes


class Frames:
    def __init__(self, time_us):
        gray = np.full((HEIGHT, WIDTH), 128, np.uint8)
        depth = np.full((HEIGHT, WIDTH), DEPTH_MM, np.uint16)
        self.get_color_frame = lambda: Frame(time_us, np.full((HEIGHT, WIDTH, 2), 128, np.uint8), OBFormat.YUYV)
        self.get_depth_frame = lambda: Frame(time_us, depth, OBFormat.Y16)
        self.get_left_ir_frame = self.get_right_ir_frame = lambda: Frame(time_us, gray, OBFormat.Y8)


class Pipeline:
    def get_stream_profile_list(self, sensor):
        return SimpleNamespace(get_default_video_stream_profile=lambda: Profile(sensor))

    def wait_for_frames(self, timeout_ms):
        time.sleep(0.1)
        return Frames(time.monotonic_ns() // 1000)

    def get_device(self):
        info = SimpleNamespace(
            get_name=lambda: "Made-up camera",
            get_serial_number=lambda: "0",
            get_firmware_version=lambda: "0",
        )
        return SimpleNamespace(get_device_info=lambda: info)

    enable_frame_sync = stop = lambda self: None
    start = lambda self, config: None


class Context(pyorbbecsdk.Context):
    def query_devices(self):
        return SimpleNamespace(get_count=lambda: 1)


class Config:
    enable_stream = set_frame_aggregate_output_mode = lambda self, value: None


pyorbbecsdk.Pipeline, pyorbbecsdk.Context, pyorbbecsdk.Config = Pipeline, Context, Config

example = copy_example("foxglove_sdk/orbbec_gemini_305")
script = example / "orbbec_foxglove.py"
run_script(script, stop_after=6, replace={"run(parse_args())": 'run(parse_args(["--record", "check.mcap"]))'})

counts = count_messages(example / "check.mcap")
topics = [f"/camera/{c}/{t}" for c in ("color", "depth", "ir_left", "ir_right") for t in ("calibration", "image")]
expect(sorted(counts), sorted(topics + ["/camera/points", "/tf"]), "topics")
expect(min(counts.values()) >= 3, True, f"several messages on every topic {dict(counts)}")

from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory

with open(example / "check.mcap", "rb") as f:
    reader = make_reader(f, decoder_factories=[DecoderFactory()])
    cloud = next(reader.iter_decoded_messages(topics=["/camera/points"])).decoded_message
points = np.frombuffer(cloud.data, dtype=[("xyz", "<f4", 3), ("intensity", "u1")])
expect(cloud.point_stride, points.dtype.itemsize, "bytes per point")
expect(len(points), len(range(0, WIDTH, 4)) * len(range(0, HEIGHT, 4)), "points in the cloud")
expect(bool(np.allclose(points["xyz"][:, 2], DEPTH_MM / 1000)), True, "points are 1 m away")
