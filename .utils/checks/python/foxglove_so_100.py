"""Runs the SO-100 viewer with a real LeRobot install, but without the arm and the cameras."""

import sys
from pathlib import Path
from types import SimpleNamespace

import foxglove
import numpy as np
from lerobot.cameras.opencv import OpenCVCamera
from lerobot.robots.so_follower import SO100Follower

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect, run_script

# Only the calls that reach the hardware are replaced. The settings still go through LeRobot.
image = np.random.default_rng(0).integers(0, 256, (480, 640, 3), dtype=np.uint8)
OpenCVCamera.connect = OpenCVCamera.disconnect = lambda self, *args, **kwargs: None
OpenCVCamera.async_read = lambda self, *args, **kwargs: image

joints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def connect(self, calibrate=True):
    expect(sorted(self.bus.motors), sorted(joints), "motors in LeRobot's SO-100")
    self.bus = SimpleNamespace(disable_torque=lambda: None)


SO100Follower.connect = connect
SO100Follower.disconnect = lambda self: None
SO100Follower.is_connected = property(lambda self: True)
SO100Follower.get_observation = lambda self: {f"{joint}.pos": 20.0 for joint in joints}

example = copy_example("foxglove_sdk/foxglove_so_100")
recording = foxglove.open_mcap(example / "check.mcap")
run_script(example / "so_arm_100_foxglove_viewer.py", stop_after=8)
recording.close()

counts = count_messages(example / "check.mcap")
expect(sorted(counts), ["/tf", "image", "wrist_image"], "topics")
expect(min(counts.values()) >= 5, True, f"several messages on every topic {dict(counts)}")

from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory

with open(example / "check.mcap", "rb") as f:
    reader = make_reader(f, decoder_factories=[DecoderFactory()])
    transforms = next(reader.iter_decoded_messages(topics=["/tf"])).decoded_message.transforms
expect(len(transforms), 7, "frames in /tf: the base and six joints")
