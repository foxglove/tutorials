"""Publishes a made-up episode. The dataset itself is only checked for being reachable, by links.py."""

import sys
from pathlib import Path

import foxglove
import numpy as np
import tensorflow as tf
import tensorflow_datasets as tfds

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect, run_script

example = copy_example("datasets/open_x_embodiment")
random = np.random.default_rng(0)
STEPS = 4


def step(_):
    image = lambda: random.integers(0, 256, (480, 640, 3), dtype=np.uint8)
    return {
        "observation": {
            "image": image(),
            "hand_image": image(),
            "image_with_depth": random.random((480, 640, 1), dtype=np.float32),
            "natural_language_instruction": "pick up the blue cup",
            "robot_state": random.random(15, dtype=np.float32),
        },
        "action": {
            "rotation_delta": random.random(3, dtype=np.float32),
            "world_vector": random.random(3, dtype=np.float32),
        },
    }


class Builder:
    def as_dataset(self, split):
        steps = [step(i) for i in range(STEPS)]
        return [{"steps": tf.data.Dataset.from_tensor_slices(tf.nest.map_structure(lambda *s: np.stack(s), *steps))}]


tfds.builder_from_directory = lambda builder_dir: Builder()

recording = foxglove.open_mcap(example / "check.mcap")
run_script(example / "visualize_berkeley_autolab_ur5.py", stop_after=5)
recording.close()

counts = count_messages(example / "check.mcap")
topics = ["/gripper_state", "/hand_image", "/image", "/image_with_depth", "/joint_state"]
topics += ["/natural_language_instruction", "/tf"]
expect(sorted(counts), topics, "topics")
expect(min(counts.values()) >= STEPS, True, f"every topic got the whole episode {dict(counts)}")
